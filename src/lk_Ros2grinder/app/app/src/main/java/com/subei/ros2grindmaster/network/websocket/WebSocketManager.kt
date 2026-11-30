package com.subei.ros2grindmaster.network.websocket

import android.content.Context
import android.os.Handler
import android.os.Looper
import android.os.SystemClock
import com.google.gson.Gson
import com.subei.ros2grindmaster.config.Config
import com.subei.ros2grindmaster.data.model.RealtimeData
import com.subei.sbtools.common.DateUtils
import com.subei.sbtools.common.LogUtils
import okhttp3.*
import java.util.concurrent.ConcurrentHashMap
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicLong
import kotlin.random.Random

/**
 * 通信报文日志开关（设置页「通信报文日志」，本地持久化）
 *
 * - 关闭（默认）：收/发只打长度摘要。摇杆路径约 20Hz、全量推送约 2Hz 且含
 *   gridmap/full_path_pts 等大字段，打全文会拼 MB 级字符串并触发 LogUtils
 *   按 3000 字分片（每片一次 Log.i），是主线程掉帧来源之一。
 * - 开启：恢复完整报文打印，用于现场排障。
 */
object CommLogPref {

    @Volatile
    var verbosePayload: Boolean = false
        private set

    private var appContext: Context? = null

    /** 应用启动时从本地配置恢复一次（由 App.onCreate 调用） */
    fun initFromStore(context: Context) {
        appContext = context.applicationContext
        verbosePayload = context.getSharedPreferences(Config.PREFS_NAME, Context.MODE_PRIVATE)
            .getBoolean(Config.KEY_WS_VERBOSE_PAYLOAD, false)
    }

    /** 切换开关并持久化（设置页调用） */
    fun set(enabled: Boolean) {
        verbosePayload = enabled
        appContext?.getSharedPreferences(Config.PREFS_NAME, Context.MODE_PRIVATE)
            ?.edit()?.putBoolean(Config.KEY_WS_VERBOSE_PAYLOAD, enabled)?.apply()
    }
}

/**
 * WebSocket 通道。
 *
 * 回调线程约定：[onConnected] / [onDisconnected] / [onError] 会在主线程回调；
 * [onMessage] 是高频路径（摇杆推送约 20Hz），**在 OkHttp 的 WebSocket reader 线程上直接回调**，
 * 消费方不得在回调体内直接碰 UI，需要自己切线程（见 RobotManager 的消息队列）。
 */
class WebSocketManager(
    private val host: String,
    private val port: Int,
    private val onConnected: () -> Unit,
    private val onDisconnected: () -> Unit,
    private val onMessage: (RealtimeData) -> Unit,
    private val onError: (String) -> Unit,
    private val onReplyError: ((String) -> Unit)? = null
) : WebSocketTransport {

    private var webSocket: WebSocket? = null
    private val mainHandler = Handler(Looper.getMainLooper())
    private var reconnectHandler = mainHandler
    private var shouldReconnect = true
    private val gson = Gson()
    private var reconnectAttempt = 0

    @Volatile
    private var connectedAtMs = 0L

    private val reconnectRunnable = Runnable {
        if (shouldReconnect) openSocket()
    }

    /** 最近一次收到推送的时刻（elapsedRealtime），用于识别"TCP 还连着但没数据"的假死链路 */
    private val lastMsgAt = AtomicLong(0)

    private val pendingRequests = ConcurrentHashMap<String, PendingRequest>()
    private val TIMEOUT_MS = 5000L

    data class PendingRequest(
        val action: String,
        val onSuccess: ((Map<String, Any?>) -> Unit)? = null,
        val onFailure: ((String) -> Unit)? = null
    )

    fun connect() {
        shouldReconnect = true
        reconnectAttempt = 0
        reconnectHandler.removeCallbacks(reconnectRunnable)
        reconnectHandler.removeCallbacks(stallCheck)
        webSocket?.cancel()
        webSocket = null
        openSocket()
    }

    private fun openSocket() {
        // 新一轮建连开始后不再沿用上一条已稳定链路的起点；否则连续失败会被误判为
        // “曾经稳定”，退避次数每次重置，又退化成固定 2s 重连。
        connectedAtMs = 0L
        val url = "ws://$host:$port${Config.WS_PATH}"
        val request = Request.Builder()
            .url(url)
            .build()

        webSocket = client.newWebSocket(request, object : WebSocketListener() {
            override fun onOpen(webSocket: WebSocket, response: Response) {
                if (webSocket !== this@WebSocketManager.webSocket) return
                LogUtils.i("WS", "✅ 已连接: ws://$host:$port${Config.WS_PATH}")
                lastMsgAt.set(SystemClock.elapsedRealtime())
                connectedAtMs = SystemClock.elapsedRealtime()
                mainHandler.post {
                    reconnectHandler.removeCallbacks(reconnectRunnable)
                    scheduleStallCheck()
                    onConnected()
                }
            }

            override fun onMessage(webSocket: WebSocket, text: String) {
                lastMsgAt.set(SystemClock.elapsedRealtime())
                try {
                    val data = gson.fromJson(text, RealtimeData::class.java)
                    val requestId = data.requestId

                    if (requestId != null && pendingRequests.containsKey(requestId)) {
                        logFrame("回复", text, data.action.orEmpty())
                        pendingRequests.remove(requestId)?.let { handleReply(data, it) }
                        return
                    }

                    if (data.action == "ws_status") {
                        logFrame("status${data.logMarker}", text)
                    } else {
                        logFrame("主动", text, data.action.orEmpty())
                    }
                    // 高频路径：不再 post 主线程，交给消费方自己的处理线程（见类注释）
                    onMessage(data)
                } catch (e: Exception) {
                    LogUtils.e("WS", "✗ JSON 解析失败: ${e.message}")
                    mainHandler.post { onError("JSON 解析错误: ${e.message}") }
                }
            }

            private fun handleReply(data: RealtimeData, pending: PendingRequest) {
                val mapData = gson.fromJson<Map<String, Any?>>(gson.toJson(data), object : com.google.gson.reflect.TypeToken<Map<String, Any?>>() {}.type)
                if (data.status == "error") {
                    val errorMsg = data.message ?: "未知错误"
                    LogUtils.e("WS", "✗ ${pending.action} 指令执行失败: $errorMsg")
                    mainHandler.post {
                        pending.onFailure?.invoke(errorMsg) ?: onReplyError?.invoke(errorMsg)
                    }
                } else {
                    LogUtils.i("WS", "✓ ${pending.action} 指令执行成功")
                    mainHandler.post {
                        pending.onSuccess?.invoke(mapData) ?: onMessage(data)
                    }
                }
            }

            override fun onClosing(webSocket: WebSocket, code: Int, reason: String) {
                LogUtils.d("WS", "◻️ 关闭中: code=$code reason=$reason")
                webSocket.close(1000, null)
            }

            override fun onClosed(webSocket: WebSocket, code: Int, reason: String) {
                if (webSocket !== this@WebSocketManager.webSocket) return
                LogUtils.w("WS", "◼️ 已关闭: code=$code reason=$reason")
                lastMsgAt.set(0)
                clearPendingRequests()
                mainHandler.post {
                    reconnectHandler.removeCallbacks(stallCheck)
                    onDisconnected()
                    scheduleReconnect()
                }
            }

            override fun onFailure(webSocket: WebSocket, t: Throwable, response: Response?) {
                if (webSocket !== this@WebSocketManager.webSocket) return
                LogUtils.e("WS", "⛔ 连接失败: ${t.localizedMessage ?: "未知错误"}")
                lastMsgAt.set(0)
                clearPendingRequests()
                mainHandler.post {
                    reconnectHandler.removeCallbacks(stallCheck)
                    onError("连接失败: ${t.localizedMessage ?: "未知错误"}")
                    onDisconnected()
                    scheduleReconnect()
                }
            }
        })
    }

    /**
     * 假死链路看门狗：TCP 半开（Wi-Fi 漫游/热点重连）时 OkHttp 收不到 FIN/RST，
     * onFailure/onClosed 都不会回调，页面会一直停在被冻结的那一帧，顶栏还显示已连接。
     * 正常推送约 2Hz，超过 15s 一帧都没有就判定链路假死，主动 cancel 走重连。
     */
    private val stallCheck = object : Runnable {
        override fun run() {
            val ws = webSocket
            if (!shouldReconnect || ws == null) return
            val now = SystemClock.elapsedRealtime()
            val last = lastMsgAt.get()
            if (last > 0 && now - last > STALL_TIMEOUT_MS) {
                LogUtils.w("WS", "⚠️ 已 ${(now - last) / 1000}s 未收到推送，判定链路假死，强制重连")
                lastMsgAt.set(0)
                ws.cancel()
                // cancel 正常会回调 onFailure → scheduleReconnect（2s 起）。这里晚 1s 兜底：
                // 若届时 webSocket 还是这个旧对象，说明回调没来，才自己重建，避免双连接
                reconnectHandler.postDelayed({
                    if (shouldReconnect && webSocket === ws) {
                        clearPendingRequests()
                        webSocket = null
                        openSocket()
                    }
                }, Config.RECONNECT_BASE_DELAY_MS + 1000)
                return
            }
            reconnectHandler.postDelayed(this, STALL_CHECK_MS)
        }
    }

    private fun scheduleStallCheck() {
        reconnectHandler.removeCallbacks(stallCheck)
        reconnectHandler.postDelayed(stallCheck, STALL_CHECK_MS)
    }

    private fun clearPendingRequests() {
        pendingRequests.forEach { (_, pending) ->
            mainHandler.post { pending.onFailure?.invoke("连接已断开") }
        }
        pendingRequests.clear()
    }

    fun disconnect() {
        shouldReconnect = false
        reconnectHandler.removeCallbacksAndMessages(null)
        connectedAtMs = 0
        lastMsgAt.set(0)
        webSocket?.close(1000, "用户断开")
        webSocket = null
        clearPendingRequests()
    }

    /**
     * 报文日志：开关关闭时只打长度摘要（不拼字符串、不触发 LogUtils 分片），
     * 开启时按原格式打完整报文 + 时刻，便于现场排障。
     * @param extra 摘要里附带的 action，便于一眼看出是什么指令
     */
    private fun logFrame(label: String, text: String, extra: String = "") {
        if (CommLogPref.verbosePayload) {
            LogUtils.i("WS", "${DateUtils.formatNow("HH:mm:ss")} 【$label】$text")
        } else {
            val head = if (extra.isEmpty()) "" else "$extra "
            LogUtils.v("WS", "【$label】$head len=${text.length}")
        }
    }

    override fun send(json: String): Boolean {
        logFrame("发送", json)
        val ok = webSocket?.send(json) ?: false
        if (!ok) LogUtils.e("WS", "【发送】失败")
        return ok
    }

    override fun sendWithCallback(requestId: String, action: String,
                                  onSuccess: ((Map<String, Any?>) -> Unit)?,
                                  onFailure: ((String) -> Unit)?) {
        pendingRequests[requestId] = PendingRequest(action, onSuccess, onFailure)
        scheduleTimeout(requestId)
    }

    private fun scheduleTimeout(requestId: String) {
        reconnectHandler.postDelayed({
            pendingRequests.remove(requestId)?.let { pending ->
                LogUtils.e("WS", "⏰ ${pending.action} 请求超时 (${TIMEOUT_MS}ms)")
                mainHandler.post { pending.onFailure?.invoke("请求超时") }
            }
        }, TIMEOUT_MS)
    }

    private fun scheduleReconnect() {
        if (!shouldReconnect) return
        reconnectHandler.removeCallbacks(reconnectRunnable)

        val now = SystemClock.elapsedRealtime()
        val wasStable = connectedAtMs > 0 &&
            now - connectedAtMs >= Config.RECONNECT_STABLE_MS
        if (wasStable) reconnectAttempt = 0

        val exponent = reconnectAttempt.coerceIn(0, 4)
        val exponential = minOf(
            Config.RECONNECT_MAX_DELAY_MS,
            Config.RECONNECT_BASE_DELAY_MS shl exponent,
        )
        // 最多 25% 正向抖动：保持退避上限可预期，同时避免多台平板完全同步敲门。
        val delayMs = exponential + Random.nextLong(0L, exponential / 4 + 1)
        if (reconnectAttempt < 4) reconnectAttempt++
        LogUtils.i("WS", "第 ${reconnectAttempt} 次重连将在 ${delayMs}ms 后发起")
        reconnectHandler.postDelayed(reconnectRunnable, delayMs)
    }

    private companion object {
        /**
         * 共享 OkHttpClient。
         *
         * 原先 client 是实例字段，而 RobotManager.connect() 每次重连都 new 一个 WebSocketManager，
         * 每个 client 自带独立的连接池与 Dispatcher 线程池，且没有任何地方释放 —— 断线重连、
         * 用户点「重新连接」都会累积一批线程与 fd。OkHttp 官方要求复用同一个 client。
         * 不可与 RetrofitClient 共用：这里 readTimeout 必须为 0（长连接不能读超时）。
         */
        private val sharedClient: OkHttpClient by lazy {
            OkHttpClient.Builder()
                // 连接超时 3s：局域网内快速失败，避免失败时 OkHttp 默认 10s 干等
                .connectTimeout(3, TimeUnit.SECONDS)
                .readTimeout(0, TimeUnit.MILLISECONDS)
                // 心跳：10s 一个 ping，收不到 pong 时 OkHttp 会判定连接失效并回调 onFailure，
                // 触发上层重连 —— 否则 Wi-Fi 假死（对端无声消失）时长连接永远不报错
                .pingInterval(10, TimeUnit.SECONDS)
                .build()
        }

        /** 假死检测周期 */
        private const val STALL_CHECK_MS = 5000L
        /** 超过该时长没有收到任何推送即判定链路假死（正常推送约 2Hz） */
        private const val STALL_TIMEOUT_MS = 15000L
    }

    private val client: OkHttpClient get() = sharedClient
}
