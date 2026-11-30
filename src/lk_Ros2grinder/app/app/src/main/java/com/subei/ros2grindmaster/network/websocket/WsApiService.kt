package com.subei.ros2grindmaster.network.websocket

import com.google.gson.Gson
import com.subei.sbtools.common.LogUtils
import kotlinx.coroutines.suspendCancellableCoroutine
import java.util.concurrent.atomic.AtomicInteger
import kotlin.coroutines.resume
import kotlin.coroutines.resumeWithException

/** WebSocket 指令执行失败（发送失败 / 超时 / 服务端 error） */
class WsApiException(message: String) : Exception(message)

/**
 * WebSocket 指令服务。
 *
 * 提供两套 API：
 *  - callback 版（sendXxx(onSuccess, onFailure)）：兼容旧调用，fire-and-forget 场景（摇杆高频 move/stop）
 *  - suspend 版（awaitXxx）：与 REST 层（ApiClient.safeApiCall）统一为挂起风格，适合"发指令等结果"场景
 *
 * 新代码请优先使用 suspend 版；callback 版仅保留给高频 / 无法挂起的调用点。
 */
class WsApiService(private val transport: WebSocketTransport) {
    private val gson = Gson()
    private val requestIdCounter = AtomicInteger(0)

    private fun nextRequestId(): String {
        val count = requestIdCounter.incrementAndGet() % 10000
        return "${System.currentTimeMillis()}-$count"
    }

    // ═══════════════════════════════════════════════════════════
    //  suspend 统一层（推荐新代码使用）
    // ═══════════════════════════════════════════════════════════

    /**
     * 通用指令：发 WS 指令并挂起等待服务端回复。
     *
     * @throws WsApiException 发送失败 / 超时 / 服务端返回 error
     */
    private suspend fun request(action: String, params: Map<String, Any?>): Map<String, Any?> =
        suspendCancellableCoroutine { cont ->
            val requestId = nextRequestId()
            transport.sendWithCallback(
                requestId, action,
                onSuccess = { data -> if (cont.isActive) cont.resume(data) },
                onFailure = { error -> if (cont.isActive) cont.resumeWithException(WsApiException(error)) }
            )
            val json = gson.toJson(mapOf("action" to action) + params + ("request_id" to requestId))
            val ok = transport.send(json)
            if (!ok && cont.isActive) {
                cont.resumeWithException(WsApiException("发送失败，连接可能已断开"))
            }
        }

    /** 移动（与 callback 版一致：3 个值全 0 时不发出） */
    suspend fun awaitMove(x: Double, y: Double, az: Double = 0.0): Map<String, Any?> {
        if (x == 0.0 && y == 0.0 && az == 0.0) return emptyMap()
        return request("move", mapOf("linear_x" to x, "linear_y" to y, "angular_z" to az))
    }

    suspend fun awaitStop(): Map<String, Any?> = request("stop", emptyMap())

    suspend fun awaitStatus(): Map<String, Any?> = request("status", emptyMap())

    suspend fun awaitLift(cmd: Int): Map<String, Any?> = request("lift", mapOf("cmd" to cmd))

    suspend fun awaitSelectMap(name: String): Map<String, Any?> =
        request("select_map", mapOf("name" to name))

    // ═══════════════════════════════════════════════════════════
    //  callback 版（兼容旧调用：摇杆高频 move/stop 等 fire-and-forget）
    // ═══════════════════════════════════════════════════════════

    /** callback 版通用发送：注册回调 + 组 JSON + 发送（各 sendXxx 的公共样板） */
    private fun sendAction(
        action: String,
        params: Map<String, Any?> = emptyMap(),
        onSuccess: ((Map<String, Any?>) -> Unit)? = null,
        onFailure: ((String) -> Unit)? = null
    ) {
        val requestId = nextRequestId()
        transport.sendWithCallback(requestId, action, onSuccess, onFailure)
        val json = gson.toJson(mapOf("action" to action) + params + ("request_id" to requestId))
        transport.send(json)
    }

    fun sendMove(x: Double, y: Double, az: Double = 0.0,
                 onSuccess: ((Map<String, Any?>) -> Unit)? = null,
                 onFailure: ((String) -> Unit)? = null) {
        // 3 个值全为 0 时不发出（停止由松手的 sendStop 处理）
        if (x == 0.0 && y == 0.0 && az == 0.0) return
        sendAction("move", mapOf("linear_x" to x, "linear_y" to y, "angular_z" to az), onSuccess, onFailure)
    }

    fun sendStop(onSuccess: ((Map<String, Any?>) -> Unit)? = null,
                 onFailure: ((String) -> Unit)? = null) {
        sendAction("stop", onSuccess = onSuccess, onFailure = onFailure)
    }

    fun sendStatusRequest(onSuccess: ((Map<String, Any?>) -> Unit)? = null,
                          onFailure: ((String) -> Unit)? = null) {
        sendAction("status", onSuccess = onSuccess, onFailure = onFailure)
    }

    fun sendLiftCmd(cmd: Int, onSuccess: ((Map<String, Any?>) -> Unit)? = null,
                    onFailure: ((String) -> Unit)? = null) {
        sendAction("lift", mapOf("cmd" to cmd), onSuccess, onFailure)
    }

    fun sendSelectMap(name: String, onSuccess: ((Map<String, Any?>) -> Unit)? = null,
                      onFailure: ((String) -> Unit)? = null) {
        sendAction("select_map", mapOf("name" to name), onSuccess, onFailure)
    }
}

interface WebSocketTransport {
    fun send(json: String): Boolean
    fun sendWithCallback(requestId: String, action: String,
                         onSuccess: ((Map<String, Any?>) -> Unit)?,
                         onFailure: ((String) -> Unit)?)
}
