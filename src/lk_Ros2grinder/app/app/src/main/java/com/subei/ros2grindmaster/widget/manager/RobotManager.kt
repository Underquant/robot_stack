package com.subei.ros2grindmaster.widget.manager

import com.subei.ros2grindmaster.config.Config
import com.subei.ros2grindmaster.data.model.*
import com.subei.ros2grindmaster.network.GlobalAlertBus
import com.subei.ros2grindmaster.network.UpgradeProgressWatcher
import com.subei.ros2grindmaster.network.api.ApiClient
import com.subei.ros2grindmaster.network.api.ApiResult
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbGridMapData
import com.subei.ros2grindmaster.network.websocket.WebSocketManager
import com.subei.ros2grindmaster.network.websocket.WsApiException
import com.subei.ros2grindmaster.network.websocket.WsApiService
import com.subei.ros2grindmaster.utils.Fmt
import com.subei.sbtools.common.LogUtils
import kotlinx.coroutines.*
import kotlinx.coroutines.flow.MutableSharedFlow
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.SharedFlow
import kotlinx.coroutines.flow.StateFlow
import java.util.concurrent.Executors
import kotlinx.coroutines.flow.asSharedFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.stateIn
import kotlin.math.roundToInt

/**
 * 统一机器人管理器 — 单例
 *
 * 职责：
 * - 持有当前机器人连接配置 (host/port)
 * - 提供全局唯一的 ApiClient（带认证）
 * - 管理 WebSocket 生命周期（连接/重连/断开）
 * - 实时数据经 StateFlow（realtimeData）与全局 RobotState 向下推送
 * - 连接成功后自动拉取地图列表 / 当前地图 / 标注点，通过 StateFlow 推送
 * - 登录/登出清理
 */
object RobotManager {

    // ── 内部协程作用域 ──
    private val _scope = CoroutineScope(SupervisorJob() + Dispatchers.IO)

    /**
     * 实时消息处理专用单线程。
     *
     * 合并整包（RealtimeData 四十多个字段的 copy）、刷新 RobotState 缓存、发射快照都跑在这里。
     * 这条链路原先整体跑在主线程 Handler 上：摇杆路径约 20Hz，每条消息都要让主线程停下来做
     * 一次全量合并 + 快照，与同帧的 UI 绘制抢时间。
     * 用单线程而非线程池，是为了保证消息严格按到达顺序应用。
     *
     * 队列只保留**一帧待处理数据**（[pendingMsg]）：处理不过来时新帧与未消费的旧帧合并，
     * 新值覆盖旧值。这样不会积压出几十帧的延迟，也不会像直接丢弃旧帧那样丢掉只出现在
     * 增量包里的字段。详见 [postRealtime]。
     */
    private val msgExecutor = Executors.newSingleThreadExecutor { r ->
        Thread(r, "robot-ws-msg").apply { isDaemon = true }
    }

    /** 保护 [pendingMsg] / [pendingMsgToken] / [msgDrainScheduled] */
    private val msgLock = Any()
    /** 尚未消费的最新一帧（新帧到达时与它合并） */
    private var pendingMsg: RealtimeData? = null
    /** [pendingMsg] 所属的连接；连接被替换后旧帧由 handleRealtimeMessage 丢弃 */
    private var pendingMsgToken: WebSocketManager? = null
    /** 是否已有 drain 任务在 msgExecutor 上排队，避免重复投递 */
    private var msgDrainScheduled = false

    // ── 连接状态 ──
    private var _host: String = Config.DEFAULT_HOST
    private var _port: Int = Config.DEFAULT_PORT
    private var _connected: Boolean = false
    /** 是否正在建立连接（握手未完成），用于避免重复调用 connect() 打断进行中的握手 */
    private var _connecting: Boolean = false
    /** 用户主动断开连接标志，避免主动退出时弹出失联弹窗 */
    private var _userInitiatedDisconnect: Boolean = false

    var host: String get() = _host; private set(value) { _host = value }
    var port: Int get() = _port; private set(value) { _port = value }
    val isConnected: Boolean get() = _connected
    val isConnecting: Boolean get() = _connecting

    // ── 核心组件 ──
    private var _apiClient: ApiClient? = null
    val apiClient: ApiClient? get() = _apiClient

    private var _wsManager: WebSocketManager? = null
    private var _wsApi: WsApiService? = null

    // ── 实时数据 StateFlow ──
    private val _realtimeData = MutableStateFlow<RealtimeData?>(null)
    val realtimeData: StateFlow<RealtimeData?> = _realtimeData.asStateFlow()

    /**
     * 机器人是否正在建图中 —— 全局建图态门禁的统一口径。
     *
     * robot_mode=mapping 或 slam.is_mapping=true 任一成立即视为建图中。
     * 用于「建图中只能停留在建图界面」相关约束：禁止切换到其它页面、拦截建图页退出。
     */
    val isMappingActive: Boolean
        get() {
            val d = _realtimeData.value ?: return false
            return d.robotMode?.lowercase() == "mapping" || d.slam?.isMapping == true
        }

    private val _connectionState = MutableStateFlow(false)
    val connectionState: StateFlow<Boolean> = _connectionState.asStateFlow()

    private val _replyError = MutableSharedFlow<String>(replay = 0, extraBufferCapacity = 1)
    val replyError: SharedFlow<String> = _replyError.asSharedFlow()

    private val _connectionError = MutableSharedFlow<String>(replay = 0, extraBufferCapacity = 1)
    val connectionError: SharedFlow<String> = _connectionError.asSharedFlow()

    // ── 地图 / 标注点 StateFlow（连接成功后自动填充） ──
    private val _mapListResponse = MutableStateFlow<MapListResponse?>(null)
    val mapListResponse: StateFlow<MapListResponse?> = _mapListResponse.asStateFlow()

    // 当前地图的尺寸与面积（来自地图列表 MapItem：widthM / heightM / areaM2，单位：米 / 平方米）
    // 直接提供给地图组件显示，避免其在客户端自行按栅格计算。
    private val _mapDimensions = MutableStateFlow<MapDimensions?>(null)
    val mapDimensions: StateFlow<MapDimensions?> = _mapDimensions.asStateFlow()

    /** 地图尺寸/面积数据类（单位：米 / 平方米） */
    data class MapDimensions(val widthM: Double, val heightM: Double, val areaM2: Double)

    /** 从地图列表同步当前地图的尺寸/面积到 _mapDimensions（供地图组件直接显示） */
    private fun updateMapDimensions() {
        val name = _currentMapName.value ?: return
        val item = _mapListResponse.value?.data?.maps?.firstOrNull { it.name == name }
        if (item != null && item.widthM > 0 && item.heightM > 0) {
            _mapDimensions.value = MapDimensions(item.widthM, item.heightM, item.areaM2)
        }
    }

    suspend fun loadMapList() {
        val list = _apiClient?.fetchMapsList()
        _mapListResponse.value = when (list) {
            is ApiResult.Success -> list.data
            else -> null
        }
        updateMapDimensions()
    }

    private val _currentMapData = MutableStateFlow<MapStatusResponse?>(null)
    /** 当前地图栅格数据（监听此 Flow 刷新地图组件） */
    val currentMapData: StateFlow<MapStatusResponse?> = _currentMapData.asStateFlow()

    private val _mapPoints = MutableStateFlow<List<LandmarkItem>>(emptyList())
    /** 当前地图的标注点列表 */
    val mapPoints: StateFlow<List<LandmarkItem>> = _mapPoints.asStateFlow()

    private val _mapAreas = MutableStateFlow<List<Map<String, Any>>>(emptyList())
    /** 当前地图的区域列表 */
    val mapAreas: StateFlow<List<Map<String, Any>>> = _mapAreas.asStateFlow()

    private val _mapBoundary = MutableStateFlow<Map<String, Any>?>(null)
    /** 当前地图的边界/信息数据 */
    val mapBoundary: StateFlow<Map<String, Any>?> = _mapBoundary.asStateFlow()

    private val _currentMapName = MutableStateFlow<String?>(null)
    /** 当前正在使用的地图名称 */
    val currentMapName: StateFlow<String?> = _currentMapName.asStateFlow()

    // ── 原点/定位状态（以定位置信度为准，不再依赖后端 origin_required 标志） ──
    private val _originSet = MutableStateFlow(false)
    /** 当前定位是否可信（NDT 置信度达标即可导航） */
    val originSet: StateFlow<Boolean> = _originSet.asStateFlow()

    private val _localizationSeq = MutableStateFlow(0L)
    /**
     * 坐标基准重建序号。人工/自动定位成功后递增，地图轨迹等跨定位周期数据应清空，
     * 不能拿旧坐标基准下的轨迹继续与新位姿连线。
     */
    val localizationSeq: StateFlow<Long> = _localizationSeq.asStateFlow()

    /**
     * 外部调用：检查当前定位是否就绪（是否可导航）
     * 依据 NDT 定位置信度判断：startNavigationAllowed（后端/固件判定）优先，
     * 无推送时回退本地百分比阈值。
     */
    fun isOriginSetForCurrentMap(): Boolean {
        val conf = _realtimeData.value?.ndtConfidence
        val pct = conf?.confidencePercent?.toDouble() ?: 0.0
        return conf?.startNavigationAllowed ?: (pct >= Config.Grinder.NDT_PERCENT_START_NAV)
    }

    /** 在收到 ws_status 时更新定位就绪状态 */
    private fun updateOriginStatus(data: RealtimeData) {
        val conf = data.ndtConfidence
        val pct = conf?.confidencePercent?.toDouble() ?: 0.0
        _originSet.value = conf?.startNavigationAllowed ?: (pct >= Config.Grinder.NDT_PERCENT_START_NAV)
    }

    private val _currentMapDisplayName = MutableStateFlow<String?>(null)
    /** 当前正在使用的地图显示名称 */
    val currentMapDisplayName: StateFlow<String?> = _currentMapDisplayName.asStateFlow()

    /**
     * 当前地图的展示名：与「地图」页列表保持一致 —— 以地图列表里该地图的 display_name 为准
     * （为空则用地图名），列表里没有这张地图时（列表未加载完）才回退到后端上报的显示名。
     *
     * 不直接采信 WS 的 selected_map_display_name：后端切图后该字段可能是上一张地图的显示名
     * （selected_map 与 selected_map_display_name 不一致），会导致「自动/管理」与「地图」页
     * 显示成两张不同的地图。
     */
    private fun resolveCurrentMapLabel(name: String?, displayName: String?): String? {
        if (name.isNullOrEmpty()) return null
        val item = _mapListResponse.value?.data?.maps?.firstOrNull { it.name == name }
        if (item != null) return item.displayName.takeIf { it.isNotEmpty() } ?: name
        return displayName?.takeIf { it.isNotEmpty() } ?: name
    }

    /** 格式化后的地图显示名称，供直接读取 */
    val formattedMapName: String?
        get() = resolveCurrentMapLabel(_currentMapName.value, _currentMapDisplayName.value)

    /** 格式化后的地图显示名称（StateFlow，供 UI 响应式订阅；地图列表加载完成后同样会重新发射） */
    val formattedMapNameFlow: StateFlow<String?> = kotlinx.coroutines.flow.combine(
        _currentMapName, _currentMapDisplayName, _mapListResponse
    ) { name, displayName, _ ->
        resolveCurrentMapLabel(name, displayName)
    }.stateIn(
        _scope,
        kotlinx.coroutines.flow.SharingStarted.WhileSubscribed(5000),
        null
    )

    // ── 栅格地图缓存（按地图名缓存，避免区域/标点管理等界面重复下载）──
    private const val MAP_GRID_CACHE_MAX = 2
    private val mapGridCache = LinkedHashMap<String, SbGridMapData>(4, 0.75f, true)

    /** 当前图 + 最近预览图即可；更早的地图由 HTTP 磁盘缓存回源，避免多张大图长期常驻。 */
    private fun rememberMapGrid(name: String, grid: SbGridMapData) {
        mapGridCache.remove(name)
        mapGridCache[name] = grid
        while (mapGridCache.size > MAP_GRID_CACHE_MAX) {
            val eldest = mapGridCache.entries.iterator()
            if (eldest.hasNext()) {
                eldest.next()
                eldest.remove()
            }
        }
    }

    // ── 版本信息 ──
    private val _versionInfo = MutableStateFlow<VersionInfo?>(null)
    /** 当前机器人系统版本信息 */
    val versionInfo: StateFlow<VersionInfo?> = _versionInfo.asStateFlow()

    /** 刷新版本信息（从服务端重新获取） */
    suspend fun refreshVersionInfo() {
        val api = _apiClient ?: return
        try {
            val result = api.fetchVersion()
            val version = when (result) {
                is ApiResult.Success -> result.data
                else -> null
            }
            _versionInfo.value = version?.toDisplayVersion()
            LogUtils.d("RobotManager", "refreshVersionInfo: ${version?.version}")
        } catch (e: Exception) {
            LogUtils.e("RobotManager", "refreshVersionInfo 异常: ${e.message}")
        }
    }

    /**
     * 版本信息落地统一转成**展示口径**：去掉 `-grinder-s1` 这类构建后缀。
     * 后端 APP_VERSION 带后缀（标识机型/板型），平台与 UI 都按 semver 主体认版本。
     */
    private fun VersionInfo.toDisplayVersion(): VersionInfo = copy(
        version = Fmt.version(version),
        remoteVersion = Fmt.version(remoteVersion),
    )

    // ── 机型（见车机 config/models/<robot_type>.yaml；可远程配置，随刷新更新）──
    private val _robotInfo = MutableStateFlow<RobotInfo?>(null)
    /** 当前机器人信息（含机型 robot_type） */
    val robotInfo: StateFlow<RobotInfo?> = _robotInfo.asStateFlow()

    /** 刷新机器人信息（含机型，从服务端重新获取） */
    suspend fun refreshRobotInfo() {
        val api = _apiClient ?: return
        try {
            val result = api.fetchRobotInfo()
            val info = when (result) {
                is ApiResult.Success -> result.data
                else -> null
            }
            _robotInfo.value = info
            LogUtils.d("RobotManager", "refreshRobotInfo: robot_type=${info?.robotType}")
        } catch (e: Exception) {
            LogUtils.e("RobotManager", "refreshRobotInfo 异常: ${e.message}")
        }
    }

    // ── 数据加载状态 ──
    private val _dataLoaded = MutableStateFlow(false)
    /** 所有数据（地图列表/版本/地图栅格/标注点/区域）是否已加载完成 */
    val dataLoaded: StateFlow<Boolean> = _dataLoaded.asStateFlow()

    private val _hasTimeoutError = MutableStateFlow(false)
    /** 是否发生超时错误（地图列表或地图栅格加载超时） */
    val hasTimeoutError: StateFlow<Boolean> = _hasTimeoutError.asStateFlow()

    fun resetDataLoaded() {
        _dataLoaded.value = false
        _hasTimeoutError.value = false
        mapGridCache.clear()
    }

    /** 地图总数（派生值） */
    val mapCount: Int get() = _mapListResponse.value?.data?.maps?.size ?: 0

    // ── 告警检测状态（去重） ──
    // 由 msgExecutor 线程读改写，resetAlertDetection() 由主线程（连接/断开回调）调用，故加 @Volatile
    @Volatile
    private var lastFaultFingerprint: String? = null
    @Volatile
    private var lastRawRobotStatus: String? = null

    /** 重置告警检测状态（连接断开/重连时） */
    private fun resetAlertDetection() {
        lastFaultFingerprint = null
        lastRawRobotStatus = null
    }

    // ── 初始化配置 ──
    fun configure(host: String, port: Int) {
        _host = host
        _port = port
        // 空地址会生成非法 Retrofit baseUrl（"http://:port/"）并抛 IllegalArgumentException 致崩溃；
        // 正常登录流程地址非空，此兜底仅防异常路径（如进程重启后偏好为空）。
        _apiClient = if (host.isBlank()) null else ApiClient(host, port)
    }

    // ── WebSocket 连接 ──
    fun connect() {
        _connecting = true
        var ws: WebSocketManager? = null
        ws = WebSocketManager(
            host = _host,
            port = _port,
            onConnected = {
                // 只认当前 socket：被登录/重连替换掉的旧 socket，其迟到回调一律忽略，
                // 否则会串扰状态（旧回调先/后于新连接到达都会把连接状态搞错）
                if (ws === _wsManager) {
                    LogUtils.i("RobotManager", "✅ WebSocket 连接成功: $_host:$_port")
                    _connecting = false
                    _connected = true
                    _connectionState.value = true
                    // 同步到全局 RobotState，顶栏连接状态据此渲染
                    RobotState.setConnectionState(true)
                    GlobalAlertBus.postReconnected()
                    // 重连时重置告警检测状态
                    resetAlertDetection()
                } else {
                    LogUtils.w("RobotManager", "忽略过期连接的 onConnected（socket 已被替换）")
                }
            },
            onDisconnected = {
                if (ws === _wsManager) {
                    LogUtils.w("RobotManager", "◼️ WebSocket 已断开")
                    _connecting = false
                    _connected = false
                    _connectionState.value = false
                    // 同步到全局 RobotState，顶栏连接状态据此渲染
                    RobotState.setConnectionState(false)
                    // 用户主动断开时不发送失联告警
                    if (!_userInitiatedDisconnect) {
                        GlobalAlertBus.postDisconnected("WebSocket 连接已断开")
                    }
                    // 在回调中重置标志，确保下一次意外断开能正常触发
                    _userInitiatedDisconnect = false
                    // 断开时重置告警检测状态
                    resetAlertDetection()
                } else {
                    // 旧 socket 的迟到断开回调：只清用户断开标志，不发失联告警、不翻连接状态
                    _userInitiatedDisconnect = false
                    LogUtils.w("RobotManager", "忽略过期连接的 onDisconnected（socket 已被替换，不发失联告警）")
                }
            },
            onMessage = { data ->
                if (ws === _wsManager) {
                    // 回调已在 WS reader 线程上，投递到单线程串行处理即可，不要再 post 主线程。
                    // 处理不过来时只保留最新一帧，不再逐条排队（见 postRealtime）。
                    postRealtime(ws, data)
                }
            },
            onError = { msg ->
                if (ws === _wsManager) {
                    LogUtils.e("RobotManager", "⛔ WS 错误: $msg")
                    _scope.launch { _connectionError.emit(msg) }
                } else {
                    LogUtils.w("RobotManager", "忽略过期连接错误: $msg")
                }
            },
            onReplyError = { msg ->
                if (ws === _wsManager) {
                    LogUtils.e("RobotManager", "⛔ 指令回复错误: $msg")
                    _scope.launch { _replyError.emit(msg) }
                }
            }
        )
        _wsManager?.disconnect()
        synchronized(msgLock) {
            // 旧连接待处理帧不再有意义，立即释放（可能持有 gridmap 等大字段）
            pendingMsg = null
            pendingMsgToken = null
        }
        _wsManager = ws
        _wsApi = ws?.let { WsApiService(it) }
        ws?.connect()
    }

    /**
     * 投递一帧实时数据。
     *
     * **处理不过来时只保留最新一帧**：新帧与尚未被消费的旧帧做字段级合并（新值覆盖旧值），
     * 而不是把旧帧继续排进无界队列。消费者取走的是"最新状态"，队列永远不会变长。
     *
     * 之所以合并而不是直接丢弃旧帧：推送是增量包，某个字段可能只在旧帧里出现一次，
     * 直接丢会让它一直停留在更早的值上；合并后这些字段仍能带到下一帧。
     *
     * 合并发生在 WS reader 线程（一次 40 多字段的对象 copy，开销很小），
     * 真正的状态应用仍由 [msgExecutor] 串行执行。
     */
    private fun postRealtime(token: WebSocketManager?, data: RealtimeData) {
        // 升级进度是低频一次性事件（主控在状态文件变化时推），不能参与状态帧合并
        // （mergeWith 不携带 update 字段，合并会把事件吞掉），直接排队交给升级弹窗。
        if (data.action == "upgrade_status") {
            msgExecutor.execute {
                if (token === _wsManager) UpgradeProgressWatcher.onPush(data.update)
            }
            return
        }

        val needSchedule = synchronized(msgLock) {
            val prev = pendingMsg
            pendingMsg = if (pendingMsgToken === token && prev != null) {
                data.mergeWith(prev)
            } else {
                // 没有待处理帧，或旧帧来自已被替换的连接：前者直接用新帧，后者丢弃旧帧
                data
            }
            pendingMsgToken = token
            if (msgDrainScheduled) {
                false
            } else {
                msgDrainScheduled = true
                true
            }
        }
        if (needSchedule) msgExecutor.execute { drainRealtime() }
    }

    /** 在 [msgExecutor] 上把待处理帧消费到空；消费期间新到的帧合并进下一轮 */
    private fun drainRealtime() {
        try {
            while (true) {
                val (token, data) = synchronized(msgLock) {
                    val t = pendingMsgToken
                    val d = pendingMsg
                    pendingMsg = null
                    pendingMsgToken = null
                    // 本轮已取走全部待处理数据，允许下一次投递重新调度
                    if (d == null) msgDrainScheduled = false
                    t to d
                }
                if (data == null) return
                handleRealtimeMessage(token, data)
            }
        } catch (e: Exception) {
            // 单帧处理异常不能让调度标志永久卡在 true：否则 postRealtime 之后一直认为
            // 已有 drain 在排队，新帧只合并不消费 —— 整页数据从此不再刷新（WS 仍连着，
            // 顶栏也显示已连接）。这里复位标志，让下一帧重新排队消费。
            LogUtils.e("RobotManager", "✗ 实时消息处理异常，已跳过本帧: ${e.message}")
            synchronized(msgLock) { msgDrainScheduled = false }
        }
    }

    /**
     * 处理一条实时推送 —— 运行在 [msgExecutor] 单线程上，不是主线程。
     *
     * @param token 收到这条消息的 socket。排队等待期间连接可能已被登录/重连替换，
     *   处理前再确认一次，避免旧 socket 的迟到消息覆盖新连接的状态。
     */
    private fun handleRealtimeMessage(token: WebSocketManager?, data: RealtimeData) {
        if (token == null || token !== _wsManager) return

        _realtimeData.value = data.mergeWith(_realtimeData.value)
        if (!data.selectedMapDisplayName.isNullOrEmpty()) {
            _currentMapDisplayName.value = data.selectedMapDisplayName
        }
        val merged = _realtimeData.value
        // 同步到全局 RobotState（顶栏/遥控页等订阅 stateFlow 的界面依赖此数据）
        RobotState.update(merged ?: data)
        // 作业速度是车机共享参数。无论是哪台平板调整，均以 WS 回传的车机值为准
        // 回填本地滑杆，避免多平板各显示各的数值。
        (merged ?: data).grinder?.let { grinder ->
            grinder.workSpeed?.takeIf { it.isFinite() && it > 0f }?.let { mps ->
                ControlSpeedStore.setLinearMmS((mps * 1000f).roundToInt().toFloat())
            }
            grinder.turnSpeed?.takeIf { it.isFinite() && it > 0f }?.let { rad ->
                val pct = (rad - ControlSpeedStore.WORK_TURN_RAD_S_MIN) /
                    (ControlSpeedStore.WORK_TURN_RAD_S_MAX -
                        ControlSpeedStore.WORK_TURN_RAD_S_MIN) * 100f
                ControlSpeedStore.setAngularPercent(pct.roundToInt().toFloat())
            }
        }
        // 首次收到全量数据时打印日志
        if (data.isFull == true && merged != null) {
            LogUtils.d("RobotManager", "首次全量数据: origin_required=${merged.originRequired}, selected_map=${merged.selectedMap}, robot_mode=${merged.robotMode}")
        }
        // 在接收到消息时检测各种告警（故障、机器人状态）
        detectAlerts(data)
        // 从 ws_status 更新原点状态（用合并后的全量数据，避免增量中无该字段时误重置）
        updateOriginStatus(merged ?: data)
    }

    fun disconnect() {
        _userInitiatedDisconnect = true
        _connecting = false
        _wsManager?.disconnect()
        _wsManager = null
        synchronized(msgLock) {
            pendingMsg = null
            pendingMsgToken = null
        }
        _connected = false
        _connectionState.value = false
        // 同步到全局 RobotState，顶栏连接状态据此渲染
        RobotState.setConnectionState(false)
        mapGridCache.clear()
    }

    // ── WebSocket 发送（callback 版：高频 fire-and-forget，如摇杆 move/stop）──
    fun sendMove(x: Double, y: Double, az: Double = 0.0) {
        _wsApi?.sendMove(x, y, az)
    }
    fun sendStop() {
        _wsApi?.sendStop()
    }

    /**
     * 急停（遥控页 / 建图页共用一套口径）：停止行走 + 升降停 + VFD 停 + WS 停车。
     * 三条 REST 并行下发、单条失败不影响其余，最后再补一发 WS 停车。
     */
    suspend fun emergencyStop() {
        val api = _apiClient
        coroutineScope {
            launch { runCatching { api?.stopRobot() } }
            launch { runCatching { api?.sendLiftCmd(Config.LiftCmd.STOP) } }
            launch { runCatching { api?.vfdStop() } }
        }
        sendStop()
    }
    fun sendStatusRequest() = _wsApi?.sendStatusRequest()
    fun sendLiftCmd(cmd: Int) = _wsApi?.sendLiftCmd(cmd)
    /** 通过 WebSocket 切换地图（callback 版，兼容旧调用） */
    fun sendSelectMap(name: String,
                      onSuccess: ((Map<String, Any?>) -> Unit)? = null,
                      onFailure: ((String) -> Unit)? = null) {
        LogUtils.d("RobotManager", "sendSelectMap: name=$name, _wsApi is ${if (_wsApi != null) "OK" else "NULL"}")
        _wsApi?.sendSelectMap(name, onSuccess, onFailure)
    }

    // ── WebSocket 发送（suspend 版：与 REST 层统一为挂起风格，适合"发指令等结果"）──

    /** 通过 WebSocket 切换地图，挂起等待服务端回复。
     *  @throws WsApiException 发送失败 / 超时 / 服务端 error */
    suspend fun switchMap(name: String): Map<String, Any?> {
        val api = _wsApi ?: throw WsApiException("WebSocket 未连接")
        return api.awaitSelectMap(name)
    }

    /** 手动移动（挂起版），3 值全 0 不发送（停止走 sendStop） */
    suspend fun move(x: Double, y: Double, az: Double = 0.0): Map<String, Any?> {
        val api = _wsApi ?: throw WsApiException("WebSocket 未连接")
        return api.awaitMove(x, y, az)
    }

    suspend fun stop(): Map<String, Any?> {
        val api = _wsApi ?: throw WsApiException("WebSocket 未连接")
        return api.awaitStop()
    }

    /** 升降控制（挂起版） */
    suspend fun lift(cmd: Int): Map<String, Any?> {
        val api = _wsApi ?: throw WsApiException("WebSocket 未连接")
        return api.awaitLift(cmd)
    }

    /** 设置当前地图名（重命名/删除后同步本地状态） */
    fun setCurrentMapName(name: String?) {
        _currentMapName.value = name
        if (name == null) {
            _mapDimensions.value = null
        } else {
            updateMapDimensions()
        }
        if (name == null) {
            _currentMapDisplayName.value = null
            _currentMapData.value = null
            _mapPoints.value = emptyList()
            _mapAreas.value = emptyList()
            mapGridCache.clear()
        }
    }

    /**
     * 获取指定地图的栅格数据，优先返回内存缓存，避免区域管理 / 标点管理等界面
     * 每次进入都重复下载同一张地图。仅缓存未命中时才请求后端。
     *
     * @param mapName 地图名，null 时使用当前地图名
     * @return 栅格数据，未命中且请求失败时返回 null
     */
    suspend fun getMapGrid(mapName: String? = null): SbGridMapData? {
        val name = mapName ?: _currentMapName.value ?: return null
        mapGridCache[name]?.let { return it }
        val detailResult = _apiClient?.fetchMapDetail(name)
        val detail = when (detailResult) {
            is ApiResult.Success -> detailResult.data
            else -> return null
        }
        if (!detail.available) return null
        val grid = detail.toSbGridMapData()
        rememberMapGrid(name, grid)
        return grid
    }

    /**
     * 读取【当前地图】的缓存栅格（连接成功 / 切换成功后由 fetchAllMapData 写入）。
     * 不触发任何网络请求，供导航页等需要当前地图的地方统一使用。
     */
    fun getCurrentMapGrid(): SbGridMapData? = mapGridCache[_currentMapName.value]

    /** 清除栅格缓存（地图切换/重新连接时调用），传 null 清空全部 */
    fun clearMapGridCache(mapName: String? = null) {
        if (mapName == null) mapGridCache.clear() else mapGridCache.remove(mapName)
    }

    // ── 地图数据拉取 ──
    /** fetchAllMapData 并发去重标记：加载过程中再次触发（WS 推送 / preloadAllData / 页面切换）时跳过 */
    @Volatile
    private var mapDataLoadingInFlight = false

    /**
     * 拉取地图列表 / 当前地图 / 标注点，更新对应的 StateFlow。
     * @param mapName 指定要加载的地图名，null 时使用 _currentMapName 或列表第一张
     */
    suspend fun fetchAllMapData(mapName: String? = null, mapDisplayName: String? = null) {
        if (mapDataLoadingInFlight) {
            LogUtils.d("RobotManager", "fetchAllMapData: 已有加载任务进行中，跳过本次重复调用 target=$mapName")
            return
        }
        mapDataLoadingInFlight = true
        val api = _apiClient ?: run {
            LogUtils.w("RobotManager", "fetchAllMapData: _apiClient 为空")
            mapDataLoadingInFlight = false
            return
        }
        try {
            // 1. 确定要加载的地图名（优先传入的 mapName，其次已缓存的地图名）
            val targetName = mapName ?: _currentMapName.value
            LogUtils.d("RobotManager", "fetchAllMapData: targetName=$targetName (mapName=$mapName, _currentMapName=${_currentMapName.value})")

            // 2. 更新当前地图名（先更新，后续 collect 会感知）
            _currentMapName.value = targetName
            if (mapDisplayName != null) {
                _currentMapDisplayName.value = mapDisplayName
            }

            // 3. 加载当前地图栅格数据
            LogUtils.d("RobotManager", "fetchAllMapData: 开始 loadSavedMap(${targetName ?: "null"})")
            val mapDataResult = if (targetName != null && targetName.isNotEmpty()) api.loadSavedMap(targetName) else api.loadSavedMap()
            val mapData = when (mapDataResult) {
                is ApiResult.Success -> mapDataResult.data
                else -> null
            }
            LogUtils.d("RobotManager", "fetchAllMapData: loadSavedMap 返回 available=${mapData?.available}, null=${mapData == null}")

            // 从服务端返回的数据中获取实际地图名（首次调用不传参时使用）
            val actualMapName = mapData?.name.takeIf { !it.isNullOrEmpty() } ?: targetName
            if (actualMapName != null && actualMapName != _currentMapName.value) {
                _currentMapName.value = actualMapName
            }
            // 同步当前地图的尺寸/面积（供地图组件直接显示，无需自行计算）
            updateMapDimensions()

            // ── 写入栅格缓存（连接成功 / 切换成功的统一缓存入口）──
            // 先于 _currentMapData 赋值，保证所有订阅者在收到通知时即可从缓存读取，
            // 避免区域管理 / 标点管理 / 导航等界面重复下载同一张地图。
            if (mapData != null && mapData.available && !actualMapName.isNullOrEmpty()) {
                rememberMapGrid(actualMapName, mapData.toSbGridMapData())
            }

            _currentMapData.value = mapData

            if (actualMapName != null) {
                // 标注点与区域都只依赖地图名，可并发加载；两者结束后再一次性更新状态。
                coroutineScope {
                    LogUtils.d("RobotManager", "fetchAllMapData: 开始并发加载标注点/区域($actualMapName)")
                    val landmarksDeferred = async { api.fetchLandmarks(actualMapName) }
                    val areasDeferred = async { api.fetchMapAreas(actualMapName) }

                    val landmarksResult = landmarksDeferred.await()
                    val items = when (landmarksResult) {
                        is ApiResult.Success -> landmarksResult.data.data?.items ?: emptyList()
                        is ApiResult.Error -> emptyList()
                    }
                    val areasResult = areasDeferred.await()
                    val areas = when (areasResult) {
                        is ApiResult.Success -> areasResult.data
                        is ApiResult.Error -> emptyList()
                    }

                    LogUtils.d("RobotManager", "fetchAllMapData: fetchLandmarks 返回 ${items.size} 个标注点")
                    LogUtils.d("RobotManager", "fetchAllMapData: fetchMapAreas 返回 ${areas.size} 个区域")
                    _mapPoints.value = items
                    _mapAreas.value = areas
                }
            } else {
                LogUtils.w("RobotManager", "fetchAllMapData: 无地图名，跳过加载标注点/区域")
                _mapPoints.value = emptyList()
                _mapAreas.value = emptyList()
            }

            LogUtils.d("RobotManager", "地图数据已刷新: name=$actualMapName, available=${mapData?.available}, landmarks=${_mapPoints.value.size}, areas=${_mapAreas.value.size}")

            // 6. 原点状态由 ws_status 实时推送，本地不再维护

            if (_mapListResponse.value != null && _versionInfo.value != null) {
                _dataLoaded.value = true
            }
        } catch (e: Exception) {
            LogUtils.e("RobotManager", "fetchAllMapData 失败: ${e.javaClass.simpleName}: ${e.message}")
        } finally {
            mapDataLoadingInFlight = false
        }
    }

    /**
     * 登录成功后一次性预加载所有数据：地图列表 + 当前地图 + 标注点。
     * 各 Fragment 通过 StateFlow 消费，无需重复请求。
     */
    suspend fun preloadAllData() {
        LogUtils.d("RobotManager", "preloadAllData: 开始预加载...")
        val api = _apiClient
        LogUtils.d("RobotManager", "preloadAllData: _apiClient=${api != null}, host=$_host")

        // 地图列表 / 版本 / 机型互不依赖，并发请求把首屏等待从三次网络往返压缩为一次。
        // 三项各自捕获异常，某一项失败时其余数据仍会正常落地。
        coroutineScope {
            val mapsDeferred = async<MapListResponse?> {
                var maps: MapListResponse? = null
                try {
                    withTimeoutOrNull(15_000) {
                        val result = api?.fetchMapsList()
                        if (result is ApiResult.Success) maps = result.data
                    }
                    if (maps == null) {
                        LogUtils.w("RobotManager", "preloadAllData: /api/slam/maps 加载超时")
                        _hasTimeoutError.value = true
                    }
                } catch (e: CancellationException) {
                    throw e
                } catch (e: Exception) {
                    LogUtils.e("RobotManager", "preloadAllData: /api/slam/maps 加载失败: ${e.message}")
                    _hasTimeoutError.value = true
                }
                LogUtils.d("RobotManager", "preloadAllData: fetchMapsList 返回 list=${maps?.data?.maps?.size}, data=${maps?.data != null}")
                _mapListResponse.value = maps
                updateMapDimensions()
                maps
            }

            val versionDeferred = async {
                try {
                    val versionResult = api?.fetchVersion()
                    val version = when (versionResult) {
                        is ApiResult.Success -> versionResult.data
                        else -> null
                    }
                    LogUtils.d("RobotManager", "preloadAllData: fetchVersion 返回 version=${version?.version}")
                    _versionInfo.value = version?.toDisplayVersion()
                } catch (e: CancellationException) {
                    throw e
                } catch (e: Exception) {
                    LogUtils.e("RobotManager", "preloadAllData: fetchVersion 异常: ${e.message}")
                }
            }

            val robotInfoDeferred = async {
                try {
                    val infoResult = api?.fetchRobotInfo()
                    val info = when (infoResult) {
                        is ApiResult.Success -> infoResult.data
                        else -> null
                    }
                    LogUtils.d("RobotManager", "preloadAllData: fetchRobotInfo 返回 robot_type=${info?.robotType}")
                    _robotInfo.value = info
                } catch (e: CancellationException) {
                    throw e
                } catch (e: Exception) {
                    LogUtils.e("RobotManager", "preloadAllData: fetchRobotInfo 异常: ${e.message}")
                }
            }

            versionDeferred.await()
            robotInfoDeferred.await()
            mapsDeferred.await()
        }

        // 栅格 / 标点 / 区域属于地图页和自动页的重数据，不在看板首屏同步加载。
        // 页面真正可见时通过 ensureCurrentMapDataLoaded() 按需拉取。
        _dataLoaded.value = true

        LogUtils.d("RobotManager", "preloadAllData: 完成")
    }

    /**
     * 实时层收到当前地图名变化时只同步轻量身份信息。
     * 大栅格数据由实际可见的地图/自动页面按需加载，避免登录后在看板页突发下载整张地图。
     */
    fun syncSelectedMapSelection(mapName: String?, displayName: String?) {
        if (mapName.isNullOrBlank()) return
        val changed = mapName != _currentMapName.value
        _currentMapName.value = mapName
        if (!displayName.isNullOrBlank()) {
            _currentMapDisplayName.value = displayName
        }
        if (changed) {
            _currentMapData.value = null
            _mapPoints.value = emptyList()
            _mapAreas.value = emptyList()
        }
        updateMapDimensions()
    }

    /** 确保当前地图的栅格、标点和区域已经加载；地图/自动页可见时调用。 */
    suspend fun ensureCurrentMapDataLoaded(): Boolean {
        val mapName = _currentMapName.value?.takeIf { it.isNotBlank() } ?: return false
        if (_currentMapData.value != null) return true
        fetchAllMapData(mapName, resolvedCurrentMapDisplayName())
        return _currentMapData.value != null
    }

    private fun resolvedCurrentMapDisplayName(): String? =
        resolveCurrentMapLabel(_currentMapName.value, _currentMapDisplayName.value)

    /** 手动刷新当前地图数据（例如用户选择另一张地图后） */
    suspend fun refreshMapData() {
        fetchAllMapData(_currentMapName.value)
    }

    /**
     * 清空当前地图的标注点与区域（结束建图 / 切换地图时调用，避免残留数据串场景）。
     * 只清内存 StateFlow，不影响服务端数据。
     */
    fun clearMapMarkersAndAreas() {
        _mapPoints.value = emptyList()
        _mapAreas.value = emptyList()
        LogUtils.d("RobotManager", "已清空全局标注点/区域缓存")
    }

    // ── 区域管理 ──

    /** 添加区域到当前地图，成功后自动刷新区域列表 */
    suspend fun addMapArea(name: String, type: String, points: List<List<Double>>): Pair<Boolean, String> {
        val api = _apiClient ?: return false to "API 客户端未初始化"
        val mapName = _currentMapName.value ?: return false to "请先选择地图"
        return try {
            val result = api.addArea(mapName, name, type, points)
            when (result) {
                is ApiResult.Success -> {
                    val areasResult = api.fetchMapAreas(mapName)
                    _mapAreas.value = when (areasResult) {
                        is ApiResult.Success -> areasResult.data
                        is ApiResult.Error -> emptyList()
                    }
                    true to "区域已添加"
                }
                is ApiResult.Error -> false to result.message
            }
        } catch (e: Exception) {
            false to "添加失败: ${e.message}"
        }
    }

    /** 删除当前地图的区域，成功后自动刷新区域列表 */
    suspend fun deleteMapArea(areaId: String): Pair<Boolean, String> {
        val api = _apiClient ?: return false to "API 客户端未初始化"
        val mapName = _currentMapName.value ?: return false to "请先选择地图"
        return try {
            val result = api.deleteArea(mapName, areaId)
            when (result) {
                is ApiResult.Success -> {
                    val areasResult = api.fetchMapAreas(mapName)
                    _mapAreas.value = when (areasResult) {
                        is ApiResult.Success -> areasResult.data
                        is ApiResult.Error -> emptyList()
                    }
                    true to "区域已删除"
                }
                is ApiResult.Error -> false to result.message
            }
        } catch (e: Exception) {
            false to "删除失败: ${e.message}"
        }
    }

    /** 更新当前地图的区域（名称、类型；points 非空时同时更新顶点，用于调整区域范围） */
    suspend fun updateMapArea(
        areaId: String, name: String, type: String,
        points: List<List<Double>>? = null
    ): Pair<Boolean, String> {
        val api = _apiClient ?: return false to "API 客户端未初始化"
        val mapName = _currentMapName.value ?: return false to "请先选择地图"
        return try {
            val result = api.updateArea(mapName, areaId, name, type, points)
            when (result) {
                is ApiResult.Success -> {
                    val areasResult = api.fetchMapAreas(mapName)
                    _mapAreas.value = when (areasResult) {
                        is ApiResult.Success -> areasResult.data
                        is ApiResult.Error -> emptyList()
                    }
                    true to "区域已更新"
                }
                is ApiResult.Error -> false to result.message
            }
        } catch (e: Exception) {
            false to "更新失败: ${e.message}"
        }
    }

    /** 设置机器人定位原点 */
    suspend fun setRobotOrigin(x: Double, y: Double, theta: Double = 0.0,
                               odomX: Double? = null, odomY: Double? = null): Map<String, Any>? {
        val api = _apiClient ?: return null
        val mapName = _currentMapName.value ?: return null
        try {
            val result = api.setRobotOrigin(mapName, x, y, theta, odomX, odomY)
            return when (result) {
                is ApiResult.Success -> {
                    _localizationSeq.value += 1
                    mapOf("success" to true, "message" to "设置成功")
                }
                is ApiResult.Error -> mapOf("success" to false, "message" to result.message)
            }
        } catch (e: Exception) {
            LogUtils.e("RobotManager", "setRobotOrigin 异常: ${e.message}")
            // Socket closed / 空消息等网络异常给出可读提示，避免对话框只显示 null
            val reason = e.message?.takeIf { it.isNotBlank() } ?: "网络异常或后端未响应"
            return mapOf("success" to false, "message" to "设置异常: $reason")
        }
    }

    /** 全局自动定位原点（无需手动选点），返回 {success, message, x, y} */
    suspend fun autoRobotOrigin(): Map<String, Any>? {
        val api = _apiClient ?: return null
        val mapName = _currentMapName.value ?: return null
        try {
            val result = api.autoRobotOrigin(mapName)
            return when (result) {
                is ApiResult.Success -> {
                    _localizationSeq.value += 1
                    val payload = result.data.data as? Map<*, *> ?: emptyMap<String, Any>()
                    mapOf(
                        "success" to true,
                        "message" to "定位成功",
                        "x" to (payload["x"] as? Double ?: 0.0),
                        "y" to (payload["y"] as? Double ?: 0.0),
                        "yaw" to (payload["yaw"] as? Double ?: 0.0)
                    )
                }
                is ApiResult.Error -> mapOf("success" to false, "message" to result.message)
            }
        } catch (e: Exception) {
            LogUtils.e("RobotManager", "autoRobotOrigin 异常: ${e.message}")
            val reason = e.message?.takeIf { it.isNotBlank() } ?: "网络异常或后端未响应"
            return mapOf("success" to false, "message" to "自动定位异常: $reason")
        }
    }

    // ── 登录/登出 ──
    /** 登录成功时调用：保存信息并连接 WebSocket */
    fun onLogin(host: String, port: Int) {
        configure(host, port)
        connect()
    }

    /** 登出时调用：断开连接并清理 */
    fun onLogout() {
        disconnect()
        _apiClient = null
        _mapListResponse.value = null
        _currentMapData.value = null
        _mapPoints.value = emptyList()
        _currentMapName.value = null
        _versionInfo.value = null
        _robotInfo.value = null
    }

    override fun toString(): String {
        return "RobotManager(host=$_host, port=$_port, connected=$_connected)"
    }

    /**
     * 检测实时数据中的告警并发布到全局告警总线
     */
    private fun detectAlerts(data: RealtimeData) {
        // 检测机器人状态异常
        data.robotStatus?.let { newStatus ->
            if (lastRawRobotStatus != newStatus) {
                lastRawRobotStatus = newStatus
                if (newStatus != "online") {
                    val statusText = Config.RobotStatus.fromRaw(newStatus)
                    GlobalAlertBus.postRobotStatusAbnormal(statusText, data.robotStatusReason)
                } else {
                    GlobalAlertBus.postRobotStatusNormal()
                }
            }
        }

        // 检测故障
        data.robotErr?.errors?.let { errors ->
            val active = errors.filter { it.active }
            if (active.isNotEmpty()) {
                val fp = active.joinToString("|") { "${it.code}:${it.active}" }
                if (lastFaultFingerprint != fp) {
                    lastFaultFingerprint = fp
                    GlobalAlertBus.postFaultDetected(active)
                }
            } else if (lastFaultFingerprint != null) {
                lastFaultFingerprint = null
                GlobalAlertBus.postFaultCleared()
            }
        }
    }
}
