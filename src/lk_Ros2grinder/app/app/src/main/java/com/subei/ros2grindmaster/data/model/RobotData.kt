package com.subei.ros2grindmaster.data.model

import com.google.gson.Gson
import com.google.gson.annotations.SerializedName
import com.subei.ros2grindmaster.config.Config
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbGridMapData
import java.io.Serializable

data class RealtimeData(
    @SerializedName("linear_x") val linearX: Double? = null,
    @SerializedName("angular_z") val angularZ: Double? = null,
    val uptime: UptimeData? = null,
    val system: SystemData? = null,
    @SerializedName("client_count") val clientCount: Int? = null,
    // 参数版本号：任一客户端保存/恢复默认参数后 +1，用于多端参数页自动刷新
    @SerializedName("params_rev") val paramsRev: Int? = null,
    @SerializedName("robot_mode") val robotMode: String? = null,
    @SerializedName("robot_direction") val robotDirection: String? = null,
    @SerializedName("robot_status") val robotStatus: String? = null,
    @SerializedName("robot_status_reason") val robotStatusReason: String? = null,
    @SerializedName("selected_map") val selectedMap: String? = null,
    @SerializedName("selected_map_display_name") val selectedMapDisplayName: String? = null,
    val odom: OdomData? = null,
    @SerializedName("map_pose") val mapPose: MapData? = null,
    val ros2: Ros2Data? = null,
    val nav: NavData? = null,
    val slam: SlamData? = null,
    @SerializedName("chassis_fb") val chassisFb: ChassisData? = null,
    val lift: LiftData? = null,
    @SerializedName("robot_err") val robotErr: ErrorData? = null,
    @SerializedName("msg_status") val msgStatus: MsgStatusData? = null,
    val gridmap: GridMapData? = null,
    @SerializedName("map_diff") val mapDiff: MapDiffData? = null,
    // 建图进度（仅 is_mapping 时由后端 ws_broadcast 附带）
    @SerializedName("mapping_progress") val mappingProgress: MappingProgressData? = null,
    val status: String? = null,
    val action: String? = null,
    val message: String? = null,
    @SerializedName("request_id") val requestId: String? = null,
    @SerializedName("isfull") val isFull: Boolean? = null,
    @SerializedName("origin_required") val originRequired: Boolean? = null,
    // ── 研磨机专用字段（WS 推送）──
    val vfd: VfdWsData? = null,
    @SerializedName("ndt_confidence") val ndtConfidence: NdtConfidenceData? = null,
    @SerializedName("segment_progress") val segmentProgress: String? = null,
    // 作业状态（车机 /job_state 透传）: idle(无路径) / ready(有路径未跑) / running(执行中) / paused(停止后可续)
    @SerializedName("job_state") val jobState: String? = null,
    // 自动暂停原因（车机 /job_pause_reason 透传，仅 paused 期间有效）:
    // "loc_conf_low" = 定位置信度看门狗触发 / "loc_status_low" = 定位状态位退化 /
    // "loc_fault" 等执行端自停 → App 据此弹对应对话框（判定唯一在车机）
    @SerializedName("pause_reason") val pauseReason: String? = null,
    // 暂停原因详情（车机下发**触发时刻**的 percent/threshold/window_s/status）:
    // App 只显示这里的值，不能现读 ndtConfidence —— 弹框时置信度可能已回升
    @SerializedName("pause_reason_detail") val pauseReasonDetail: PauseReasonDetailData? = null,
    // 横偏发散告警（执行端 /path_follower/lateral 透传）:
    // 横偏连续 10s >15cm 且仍在增大 → 执行端已自动降速 50%，作业仍在继续。
    // 只提示不弹框；回落 <13cm 由执行端发 ok 清除（App 只看 lateralWarn 的边沿）
    @SerializedName("lateral_warn") val lateralWarn: Boolean? = null,
    @SerializedName("lateral_cross") val lateralCross: Float? = null,
    // 是否有"上次作业被断电/重启打断、待用户确认继续/放弃"的现场：
    // 后端 resume_pending（落盘的 nav_stage 是 running/resuming，或车机 /job_state=paused）
    @SerializedName("resume_pending") val resumePending: Boolean? = null,
    @SerializedName("path_variant") val pathVariant: Int? = null,
    @SerializedName("edge_sweep") val edgeSweep: Boolean? = null,
    @SerializedName("working_width") val workingWidth: Float? = null,
    @SerializedName("robot_width") val robotWidth: Float? = null,
    @SerializedName("obstacle_mode") val obstacleMode: String? = null,
    @SerializedName("grinder") val grinder: GrinderStateData? = null,
    @SerializedName("region_stats") val regionStats: RegionStatsData? = null,
    val aux: AuxState? = null,
    val io: IoState? = null,
    /**
     * 主控升级状态帧（action=upgrade_status）携带的状态。
     * 单独放在 update 下、不复用本类的 status/message —— 那两个键是指令回复的语义
     * （success/error），与升级的 updating/done 同名不同义。
     */
    val update: UpdateStatusResponse? = null
) {
    /** 推送数据中与弹窗相关的字段定义 */
    val dialogTriggers: List<String> get() = buildList {
        if (robotStatus != null && robotStatus != "online") add("状态")
        if (robotErr?.errors?.isNotEmpty() == true) add("故障")
    }

    /** 日志标识：标记推送数据中包含的模块 */
    val logMarker: String get() = buildString {
        if (nav != null) append("+导航")
        dialogTriggers.forEach { append("+弹窗$it") }
    }

    /**
     * 合并 WebSocket 推送数据。
     * - isFull == true 时直接返回自身（全量替换）
     * - 否则将自身非 null 字段合并到 [current] 中
     * - nav 以 delta 为准：delta 中没有则清空（不保留旧值）
     *
     * 注意：使用字段级 copy 而非 Gson 整树序列化，避免在推送高频（0.5s/次）
     * 且数据含大字段（full_path_pts、io 等）时阻塞主线程导致点击超时。
     */
    fun mergeWith(current: RealtimeData?): RealtimeData {
        if (isFull == true || current == null) return this
        return current.copy(
            linearX = linearX ?: current.linearX,
            angularZ = angularZ ?: current.angularZ,
            uptime = uptime ?: current.uptime,
            system = system ?: current.system,
            clientCount = clientCount ?: current.clientCount,
            paramsRev = paramsRev ?: current.paramsRev,
            robotMode = robotMode ?: current.robotMode,
            robotDirection = robotDirection ?: current.robotDirection,
            robotStatus = robotStatus ?: current.robotStatus,
            robotStatusReason = robotStatusReason ?: current.robotStatusReason,
            selectedMap = selectedMap ?: current.selectedMap,
            selectedMapDisplayName = selectedMapDisplayName ?: current.selectedMapDisplayName,
            odom = odom ?: current.odom,
            mapPose = mapPose ?: current.mapPose,
            ros2 = ros2 ?: current.ros2,
            // nav 以 delta 为准：delta 中为 null 则清空
            nav = nav,
            slam = slam ?: current.slam,
            chassisFb = chassisFb ?: current.chassisFb,
            lift = lift ?: current.lift,
            robotErr = robotErr ?: current.robotErr,
            msgStatus = msgStatus ?: current.msgStatus,
            gridmap = gridmap ?: current.gridmap,
            mapDiff = mapDiff ?: current.mapDiff,
            mappingProgress = mappingProgress ?: current.mappingProgress,
            // status/action/message/requestId/isfull 不参与合并，保留 current 原值
            status = current.status,
            action = current.action,
            message = current.message,
            requestId = current.requestId,
            isFull = current.isFull,
            originRequired = originRequired ?: current.originRequired,
            vfd = vfd ?: current.vfd,
            ndtConfidence = ndtConfidence ?: current.ndtConfidence,
            segmentProgress = segmentProgress ?: current.segmentProgress,
            jobState = jobState ?: current.jobState,
            pauseReason = pauseReason ?: current.pauseReason,
            pauseReasonDetail = pauseReasonDetail ?: current.pauseReasonDetail,
            lateralWarn = lateralWarn ?: current.lateralWarn,
            lateralCross = lateralCross ?: current.lateralCross,
            resumePending = resumePending ?: current.resumePending,
            pathVariant = pathVariant ?: current.pathVariant,
            edgeSweep = edgeSweep ?: current.edgeSweep,
            workingWidth = workingWidth ?: current.workingWidth,
            robotWidth = robotWidth ?: current.robotWidth,
            obstacleMode = obstacleMode ?: current.obstacleMode,
            grinder = grinder ?: current.grinder,
            regionStats = regionStats ?: current.regionStats,
            aux = aux ?: current.aux,
            io = io ?: current.io
        )
    }
}

data class UptimeData(val hours: Int = 0, val minutes: Int = 0, val seconds: Int = 0)

data class SystemData(
    @SerializedName("cpu_usage") val cpuUsage: Double? = null,
    @SerializedName("memory_usage") val memoryUsage: Double? = null,
    @SerializedName("current_time") val currentTime: String? = null
)

data class OdomData(
    val x: Double = 0.0,
    val y: Double = 0.0,
    val yaw: Double = 0.0,
    @SerializedName("yaw_deg") val yawDeg: Double = 0.0,
    @SerializedName("total_distance") val totalDistance: Double = 0.0,
    @SerializedName("linear_actual") val linearActual: Double = 0.0,
    @SerializedName("angular_actual") val angularActual: Double = 0.0
)

data class MapData(
    val x: Double = 0.0,
    val y: Double = 0.0,
    val yaw: Double = 0.0,
    @SerializedName("yaw_deg") val yawDeg: Double = 0.0,
    val available: Boolean = false
)

data class Ros2Data(
    val status: String? = null,
    @SerializedName("node_name") val nodeName: String? = null,
    @SerializedName("publish_count") val publishCount: Int = 0,
    @SerializedName("odom_count") val odomCount: Int = 0,
    @SerializedName("publishing_topics") val publishingTopics: List<String>? = null,
    @SerializedName("subscribing_topics") val subscribingTopics: List<String>? = null,
    @SerializedName("publish_rate_hz") val publishRateHz: Double? = null
)

data class NavData(
    val active: Boolean = false,
    val stage: String = "idle",
    @SerializedName("goal_x") val goalX: Double = 0.0,
    @SerializedName("goal_y") val goalY: Double = 0.0,
    val distance: Double? = null,
    @SerializedName("angle_error") val angleError: Double? = null,
    val progress: Int = 0,
    @SerializedName("obstacle_detected") val obstacleDetected: Boolean = false,
    @SerializedName("obstacle_distance") val obstacleDistance: Double = 0.0,
    @SerializedName("obstacle_direction") val obstacleDirection: String = "",
    @SerializedName("action_stage") val actionStage: String = "",
    val elapsed: Double = 0.0
)

data class SlamData(
    val available: Boolean = false,
    @SerializedName("is_mapping") val isMapping: Boolean = false
)

/** /api/slam/status 完整响应包装 */
data class SlamStatusResponse(
    val status: String = "",
    val data: SlamData? = null
)

/** /api/slam/save/status 完整响应包装 — 地图后台保存状态 */
data class SlamSaveStatusResponse(
    val status: String = "",
    val data: SlamSaveStatusData? = null
)

/** /api/slam/save/status 的 data — 结束建图后前端轮询用 */
data class SlamSaveStatusData(
    val saving: Boolean = false,
    val saved: Boolean = false,
    val failed: Boolean = false,
    @SerializedName("map_name") val mapName: String = "",
    val error: String = ""
)

/** /api/slam/map 完整响应包装 */
data class MapStatusApiResponse(
    val status: String = "",
    val data: MapStatusResponse? = null
)

/** /api/status 完整响应包装 */
data class StatusResponse(
    val status: String = "",
    val data: RealtimeData? = null
)

data class ChassisData(
    @SerializedName("bms_fb") val bmsFb: BmsData? = null,
    @SerializedName("ctrl_fb") val ctrlFb: CtrlData? = null,
    @SerializedName("error_fb") val errorFb: ErrorFbData? = null
)

data class BmsData(
    val soc: Int? = null,
    val voltage: Double? = null,
    val current: Double? = null,
    val capacity: Double? = null,
    val charging: Boolean? = null,
    @SerializedName("temp_high") val tempHigh: Double? = null,
    @SerializedName("temp_low") val tempLow: Double? = null
)

data class CtrlData(
    val gear: Int? = null,
    val velocity: Double? = null,
    val steering: Double? = null,
    val brake: Int? = null
)

data class ErrorFbData(
    @SerializedName("error_fb_level") val errorFbLevel: Int? = null
)

data class LiftData(val state: Int = 0)

data class ErrorData(val errors: List<ErrorItem>? = null)

data class ErrorItem(
    val code: String = "",
    val name: String = "",
    val level: String = "",
    val active: Boolean = false,
    @SerializedName("time_str") val timeStr: String = "",
    val message: String = ""
)

data class MsgStatusData(val topics: List<TopicItem>? = null)

data class TopicItem(
    val name: String = "",
    val topic: String = "",
    val type: String = "",
    val subscribed: Boolean = false,
    val responsive: Boolean = false,
    @SerializedName("last_rx") val lastRx: Double = 0.0,
    @SerializedName("rx_count") val rxCount: Int = 0,
    @SerializedName("tx_count") val txCount: Int = 0
)

/** 栅格地图源数据：GridMapData / MapStatusResponse / MapDetailResponse 共有的 7 个字段 */
interface GridSourceData {
    val available: Boolean
    val width: Int
    val height: Int
    val resolution: Double
    val originX: Double
    val originY: Double
    val data: String
}

data class GridMapData(
    override val available: Boolean = false,
    override val width: Int = 0,
    override val height: Int = 0,
    override val resolution: Double = 0.05,
    @SerializedName("origin_x") override val originX: Double = 0.0,
    @SerializedName("origin_y") override val originY: Double = 0.0,
    override val data: String = ""
) : GridSourceData

/** WebSocket 推送的地图增量更新（来自 map_diff 字段） */
data class MapDiffData(
    val w: Int = 0,
    val h: Int = 0,
    val res: Double = 0.05,
    val ox: Double = 0.0,
    val oy: Double = 0.0,
    val full: Boolean = false,
    /**
     * 后端帧序号：每推出一帧有变化的 diff 就 +1（robot-controller/sbRos/core/gridmap.py）。
     * 同一 seq = 同一批像素，前端可直接用它去重；0 表示旧后端未下发，需回退内容指纹。
     */
    val seq: Long = 0,
    val changed: List<List<Int>> = emptyList()
) {
    /**
     * 用 seq 取代逐元素哈希：`mergeWith` 会让上一包 diff 长期驻留，每条 WS 消息
     * 都会调用 `RealtimeData.hashCode()`；默认 data class 哈希会遍历 changed 的全部格子，
     * 大地图上单次可达数十万项。seq 由后端保证唯一，等值对象必然同 seq，哈希语义仍成立。
     */
    override fun hashCode(): Int {
        if (seq != 0L) return (seq xor (seq ushr 32)).toInt()
        return contentSignature().hashCode()
    }
}

data class MapStatusResponse(
    override val available: Boolean = false,
    override val width: Int = 0,
    override val height: Int = 0,
    override val resolution: Double = 0.05,
    @SerializedName("origin_x") override val originX: Double = 0.0,
    @SerializedName("origin_y") override val originY: Double = 0.0,
    override val data: String = "",
    val name: String = ""
) : GridSourceData

data class ApiResponse(
    val status: String = "",
    val message: String = "",
    val data: Any? = null
)

data class LidarScanData(
    val available: Boolean = false,
    val points: List<List<Double>> = emptyList()
)

data class LidarScanResponse(
    val status: String = "",
    val data: LidarScanData? = null
)

data class TfPoseResponse(
    val status: String = "",
    val data: MapData? = null
)

// ── 机器人信息 ──
/** GET /api/v1/robot/info 的结果 —— 机型为设备侧取值（单头 1h / 双头 2h / 三头 3h），可远程配置 */
data class RobotInfo(
    @SerializedName("robot_type") val robotType: String = "",
    @SerializedName("robot_model") val robotModel: String = ""
)

/** /api/v1/robot/info 完整响应包装（后端 ok_result 把结果包在 data 里） */
data class RobotInfoResponse(
    val status: String = "",
    val data: RobotInfo? = null
)

// ── 设备配置页（机器型号 / 雷达类型 / 雷达网口 / 底盘串口 / 波特率）──

/** GET /api/v1/robot/device-options 完整响应包装 */
data class DeviceOptionsResponse(
    val status: String = "",
    val data: DeviceOptionsData? = null
)

/** 设备配置页的现值与候选项（选项与参数页同源，见后端 grinder_params） */
data class DeviceOptionsData(
    val version: String = "",
    @SerializedName("robot_type") val robotType: String = "",
    @SerializedName("lidar_type") val lidarType: String = "",
    val models: List<ParamOption> = emptyList(),
    val lidars: List<ParamOption> = emptyList(),
    @SerializedName("lidar_net_iface") val lidarNetIface: String = "auto",
    @SerializedName("lidar_net_iface_options") val lidarNetIfaceOptions: List<ParamOption> = emptyList(),
    @SerializedName("chassis_serial_port") val chassisSerialPort: String = "",
    @SerializedName("chassis_serial_port_options") val chassisSerialPortOptions: List<ParamOption> = emptyList(),
    @SerializedName("chassis_serial_baud") val chassisSerialBaud: Int = 19200,
    @SerializedName("baud_options") val baudOptions: List<ParamOption> = emptyList()
)

/** PUT /api/v1/robot/type（机型）/ lidar-type（雷达类型）的结果 */
data class DeviceSwitchResponse(
    val status: String = "",
    val data: DeviceSwitchData? = null
)

data class DeviceSwitchData(
    @SerializedName("robot_type") val robotType: String = "",
    @SerializedName("lidar_type") val lidarType: String = "",
    val changed: Boolean = false,
    /** true = 需重启主控才端到端生效 */
    @SerializedName("restart_required") val restartRequired: Boolean = false
)

/** POST /api/v1/robot/restart 的结果 */
data class RestartResponse(
    val status: String = "",
    val data: RestartData? = null
)

data class RestartData(
    val scheduled: Boolean = false,
    val unit: String = ""
)

data class LogEntry(
    val time: String,
    val message: String,
    val type: String = "info"
)

// ── 系统版本与升级 ──
data class VersionInfo(
    val version: String = "unknown",
    @SerializedName("remote_version") val remoteVersion: String = "",
    @SerializedName("update_available") val updateAvailable: Boolean = false,
    @SerializedName("update_status") val updateStatus: String = "",
    @SerializedName("update_message") val updateMessage: String = "",
    @SerializedName("upgrade_api_url") val upgradeApiUrl: String = ""
)

/** /api/system/version 完整响应包装 */
data class VersionApiResponse(
    val status: String = "",
    val data: VersionInfo? = null
)

/** /api/v1/system/update/check 响应包装（后端 ok_result 统一把结果包在 data 里） */
data class UpdateCheckResponse(
    val status: String = "",
    val data: UpdateCheckData? = null,
    val message: String = ""
)

/** 「检查更新」结果：本机版本、可升到的最新版本、有无新版本 */
data class UpdateCheckData(
    @SerializedName("current_version") val currentVersion: String = "",
    @SerializedName("remote_version") val remoteVersion: String = "",
    @SerializedName("update_available") val updateAvailable: Boolean = false,
    val changelog: String = ""
)

data class UpdateApplyResponse(
    val status: String = "",
    val message: String = ""
)

data class UpdateStatusResponse(
    val status: String = "",
    val message: String = ""
)

// ── 环境自检（GET /api/v1/system/selfcheck）──
data class SelfCheckResponse(
    val status: String = "",
    val message: String = "",
    val data: SelfCheckData? = null
)

data class SelfCheckData(
    val timestamp: String = "",
    @SerializedName("elapsed_ms") val elapsedMs: Int = 0,
    val simulation: Boolean = false,
    @SerializedName("device_id") val deviceId: String = "",
    /** 设备编号（15 位硬件编号），后端早期版本可能没有该字段 */
    @SerializedName("device_no") val deviceNo: String = "",
    val summary: SelfCheckSummary = SelfCheckSummary(),
    val categories: List<SelfCheckCategory> = emptyList()
)

data class SelfCheckSummary(
    val total: Int = 0,
    val pass: Int = 0,
    val warn: Int = 0,
    val fail: Int = 0,
    val skip: Int = 0,
    /** 整体结论：pass / warn / fail */
    val level: String = "pass"
)

data class SelfCheckCategory(
    val key: String = "",
    val name: String = "",
    val pass: Int = 0,
    val warn: Int = 0,
    val fail: Int = 0,
    val skip: Int = 0,
    val items: List<SelfCheckItem> = emptyList()
)

data class SelfCheckItem(
    val key: String = "",
    val name: String = "",
    /** 单项状态：pass / warn / fail / skip */
    val status: String = "pass",
    val value: String = "",
    val detail: String = "",
    val hint: String = ""
)

// ── 环境自检一键修复（POST /api/v1/system/selfcheck/repair）──
data class SelfCheckRepairResponse(
    val status: String = "",
    val message: String = "",
    val data: SelfCheckRepairData? = null
)

data class SelfCheckRepairData(
    val timestamp: String = "",
    @SerializedName("elapsed_ms") val elapsedMs: Int = 0,
    /** 是否已安排重启主控：为 true 时 [selfcheck] 为空，App 需等重连后再自检 */
    @SerializedName("service_restart") val serviceRestart: Boolean = false,
    val actions: List<SelfCheckRepairAction> = emptyList(),
    val selfcheck: SelfCheckData? = null
)

data class SelfCheckRepairAction(
    val key: String = "",
    val name: String = "",
    /** 该项处理结果：done 已执行 / skip 无需处理 / fail 执行失败 */
    val status: String = "",
    val detail: String = ""
)

// ── 车机上行 WiFi 配置（/api/v1/system/wifi/*）──
// 车机无线是 AP + STA 并发：wlan0 跑设备热点（平板连的就是它），wlan1 连现场热点出网。
// 本组接口只操作 wlan1 一侧，改这里不会把操作端（平板）踢下线。

/** status / connect / disconnect 的返回体：data 均为最新状态 */
data class WifiStatusResponse(
    val status: String = "",
    val message: String = "",
    val data: WifiStatusData? = null
)

data class WifiStatusData(
    val ap: WifiApInfo = WifiApInfo(),
    val sta: WifiStaInfo = WifiStaInfo(),
    val uplink: WifiUplinkInfo = WifiUplinkInfo(),
    /** 手动出网策略：auto=按质量自动 / wifi=固定现场 WiFi / 4g=固定 4G */
    @SerializedName("uplink_pref") val uplinkPref: String = "auto",
    val saved: List<WifiSavedNetwork> = emptyList()
)

/** 车机自身热点（设备热点，只读展示） */
data class WifiApInfo(
    val iface: String = "",
    val active: Boolean = false,
    val ssid: String = "",
    val address: String = ""
)

/** 车机上行 WiFi（wlan1，连现场热点） */
data class WifiStaInfo(
    val iface: String = "",
    /** 网卡是否存在（缺失时可先执行一次连接让后端补建） */
    val exists: Boolean = false,
    val active: Boolean = false,
    /** 当前激活的连接名 */
    val connection: String = "",
    val ssid: String = "",
    val address: String = "",
    /** 信号强度 dBm（负数，越大越好；未连接为 0） */
    val signal: Int = 0,
    val rate: String = "",
    /** 该 SSID 是否已有保存的配置 */
    val saved: Boolean = false
)

/** 当前出网路径（热点客户端跟着它走） */
data class WifiUplinkInfo(
    val iface: String = "",
    val gateway: String = "",
    /** wifi / 4g / ethernet / none */
    val kind: String = "none",
    val label: String = ""
)

/** 已保存的现场 WiFi 连接（只含绑在 wlan1 上的） */
data class WifiSavedNetwork(
    val name: String = "",
    val ssid: String = "",
    val active: Boolean = false,
    val autoconnect: Boolean = false
)

// ── 现场 WiFi 扫描（GET /api/v1/system/wifi/scan）──
data class WifiScanResponse(
    val status: String = "",
    val message: String = "",
    val data: WifiScanData? = null
)

data class WifiScanData(
    val iface: String = "",
    val networks: List<WifiNetwork> = emptyList(),
    /** 非空表示扫描不可用的原因（如 wlan1 不存在） */
    val message: String = ""
)

data class WifiNetwork(
    val ssid: String = "",
    /** 信号强度 0~100（nmcli 百分比，越大越好） */
    val signal: Int = 0,
    val security: String = "",
    val secure: Boolean = false,
    /** 当前已连接的网络 */
    @SerializedName("in_use") val inUse: Boolean = false,
    /** 本机已保存过该网络 */
    val saved: Boolean = false
)

// ── 地图详情（用于 /api/slam/map/nav 返回值，外层 data 为对象） ──
data class MapNavApiResponse(
    val status: String = "",
    val data: MapStatusResponse? = null
)

data class MapDetailResponse(
    override val available: Boolean = false,
    override val width: Int = 0,
    override val height: Int = 0,
    override val resolution: Double = 0.05,
    @SerializedName("origin_x") override val originX: Double = 0.0,
    @SerializedName("origin_y") override val originY: Double = 0.0,
    override val data: String = "",
    val name: String = "",
    @SerializedName("modified_str") val modifiedStr: String = ""
) : GridSourceData

// ── 地图一次性详情（边界 + 标点 + 分区）──
data class MapDetailAllResponse(
    val status: String = "",
    val data: MapDetailAllData? = null
)

data class MapDetailAllData(
    @SerializedName("map_name") val mapName: String = "",
    val available: Boolean = false,
    val boundary: Map<String, Any>? = null,
    @SerializedName("loc_points") val locPoints: List<LocPointItem> = emptyList(),
    @SerializedName("map_info") val mapInfo: Map<String, Any>? = null,
    val areas: List<Map<String, Any>> = emptyList()
)

data class LocPointItem(
    val id: Long = 0,
    val name: String = "",
    val x: Double = 0.0,
    val y: Double = 0.0,
    val theta: Double = 0.0,
    @SerializedName("theta_deg") val thetaDeg: Double = 0.0,
    @SerializedName("landmark_type") val landmarkType: Int = 0,
    val speed: Int = 100,
    val priority: Int = 1,
    @SerializedName("is_enabled") val isEnabled: Boolean = true,
    val params: String = "",
    val description: String = "",
    val source: String = ""
)

// ── 地图列表 ──
data class MapListResponse(
    val status: String = "",
    val message: String = "",
    val data: MapListData? = null
)

data class MapListData(
    val maps: List<MapItem> = emptyList(),
    val count: Int = 0
)

data class MapItem(
    val name: String = "",
    @SerializedName("display_name") val displayName: String = "",
    val dir: String = "",
    val size: Long = 0,
    val modified: Double = 0.0,
    @SerializedName("modified_str") val modifiedStr: String = "",
    val width: Int = 0,
    val height: Int = 0,
    val resolution: Double = 0.0,
    @SerializedName("width_m") val widthM: Double = 0.0,
    @SerializedName("height_m") val heightM: Double = 0.0,
    @SerializedName("area_m2") val areaM2: Double = 0.0,
    @SerializedName("landmark_count") val landmarkCount: Int = 0,
    @SerializedName("area_count") val areaCount: Int = 0,
    @SerializedName("thumbnail_url") val thumbnailUrl: String = ""
)

// ── 地图标注（分页格式） ──
data class LandmarkListResponse(
    val status: String = "",
    val message: String = "",
    val data: LandmarkPageData? = null
)

data class LandmarkPageData(
    val items: List<LandmarkItem> = emptyList(),
    val total: Int = 0,
    val page: Int = 1,
    @SerializedName("page_size") val pageSize: Int = 20
)

data class LandmarkItem(
    val id: Long = 0,
    val name: String = "",
    val x: Double = 0.0,
    val y: Double = 0.0,
    val theta: Double = 0.0,
    @SerializedName("landmark_type") val landmarkType: Int = 0,
    val speed: Int = 100,
    val priority: Int = 1,
    @SerializedName("is_enabled") val isEnabled: Boolean = true,
    val params: String = ""
)

// ── 认证与用户 ──
data class LoginResponse(
    val status: String = "",
    val message: String = "",
    val data: LoginData? = null
)

data class LoginData(
    val token: String = "",
    val user: UserInfo? = null
)

data class UserInfo(
    val id: Long = 0,
    val username: String = "",
    val nickname: String = "",
    val role: Int = 2,
    val status: Int = 1,
    @SerializedName("created_at") val createdAt: String = ""
) : Serializable

data class UserListResponse(
    val status: String = "",
    val message: String = "",
    val data: UserListData? = null
)

data class UserListData(
    val users: List<UserInfo> = emptyList()
)

// ── 地图边界信息 ──
data class MapBoundaryResponse(
    val status: String = "",
    val message: String = "",
    val data: MapBoundaryData? = null
)

data class MapBoundaryData(
    @SerializedName("map_name") val mapName: String = "",
    @SerializedName("create_time") val createTime: String = "",
    val description: String = "",
    @SerializedName("map_info") val mapInfo: MapInfoData? = null,
    val dimensions: DimensionsData? = null,
    @SerializedName("boundary_corners") val boundaryCorners: List<CornerPoint> = emptyList(),
    @SerializedName("center_point") val centerPoint: CenterPoint? = null,
    @SerializedName("start_pose") val startPose: StartPoseData? = null,
    @SerializedName("point_cloud_files") val pointCloudFiles: List<PointCloudFile> = emptyList(),
    val summary: SummaryData? = null
)

data class MapInfoData(
    @SerializedName("image_width") val imageWidth: Int = 0,
    @SerializedName("image_height") val imageHeight: Int = 0,
    val resolution: Double = 0.1,
    @SerializedName("origin_x") val originX: Double = 0.0,
    @SerializedName("origin_y") val originY: Double = 0.0,
    val mode: String = "",
    val negate: Int = 0,
    @SerializedName("occupied_thresh") val occupiedThresh: Double = 0.65,
    @SerializedName("free_thresh") val freeThresh: Double = 0.25
)

data class DimensionsData(
    @SerializedName("width_m") val widthM: Double = 0.0,
    @SerializedName("height_m") val heightM: Double = 0.0,
    @SerializedName("area_m2") val areaM2: Double = 0.0
)

data class CornerPoint(
    val position: String = "",
    @SerializedName("position_cn") val positionCn: String = "",
    val x: Double = 0.0,
    val y: Double = 0.0
)

data class CenterPoint(
    val x: Double = 0.0,
    val y: Double = 0.0,
    val note: String = ""
)

data class StartPoseData(
    val note: String = "",
    val position: PositionData? = null,
    val orientation: OrientationData? = null
)

data class PositionData(
    val x: Double = 0.0,
    val y: Double = 0.0,
    val z: Double = 0.0,
    val note: String = ""
)

data class OrientationData(
    val qx: Double = 0.0,
    val qy: Double = 0.0,
    val qz: Double = 0.0,
    val qw: Double = 0.0,
    val note: String = ""
)

data class PointCloudFile(
    val name: String = "",
    val path: String = "",
    val type: String = "",
    val note: String = ""
)

data class SummaryData(
    @SerializedName("total_area") val totalArea: String = "",
    val coverage: String = "",
    @SerializedName("main_zones") val mainZones: String = ""
)

// ── 操作日志 ──
data class SysLogResponse(
    val status: String = "",
    val message: String = "",
    val data: SysLogData? = null
)

data class SysLogData(
    val total: Int = 0,
    val page: Int = 1,
    @SerializedName("page_size") val pageSize: Int = 20,
    val items: List<SysLogItem> = emptyList()
)

data class SysLogItem(
    val id: Long = 0L,
    @SerializedName("action_type") val actionType: String = "",
    val module: String = "",
    val description: String = "",
    val result: Int = 0,
    @SerializedName("created_at") val createdAt: String = ""
)

// ── 错误日志 ──
data class SysLogErrResponse(
    val status: String = "",
    val message: String = "",
    val data: SysLogErrData? = null
)

data class SysLogErrData(
    val total: Int = 0,
    val page: Int = 1,
    @SerializedName("page_size") val pageSize: Int = 20,
    val items: List<SysLogErrItem> = emptyList()
)

data class SysLogErrItem(
    val id: Long = 0L,
    val level: String = "",
    val module: String = "",
    @SerializedName("error_type") val errorType: String = "",
    @SerializedName("error_message") val errorMessage: String = "",
    @SerializedName("stack_trace") val stackTrace: String? = null,
    @SerializedName("created_at") val createdAt: String = ""
)

// ═══════════════════════════════════════════════════════════
//  研磨机专用数据模型
// ═══════════════════════════════════════════════════════════

// ── VFD 磨片电机状态 ──
data class VfdWsData(
    val cmd: String = "",          // "fwd" | "stop"
    val status: String = "",       // 运行状态描述
    @SerializedName("target_speed_rpm") val targetSpeedRpm: Float = 0f,
    @SerializedName("target_freq_hz") val targetFreqHz: Float = 0f,
    @SerializedName("bus_voltage_v") val busVoltageV: Float = 0f,
    @SerializedName("current_a") val currentA: Float = 0f,
    @SerializedName("run_speed_rpm") val runSpeedRpm: Float = 0f,
    @SerializedName("fault_code") val faultCode: String = "",
    @SerializedName("temp_c") val tempC: Float = 0f,
    // ── 研磨电机电气反馈（/grinder/* 新接口 Int16，Modbus 0x401D~0x4023）──
    @SerializedName("left_voltage_v") val leftVoltageV: Float = 0f,   // 左电机电压 V
    @SerializedName("right_voltage_v") val rightVoltageV: Float = 0f, // 右电机电压 V
    @SerializedName("left_current_a") val leftCurrentA: Float = 0f,   // 左电机输出电流 A
    @SerializedName("right_current_a") val rightCurrentA: Float = 0f, // 右电机输出电流 A
    @SerializedName("disc_rpm") val discRpm: Float = 0f,              // 研磨电机转速 RPM
    // ── 转速量程（车机下发，唯一来源 sbRos/utils/grinder_hw.py；缺省时用 Config.Grinder 兜底）──
    @SerializedName("vfd_speed_min") val vfdSpeedMin: Float? = null,
    @SerializedName("vfd_speed_max") val vfdSpeedMax: Float? = null,
    @SerializedName("vfd_speed_default") val vfdSpeedDefault: Float? = null
)

/** GET /api/v1/vfd/status 响应 */
data class VfdStatusResponse(
    val status: String = "",
    val message: String = "",
    val data: VfdWsData? = null
)

// ── NDT Lightning 置信度（随 WS 状态包推送，无 REST 接口）──
data class NdtConfidenceData(
    @SerializedName("raw_score") val rawScore: Float = 0f,
    @SerializedName("confidence_percent") val confidencePercent: Int = 0,
    @SerializedName("start_navigation_allowed") val startNavigationAllowed: Boolean = false
)

/**
 * 车机自动暂停原因详情（/job_pause_reason JSON 的触发快照，仅 paused 期间有效）。
 * - loc_conf_low: percent=触发时 EMA 置信度, threshold=车机门槛, windowS=判定窗口
 * - loc_status_low: status=定位状态位（FOLLOWING_DR/FAIL 等）
 */
data class PauseReasonDetailData(
    @SerializedName("code") val code: String? = null,
    @SerializedName("percent") val percent: Int? = null,
    @SerializedName("threshold") val threshold: Int? = null,
    @SerializedName("window_s") val windowS: Int? = null,
    @SerializedName("status") val status: String? = null
)

/** 建图进度（后端 ws_broadcast 建图中附带，gridmap.get_map_stats 派生） */
data class MappingProgressData(
    @SerializedName("area_m2") val areaM2: Double = 0.0,
    @SerializedName("known_cells") val knownCells: Int = 0,
    @SerializedName("occ_cells") val occCells: Int = 0,
    @SerializedName("resolution") val resolution: Double = 0.0
)

// ── 路径方案 ──
/** GET /api/v1/path/variants 响应 */
data class PathVariantsResponse(
    val status: String = "",
    val message: String = "",
    val data: PathVariantsData? = null
)

data class PathVariantsData(
    val variants: List<PathVariantItem> = emptyList(),
    val simulation: Boolean = false
)

data class PathVariantItem(
    val id: Int = 0,
    val name: String = "",
    val recommended: Boolean = false
)

/** GET /api/v1/path/variant-info 响应 */
data class PathVariantInfoResponse(
    val status: String = "",
    val message: String = "",
    val data: PathVariantInfo? = null
)

data class PathVariantInfo(
    val variant: Int = 0,
    val corner: Int = 0,
    @SerializedName("corner_name") val cornerName: String = "",
    @SerializedName("scan_dir") val scanDir: Int = 0,
    @SerializedName("scan_dir_name") val scanDirName: String = "",
    val horizontal: Boolean = false,
    val description: String = ""
)

// ── 区域统计 & 当前区域快照 ──
/** POST /api/v1/region/stats 响应 */
data class RegionStatsResponse(
    val status: String = "",
    val message: String = "",
    val data: RegionStatsData? = null
)

data class RegionStatsData(
    val variant: Int = 0,
    @SerializedName("variant_description") val variantDescription: String = "",
    @SerializedName("working_width") val workingWidth: Float = 0f,
    @SerializedName("robot_width") val robotWidth: Float = 0f,
    @SerializedName("segment_count") val segmentCount: Int = 0,
    @SerializedName("total_segments") val totalSegments: Int = 0,
    @SerializedName("total_area_m2") val totalAreaM2: Double = 0.0,
    @SerializedName("estimated_duration_min") val estimatedDurationMin: Double = 0.0,
    @SerializedName("overlap_ratio") val overlapRatio: Double = 0.0,
    @SerializedName("effective_width_m") val effectiveWidthM: Double = 0.0,
    val simulation: Boolean = false
)

/** GET /api/v1/region/current 响应 */
data class CurrentRegionResponse(
    val status: String = "",
    val message: String = "",
    val data: CurrentRegionData? = null
)

data class CurrentRegionData(
    @SerializedName("path_variant") val pathVariant: Int = 0,
    @SerializedName("variant_description") val variantDescription: String = "",
    @SerializedName("working_width") val workingWidth: Float = 0f,
    @SerializedName("robot_width") val robotWidth: Float = 0f,
    @SerializedName("obstacle_mode") val obstacleMode: String = "",
    @SerializedName("servo_mode") val servoMode: String = "",
    @SerializedName("segment_progress") val segmentProgress: String = "",
    @SerializedName("job_state") val jobState: String = "",
    @SerializedName("selected_points_count") val selectedPointsCount: Int = 0,
    @SerializedName("region_stats") val regionStats: RegionStatsData? = null,
    @SerializedName("full_path_pts") val fullPathPts: List<List<Double>>? = null,
    @SerializedName("segment_labels") val segmentLabels: List<List<Double>>? = null,
    @SerializedName("region_polygon") val regionPolygon: List<List<Double>>? = null,
    val simulation: Boolean = false
)

// ── 续打 / 断点续扫 ──
/** GET /api/v1/resume/status 响应 */
data class ResumeStatusResponse(
    val status: String = "",
    val message: String = "",
    val data: ResumeStatusData? = null
)

data class ResumeStatusData(
    @SerializedName("remaining_points") val remainingPoints: Int = 0,
    val simulation: Boolean = false,
    @SerializedName("segment_progress") val segmentProgress: String = ""
)

// ── 看板统计 ──
/** GET /api/v1/statistics/dashboard 响应 */
data class DashboardStatsResponse(
    val status: String = "",
    val message: String = "",
    val data: DashboardStatsData? = null
)

/**
 * 看板统计（后端结构化返回，与 /api/v1/statistics/dashboard 对应）
 * - device    设备信息
 * - summary   4 大统计卡（含昨日明细）
 * - today     今日统计（时长 h / 面积 / 占比）
 * - trends    趋势图（近 7 天：开机时长折线 / 作业面积柱状）
 * - realtime  实时指标（VFD）
 */
data class DashboardStatsData(
    @SerializedName("device") val device: DashboardDevice = DashboardDevice(),
    @SerializedName("summary") val summary: DashboardSummary = DashboardSummary(),
    @SerializedName("today") val today: DashboardToday = DashboardToday(),
    @SerializedName("trends") val trends: DashboardTrends = DashboardTrends(),
    @SerializedName("realtime") val realtime: DashboardRealtime = DashboardRealtime()
)

/** 设备信息 */
data class DashboardDevice(
    @SerializedName("no") val no: String = "",
    val simulation: Boolean = false
)

/** 4 大统计卡（含昨日汇总） */
data class DashboardSummary(
    @SerializedName("boot_time") val bootTime: String = "",                    // 开机时间（最近一次开机时刻）
    @SerializedName("net_efficiency_m2ph") val netEfficiencyM2Ph: Double = 0.0, // 净工效 ㎡/h
    @SerializedName("yesterday") val yesterday: DashboardYesterday = DashboardYesterday()
)

/** 昨日汇总（时长单位小时，文本由前端格式化） */
data class DashboardYesterday(
    @SerializedName("work_duration_h") val workDurationH: Double = 0.0,  // 昨日作业时长 h
    @SerializedName("work_ratio") val workRatio: Int = 0,                // 作业/开机 占比 %
    @SerializedName("boot_duration_h") val bootDurationH: Double = 0.0,  // 昨日开机时长 h
    @SerializedName("boot_ratio") val bootRatio: Int = 0,                // 开机/全天 占比 %
    @SerializedName("area_m2") val areaM2: Double = 0.0                  // 昨日作业面积 ㎡
)

/** 今日统计 */
data class DashboardToday(
    @SerializedName("first_boot_time") val firstBootTime: String = "",  // 今日首次开机时刻
    @SerializedName("last_boot_time") val lastBootTime: String = "",    // 今日最近开机时刻
    @SerializedName("work_duration_h") val workDurationH: Double = 0.0, // 今日作业时长 h
    @SerializedName("boot_duration_h") val bootDurationH: Double = 0.0, // 今日开机时长 h
    @SerializedName("area_m2") val areaM2: Double = 0.0,                // 今日作业面积 ㎡
    @SerializedName("work_ratio") val workRatio: Int = 0,               // 作业/开机 占比 %
    @SerializedName("boot_ratio") val bootRatio: Int = 0,               // 开机/全天 占比 %
    @SerializedName("all_ratio") val allRatio: Int = 0                  // 作业/全天 占比 %
)

/** 趋势图数据（近 7 天） */
data class DashboardTrends(
    val days: Int = 0,
    @SerializedName("dates") val dates: List<String> = emptyList(),   // 日期标签 MM-dd
    @SerializedName("boot_hours") val bootHours: List<Double> = emptyList(), // 开机时长 h（折线图）
    @SerializedName("area_m2") val areaM2: List<Double> = emptyList() // 作业面积 ㎡（柱状图）
)

/** 实时指标 */
data class DashboardRealtime(
    @SerializedName("vfd_run_speed_rpm") val vfdRunSpeedRpm: Double = 0.0, // 磨盘转速 rpm
    @SerializedName("vfd_power_w") val vfdPowerW: Double = 0.0             // 功率 W
)

// ── 清扫作业记录（每次清扫一条：开始/结束时间、时长、面积）──
/** GET /api/v1/sweep/records 响应 */
data class SweepRecordsResponse(
    val status: String = "",
    val message: String = "",
    val data: SweepRecordsData? = null
)

/** 清扫记录列表（按开始时间倒序，首条可能为进行中） */
data class SweepRecordsData(
    val total: Int = 0,
    @SerializedName("records") val records: List<SweepRecordItem> = emptyList()
)

/** 单次清扫记录 */
data class SweepRecordItem(
    val id: Long = 0,
    @SerializedName("stat_date") val statDate: String = "",   // 清扫日期 YYYY-MM-DD
    @SerializedName("start_time") val startTime: String = "", // 开始时刻 HH:mm:ss
    @SerializedName("end_time") val endTime: String = "",     // 结束时刻 HH:mm:ss
    @SerializedName("duration_sec") val durationSec: Double = 0.0, // 时长（秒）
    @SerializedName("area_m2") val areaM2: Double = 0.0,      // 面积 ㎡
    @SerializedName("path_variant") val pathVariant: Int = 0, // 路径方案
    @SerializedName("segment_total") val segmentTotal: Int = 0,   // 总段数
    val status: String = "completed"                          // running/completed
)

// ── 磨盘上装机构整体状态 ──
data class GrinderStateData(
    @SerializedName("head_lift_state") val headLiftState: Int = 0,    // 0=停止,1=升,2=降
    @SerializedName("grinder_runtime_min") val grinderRuntimeMin: Float = 0f, // 累计工作时长(分)
    @SerializedName("grinder_wear_pct") val grinderWearPct: Float = 0f,       // 磨损百分比 0~100
    @SerializedName("pressure_level") val pressureLevel: Int = 0,    // 压力档位
    @SerializedName("current_pressure") val currentPressure: Float = 0f,       // 当前压力
    // ── 作业参数（后端 grinder 子对象同推，AutoFragment 回填用）──
    @SerializedName("edge_sweep") val edgeSweep: Boolean? = null,    // 贴边补扫
    @SerializedName("working_width") val workingWidth: Float? = null, // 作业宽度 m
    @SerializedName("robot_width") val robotWidth: Float? = null,     // 机器人宽度 m
    @SerializedName("work_speed") val workSpeed: Float? = null,       // 作业直行速度 m/s（多平板同步）
    @SerializedName("turn_speed") val turnSpeed: Float? = null,       // 作业转向角速度 rad/s（多平板同步）
    @SerializedName("obstacle_mode") val obstacleMode: String? = null, // detour/stop
    @SerializedName("servo_mode") val servoMode: String? = null,       // manual/auto
    // 作业状态（车机 /job_state）: idle/ready/running/paused
    @SerializedName("job_state") val jobState: String? = null,
    // ── 作业规划路径（来自 ROS /full_path Marker，后端随 grinder 子对象推送）──
    @SerializedName("full_path_pts") val fullPathPts: List<List<Double>>? = null, // 路径点 [[x,y],...]，地图世界坐标
    // ── 当前作业区域多边形（后端 robot_state.region_polygon，来自框选下发）──
    // 原先缺这个字段，Gson 反序列化时把后端推来的区域直接丢弃，导致换一台手机 /
    // 重进页面后画不出车机当前的作业区域。补上后由 AutoFragment 叠加到地图上。
    @SerializedName("region_polygon") val regionPolygon: List<List<Double>>? = null, // 顶点 [[x,y],...]，地图世界坐标
    // ── 段号标签（后端 robot_state.segment_labels，来自 ROS /segment_labels MarkerArray）──
    // 每段一条 [段号(0-based), 段中点x, 段中点y]，地图世界坐标；用于在地图上显示段序号
    @SerializedName("segment_labels") val segmentLabels: List<List<Double>>? = null
)

// ── Aux 辅助开关 & IO 状态 ──

/** Aux 辅助开关状态（WS 推送 & POST /api/v1/aux/control 响应） */
data class AuxState(
    @SerializedName("grind_lift") val grindLift: Boolean? = null,   // 磨盘升降
    val water: Boolean? = null,                                     // 洒水
    val fan: Boolean? = null,                                       // 风机/吸尘
    val light: Boolean? = null                                      // 灯光
)

/** IO 状态（WS 推送 & GET /api/v1/io/status 响应） */
data class IoState(
    @SerializedName("do") val doItems: List<IoItem>? = null,   // DO 输出
    @SerializedName("di") val diItems: List<IoItem>? = null    // DI 输入
)

/** IO 通道项：name 如 "DO01"，label 中文如 "步骤使能"，value 布尔 */
data class IoItem(
    val name: String? = null,
    val label: String? = null,
    val value: Boolean? = null
)

/** POST /api/v1/aux/control 请求体 */
data class AuxControlRequest(
    val device: String,   // "grind_lift" | "water" | "fan" | "light"
    val on: Boolean
)

/** POST /api/v1/aux/control 响应 */
data class AuxControlResponse(
    val code: String = "",
    val message: String = "",
    val data: AuxControlData? = null
)

data class AuxControlData(
    val aux: AuxState? = null
)

/** GET /api/v1/io/status 响应 */
data class IoStatusResponse(
    val code: String = "",
    val message: String = "",
    val data: IoState? = null
)

// ── 雷达纠偏自动标定（/api/v1/robot/lidar-offset-calib/*）──
/** start / status / abort 三个接口统一返回该包装（data 即后端 lidar_offset_calib.status() 快照） */
data class LidarCalibStatusResponse(
    val status: String = "",
    val message: String = "",
    val data: LidarCalibStatusData? = null
)

data class LidarCalibStatusData(
    /** 是否有标定在进行中 */
    val running: Boolean = false,
    /** 当前/最近一次的步骤：spin（原地自转标雷达偏移）/ straight（开环直行标斜走角与漂移） */
    val step: String = "",
    /** idle / precheck / spinning / straight / solving / applying / done / failed */
    val phase: String = "idle",
    /** 当前阶段的中文说明 */
    val message: String = "",
    /** 失败原因（phase=failed 时有效） */
    val error: String = "",
    val progress: LidarCalibProgress = LidarCalibProgress(),
    /** 成功时的标定结果，未结束或失败时为 null */
    val result: LidarCalibResult? = null
)

data class LidarCalibProgress(
    /** 已累计净转角（度） */
    @SerializedName("turn_deg") val turnDeg: Double = 0.0,
    /** 目标转角（度），转满即自动停 */
    @SerializedName("target_deg") val targetDeg: Double = 0.0,
    /** 已采集的有效点数 */
    val samples: Int = 0,
    /** 已用时（秒） */
    val elapsed: Double = 0.0,
    /** 车体当前朝向（map 系 yaw，0~360°），用于画朝向指针 */
    @SerializedName("yaw_deg") val yawDeg: Double = 0.0,
    /** 8 个 45° 扇区各自的采样点数（下标 i 对应 [45i, 45i+45)） */
    val buckets: List<Int> = emptyList(),
    /** 单个扇区算「采够」所需点数（后端判据，App 只用于显示） */
    @SerializedName("sector_min") val sectorMin: Int = 0,
    /** 第二步（直行）已行进距离（米），第一步恒为 0 */
    @SerializedName("dist_m") val distM: Double = 0.0,
    /** 第二步的目标行进距离（米），第一步恒为 0 */
    @SerializedName("target_m") val targetM: Double = 0.0
)

data class LidarCalibResult(
    /** 本次结果出自哪一步：spin（自转标雷达偏移）/ straight（直行标斜走角与漂移） */
    val step: String = "spin",
    @SerializedName("lidar_x") val lidarX: Double = 0.0,
    @SerializedName("lidar_y") val lidarY: Double = 0.0,
    /** 标定前车机 yaml 里的旧值（读不到时为 null） */
    @SerializedName("old_lidar_x") val oldLidarX: Double? = null,
    @SerializedName("old_lidar_y") val oldLidarY: Double? = null,
    /** 全量拟合残差 RMS（毫米） */
    @SerializedName("rms_mm") val rmsMm: Double = 0.0,
    /** 剔离群后的残差 RMS（毫米） */
    @SerializedName("robust_rms_mm") val robustRmsMm: Double = 0.0,
    /** 内点占比（%） */
    @SerializedName("robust_inlier_pct") val robustInlierPct: Double = 0.0,
    /** 参与拟合的点数（去重后） */
    val samples: Int = 0,
    /** 覆盖的 45° 扇区数（满 8） */
    val sectors: Int = 0,
    @SerializedName("turn_deg") val turnDeg: Double = 0.0,
    /** 旋转中心 (Cx, Cy) */
    val center: List<Double> = emptyList(),
    /** 是否已写入车机并重启 odom_offset 生效 */
    val applied: Boolean = false,
    /** 写盘/重启的明细（apply_detail） */
    @SerializedName("apply_detail") val applyDetail: String = "",

    // ── 以下仅第二步（step=straight）有值 ──
    /** 解出的斜走角（°），写入 grinder_1_6_1.crab_deg */
    @SerializedName("crab_deg") val crabDeg: Double = 0.0,
    /** 写入前的斜走角（°） */
    @SerializedName("old_crab_deg") val oldCrabDeg: Double? = null,
    /** 斜走角在各滑窗上的散布（±1σ，°），越小越可信 */
    @SerializedName("crab_spread_deg") val crabSpreadDeg: Double = 0.0,
    /** 开环直行的偏航漂移率（°/m），写入 grinder_1_6_1.curv_deg_per_m */
    @SerializedName("curv_deg_per_m") val curvDegPerM: Double = 0.0,
    /** 写入前的偏航漂移率（°/m） */
    @SerializedName("old_curv_deg_per_m") val oldCurvDegPerM: Double? = null,
    /** 漂移率折算到直行速度下的角速度（rad/s） */
    @SerializedName("curv_omega_at_vx") val curvOmegaAtVx: Double = 0.0,
    /** 直行途中相对起始弦线的最大横向偏离（米） */
    @SerializedName("dev_max_m") val devMaxM: Double = 0.0,
    /** 横向偏离中位数（米） */
    @SerializedName("dev_median_m") val devMedianM: Double = 0.0,
    /** 去掉线性漂移后的偏航峰峰值（°），反映车身/定位抖动 */
    @SerializedName("yaw_pp_deg") val yawPpDeg: Double = 0.0,
    /** 本次有效行进距离（米） */
    @SerializedName("dist_m") val distM: Double = 0.0,
    /** 质量告警（可为空） */
    val warnings: List<String> = emptyList()
)

/** 全量地图差分 → 完整字节数组（未写入格子为 -1=未知）；尺寸非法时返回 null */
fun MapDiffData.toFullByteArray(): ByteArray? {
    val size = w * h
    if (size <= 0) return null
    val bytes = ByteArray(size) { -1 }
    for ((idx, value) in changed) {
        if (idx in bytes.indices) bytes[idx] = value.toByte()
    }
    return bytes
}

/**
 * diff 的内容指纹（尺寸/原点/分辨率 + changed 每一项的全部元素）。
 *
 * **不能只用 `changed.size` 当指纹**：建图时擦掉一格又新增一格，条数不变而内容已变，
 * 那样会漏掉这一帧全量更新（要等下一次内容再变才自愈，中间一直显示旧图）。
 * 尺寸/原点/分辨率也要进指纹 —— 它们同样决定 toFullByteArray 与 applyFullDiff 的结果。
 *
 * 逐元素混合而**不是**按 `(idx, value)` 解构前两个：changed 的内部布局随消息类型而异 ——
 * 全量包是 `[idx, value]`（见 [toFullByteArray]），后端增量包同样是 `[idx, value]`
 * （robot-controller/sbRos/core/gridmap.py `_diff_data`），但 GL 侧增量路径
 * （SbMapRenderer.applyIncrementalDiff）按 `[col, row, value]` 三元素读取。
 * 只取前两个会把第三种布局的 `value` 漏掉 ⟹ "同一批格子、值变了"被判为同一包而漏帧。
 *
 * 开销：一趟无分配的遍历（`List<List<Int>>` 的元素是已存在的装箱对象，本函数不新建对象），
 * 远低于 toFullByteArray 分配 w*h 字节数组 + 整图重建 + 纹理重传。
 */
fun MapDiffData.contentSignature(): Long {
    var hash = 0L
    hash = hash * 31 + w
    hash = hash * 31 + h
    hash = hash * 31 + res.toRawBits()
    hash = hash * 31 + ox.toRawBits()
    hash = hash * 31 + oy.toRawBits()
    for (cell in changed) {
        // 长度也混入：区分 [1, 2] 与 [1, 2, 0] 两种布局
        hash = hash * 31 + cell.size
        for (v in cell) {
            hash = hash * 31 + v
        }
    }
    return hash
}

/**
 * 去重指纹：优先用后端 [MapDiffData.seq]（O(1)），旧后端未下发 seq 时回退内容哈希。
 *
 * 调用方都在每条 WS 消息上（mapDiff 被 mergeWith 保留），用 seq 可省掉整趟 changed 遍历。
 */
fun MapDiffData.dedupKey(): Long = if (seq != 0L) seq else contentSignature()

/** 栅格源数据 → SbGridMapData（统一 7 字段映射，替代各页面手写构造） */
fun GridSourceData.toSbGridMapData(): SbGridMapData = SbGridMapData(
    available = available,
    width = width,
    height = height,
    resolution = resolution,
    originX = originX,
    originY = originY,
    data = data
)
