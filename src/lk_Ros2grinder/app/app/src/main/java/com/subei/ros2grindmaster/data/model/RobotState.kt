package com.subei.ros2grindmaster.data.model

import com.subei.ros2grindmaster.config.Config
import com.subei.ros2grindmaster.utils.Fmt
import com.subei.ros2grindmaster.utils.StateText
import com.subei.ros2grindmaster.widget.manager.ControlSpeedStore
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow

/**
 * 机器人状态快照 — 用于 StateFlow 响应式订阅。
 * RobotState 的所有公开字段在此聚合，UI 层可一次性收集完整状态。
 */
data class RobotStateSnapshot(
    val connected: Boolean = false,
    val robotMode: String = Config.RobotMode.MANUAL,
    val robotStatus: String = Config.RobotStatus.OFFLINE,
    val robotDirection: String = "--",
    val batterySoc: Int? = null,
    val chassisSoc: String = "--",
    val chassisVoltage: String = "--",
    val chassisCurrent: String = "--",
    val liftState: String = "停止",
    val isCharging: Boolean = false,
    val odomX: String = "--",
    val odomY: String = "--",
    val odomYaw: String = "--",
    val mapPoseX: String = "--",
    val mapPoseY: String = "--",
    val clientCount: Int = 0,
    val uptimeText: String = "⏱ 00:00:00",
    /**
     * 内容修订号：**只在状态内容真正变化时**递增。
     *
     * UI 每次发射都会重读 latestData（含 ndtConfidence/grinder/vfd 等未进快照的字段），
     * 所以需要一个「有没有新内容」的信号；但不能像原先那样每次更新都无条件 +1 ——
     * 那会让 StateFlow 的 equals 去重彻底失效，每条推送（约 20Hz）都唤醒全部订阅者整页重渲染。
     */
    val revision: Long = 0
)

/**
 * 全局机器人状态 — 单例，所有页面从此读取实时数据。
 * WebSocket / HTTP 轮询收到数据后先更新此处，再通知各页面。
 */
object RobotState {

    /** 原始最新数据包 */
    var latestData: RealtimeData? = null
        private set

    /** 缓存字段（防止数据间隙导致 UI 闪烁） */
    var batterySoc: Int? = null
        private set
    var connected: Boolean = false
        private set
    var host: String = ""
        private set
    var port: Int = 8000
        private set

    // ── 底盘状态缓存 ──
    var chassisSoc: String = "--"
        private set
    var chassisVoltage: String = "--"
        private set
    var chassisCurrent: String = "--"
        private set
    var chassisCapacity: String = "--"
        private set
    var chassisTemp: String = "--"
        private set
    var chassisGear: String = "--"
        private set
    var chassisSteering: String = "--"
        private set
    var chassisBrake: String = "--"
        private set
    var chassisVelocity: String = "--"
        private set
    var isCharging: Boolean = false
        private set

    // ── 顶部状态栏字段 ──
    var robotMode: String = Config.RobotMode.MANUAL
        private set
    var robotStatus: String = Config.RobotStatus.OFFLINE
        private set
    var robotDirection: String = "--"
        private set
    var clientCount: Int = 0
        private set
    var uptimeText: String = "⏱ 00:00:00"
        private set

    // ── 设备编号（机器人编号）──
    // 来自看板统计接口，全局缓存供顶栏等界面显示
    var deviceNo: String = ""
        private set

    // ── 位置/姿态缓存 ──
    var odomX: String = "--"
        private set
    var odomY: String = "--"
        private set
    var odomYaw: String = "--"
        private set
    var odomDistance: String = "--"
        private set
    var odomLinearActual: String = "--"
        private set
    var odomAngularActual: String = "--"
        private set

    // ── 地图定位缓存 ──
    var mapPoseX: String = "--"
        private set
    var mapPoseY: String = "--"
        private set
    var mapPoseYaw: String = "--"
        private set

    // ── 升降平台状态 ──
    var liftState: String = "停止"
        private set
    var liftStateClass: String = "stopped"
        private set

    // ── Aux 辅助开关 & IO 状态 ──
    var auxGrindLift: Boolean = false
        private set
    var auxWater: Boolean = false
        private set
    var auxFan: Boolean = false
        private set
    var auxLight: Boolean = false
        private set
    var ioDoItems: List<IoItem> = emptyList()
        private set
    var ioDiItems: List<IoItem> = emptyList()
        private set

    /** 3D 地图相机偏航角（弧度），由 SbMapCanvas3dView 更新 */
    var cameraViewYawRad: Float = 0f

    /** 机器人当前航向角（度），来自里程计原始数据 */
    var robotYawDeg: Double = 0.0

    // ── StateFlow 响应式状态流 ──
    private val _stateFlow = MutableStateFlow(RobotStateSnapshot())
    val stateFlow: StateFlow<RobotStateSnapshot> = _stateFlow.asStateFlow()

    private var _revision: Long = 0

    /** 上一次发射时的内容指纹；null 表示尚未发射过 */
    private var _lastEmitKey: Long? = null

    /**
     * 内容指纹 = latestData 的结构哈希（覆盖全部实时字段，含未进快照的 ndtConfidence/grinder/
     * vfd/jobState 等）再混入三个不来自实时数据的元字段。
     *
     * host/port/deviceNo 必须一起参与：它们不在 latestData 里，只算数据哈希会漏掉
     * setHostInfo / setDeviceNo 引起的通知。
     */
    private fun contentKey(): Long {
        var h = (latestData?.hashCode() ?: 0).toLong()
        h = h * 31 + host.hashCode()
        h = h * 31 + port
        h = h * 31 + deviceNo.hashCode()
        return h
    }

    private fun emitSnapshot() {
        val key = contentKey()
        if (key != _lastEmitKey) {
            _lastEmitKey = key
            _revision += 1
        }
        _stateFlow.value = RobotStateSnapshot(
            connected = connected,
            robotMode = robotMode,
            robotStatus = robotStatus,
            robotDirection = robotDirection,
            batterySoc = batterySoc,
            chassisSoc = chassisSoc,
            chassisVoltage = chassisVoltage,
            chassisCurrent = chassisCurrent,
            liftState = liftState,
            isCharging = isCharging,
            odomX = odomX,
            odomY = odomY,
            odomYaw = odomYaw,
            mapPoseX = mapPoseX,
            mapPoseY = mapPoseY,
            clientCount = clientCount,
            uptimeText = uptimeText,
            revision = _revision
        )
    }

    /** 由数据源（WebSocket / HTTP 轮询）调用 */
    fun update(data: RealtimeData) {
        // 调用方（RobotManager.handleRealtimeMessage）传入的已是「与上一帧合并后的全量结果」
        // （即 data.mergeWith(上一帧)）：增量包中未出现的字段已在那一步回落到上一帧，
        // 这里若再写一次 `existing.copy(... ?: existing.X)` 就是同一条推送上的第二次全量复制
        // （40+ 字段，摇杆路径约 20Hz）。除「全量包（isfull）」外，两次合并结果完全一致，
        // 直接采用即可省下这次分配。nav 也以合并结果为准（mergeWith 已按 delta 语义处理）。
        latestData = data

        // VFD 转速量程：以车机下发的为准（唯一来源 = 车机 sbRos/utils/grinder_hw.py），
        // 校准两处滑条的上限；车机未连上时 store 内保留 Config 兜底值
        data.vfd?.let { v ->
            val min = v.vfdSpeedMin
            val max = v.vfdSpeedMax
            if (min != null && max != null) {
                ControlSpeedStore.applyVfdLimits(min, max, v.vfdSpeedDefault)
            }
        }

        // 电量（只更新非 null 值）
        data.chassisFb?.bmsFb?.soc?.let { batterySoc = it }

        // 连接状态 — 首次收到完整数据时设置为已连接
        // 首次数据（latestData 为 null）：包含 status/robotMode/chassisFb/odom/system 等字段即为有效连接
        // 增量数据：不会覆盖已有的连接状态，只有断开时才会设置为 false
        if (!connected) {
            connected = data.status != null || data.robotMode != null ||
                data.chassisFb != null || data.odom != null || data.system != null ||
                data.clientCount != null || data.uptime != null || data.selectedMap != null
        }

        // 底盘状态
        val chassis = data.chassisFb
        if (chassis != null) {
            val bms = chassis.bmsFb
            // 无电池数据（本机不带 BMS 时后端上报 soc=0）→ 整组保持 "--"，不显示 0% / 0.0V 这类假读数
            if (bms != null && (bms.soc ?: 0) > 0) {
                bms.soc?.let { chassisSoc = "$it%" }
                bms.voltage?.let { chassisVoltage = Fmt.volt(it) }
                bms.current?.let { chassisCurrent = Fmt.amp(it) }
                bms.capacity?.let { chassisCapacity = Fmt.ah(it) }
                bms.tempHigh?.let { tH ->
                    bms.tempLow?.let { tL ->
                        chassisTemp = Fmt.tempPair(tL, tH)
                    } ?: run { chassisTemp = Fmt.temp(tH) }
                }
                bms.charging?.let { isCharging = it }
            }
            val ctrl = chassis.ctrlFb
            if (ctrl != null) {
                ctrl.gear?.let { chassisGear = StateText.gear(it) }
                ctrl.steering?.let { chassisSteering = Fmt.degree(it) }
                ctrl.brake?.let { chassisBrake = StateText.brake(it) }
                ctrl.velocity?.let { chassisVelocity = Fmt.vel(it) }
            }
        }

        // 顶部状态栏
        robotMode = data.robotMode?.let { Config.RobotMode.fromRaw(it) } ?: robotMode
        robotStatus = data.robotStatus?.let { Config.RobotStatus.fromRaw(it) } ?: robotStatus
        robotDirection = data.robotDirection ?: robotDirection
        clientCount = data.clientCount ?: clientCount
        val upt = data.uptime
        if (upt != null) {
            uptimeText = "⏱ ${Fmt.hms(upt.hours, upt.minutes, upt.seconds)}"
        }

        // 位置/姿态（只更新非 null）
        val odom = data.odom
        if (odom != null) {
            odomX = Fmt.n2(odom.x)
            odomY = Fmt.n2(odom.y)
            odomYaw = Fmt.degree(odom.yawDeg)
            odomDistance = Fmt.dist(odom.totalDistance)
            odomLinearActual = Fmt.n3(odom.linearActual)
            odomAngularActual = Fmt.n3(odom.angularActual)
            robotYawDeg = odom.yawDeg
        }
        // 地图定位（只更新非 null）
        val map = data.mapPose
        if (map != null) {
            mapPoseX = Fmt.n2(map.x)
            mapPoseY = Fmt.n2(map.y)
            mapPoseYaw = Fmt.degree(map.yawDeg)
        }

        // 升降平台状态
        val lift = data.lift
        if (lift != null) {
            liftState = when (lift.state) { 1 -> Config.LiftState.RISING; 2 -> Config.LiftState.LOWERING; else -> Config.LiftState.STOPPED }
        }

        // Aux 辅助开关状态（增量合并：仅覆盖非 null 字段）
        data.aux?.let { aux ->
            aux.grindLift?.let { auxGrindLift = it }
            aux.water?.let { auxWater = it }
            aux.fan?.let { auxFan = it }
            aux.light?.let { auxLight = it }
        }

        // IO 状态（增量合并：仅覆盖非 null 字段）
        data.io?.let { io ->
            io.doItems?.let { ioDoItems = it }
            io.diItems?.let { ioDiItems = it }
        }

        // 所有字段更新完毕后通知 StateFlow 订阅者
        emitSnapshot()
    }

    /** 设置连接状态（来自 WebSocket 连接/断开回调） */
    fun setConnectionState(connected: Boolean) {
        this.connected = connected
        emitSnapshot()
    }

    /** 设置主机信息 */
    fun setHostInfo(host: String, port: Int) {
        this.host = host
        this.port = port
        emitSnapshot()
    }

    /** 设置设备编号（机器人编号），更新后通知顶栏等订阅者 */
    fun setDeviceNo(no: String) {
        if (no.isEmpty()) return
        deviceNo = no
        emitSnapshot()
    }

    /** 重置为初始状态（登出时） */
    fun reset() {
        latestData = null
        batterySoc = null
        connected = false
        chassisSoc = "--"
        chassisVoltage = "--"
        chassisCurrent = "--"
        chassisCapacity = "--"
        chassisTemp = "--"
        chassisGear = "--"
        chassisSteering = "--"
        chassisBrake = "--"
        chassisVelocity = "--"
        isCharging = false
        robotDirection = "--"
        odomX = "--"
        odomY = "--"
        odomYaw = "--"
        odomDistance = "--"
        odomLinearActual = "--"
        odomAngularActual = "--"
        mapPoseX = "--"
        mapPoseY = "--"
        mapPoseYaw = "--"
        auxGrindLift = false
        auxWater = false
        auxFan = false
        auxLight = false
        ioDoItems = emptyList()
        ioDiItems = emptyList()
        emitSnapshot()
    }
}
