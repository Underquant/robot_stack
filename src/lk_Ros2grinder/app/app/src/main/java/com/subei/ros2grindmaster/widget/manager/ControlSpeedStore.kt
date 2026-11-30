package com.subei.ros2grindmaster.widget.manager

import com.subei.ros2grindmaster.config.Config
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow

/**
 * 作业参数共享存储 — 单例
 *
 * 「遥控」与「自动」两个界面的滑杆共用同一份值：
 * 任一界面调节后写入这里，另一界面订阅后同步回填，保证两处显示一致、下发值一致。
 *
 * 各值均为整数刻度（滑杆 decimals=0，程序化赋值与拖动都落在整数上）。
 */
object ControlSpeedStore {

    /** 底盘直行速度上限（mm/s） */
    const val LINEAR_MM_S_MAX = 500f

    /** 底盘旋转速度上限（%） */
    const val ANGULAR_PERCENT_MAX = 100f

    /** 磨盘压力上限（N） */
    const val PRESSURE_N_MAX = 300f

    /** 磨盘压力（N） */
    private val _pressureN = MutableStateFlow(80f)
    val pressureN: StateFlow<Float> = _pressureN.asStateFlow()

    /** 研磨电机转速（rpm） */
    private val _vfdRpm = MutableStateFlow(Config.Grinder.VFD_SPEED_DEFAULT)
    val vfdRpm: StateFlow<Float> = _vfdRpm.asStateFlow()

    /**
     * 研磨电机转速量程 — 以车机下发为准（唯一来源 = 车机 sbRos/utils/grinder_hw.py，
     * 随 /status、/ws 的 vfd 对象下发）；车机未连上时用 Config.Grinder 兜底。
     */
    private val _vfdMin = MutableStateFlow(Config.Grinder.VFD_SPEED_MIN)
    val vfdMin: StateFlow<Float> = _vfdMin.asStateFlow()
    private val _vfdMax = MutableStateFlow(Config.Grinder.VFD_SPEED_MAX)
    val vfdMax: StateFlow<Float> = _vfdMax.asStateFlow()

    /** 是否已收到过车机量程（决定要不要把默认转速切到车机的 default） */
    private var vfdLimitsApplied = false

    /** 底盘直行速度（mm/s） */
    private val _linearMmS = MutableStateFlow(30f)
    val linearMmS: StateFlow<Float> = _linearMmS.asStateFlow()

    /** 底盘旋转速度（%） */
    private val _angularPercent = MutableStateFlow(70f)
    val angularPercent: StateFlow<Float> = _angularPercent.asStateFlow()

    fun setPressureN(v: Float) {
        _pressureN.value = v.coerceIn(0f, PRESSURE_N_MAX)
    }

    fun setVfdRpm(v: Float) {
        _vfdRpm.value = v.coerceIn(_vfdMin.value, _vfdMax.value)
    }

    /**
     * 用车机下发的量程校准转速上限（车机连上后由 RobotState 转发调用）。
     *
     * default 只在首次收到量程、且用户还没调过滑条（值仍是离线兜底默认值）时采用，
     * 避免把用户已经设定的转速覆盖掉。
     */
    fun applyVfdLimits(min: Float, max: Float, default: Float? = null) {
        if (max < min) return
        _vfdMin.value = min
        _vfdMax.value = max
        if (!vfdLimitsApplied) {
            vfdLimitsApplied = true
            if (default != null && _vfdRpm.value == Config.Grinder.VFD_SPEED_DEFAULT) {
                _vfdRpm.value = default
            }
        }
        _vfdRpm.value = _vfdRpm.value.coerceIn(min, max)
    }

    fun setLinearMmS(v: Float) {
        _linearMmS.value = v.coerceIn(0f, LINEAR_MM_S_MAX)
    }

    fun setAngularPercent(v: Float) {
        _angularPercent.value = v.coerceIn(0f, ANGULAR_PERCENT_MAX)
    }

    // ───────────────────────────────────────────────
    // 下发执行端（作业）用的换算 —— 与后端 /working/params 的 work_speed / turn_speed 同口径
    // ───────────────────────────────────────────────

    /** 旋转滑杆 100% 对应的作业转向角速度（rad/s），即 path_follower 的 rotate_angular 上限 */
    const val WORK_TURN_RAD_S_MAX = 0.15f

    /** 作业转向角速度下限（rad/s），滑杆 0% 时取它（为 0 会让原地转向永远完不成） */
    const val WORK_TURN_RAD_S_MIN = 0.04f

    /** 作业直行速度（m/s）：滑杆 mm/s 直通换算，30 → 0.03，500 → 0.5 */
    fun workSpeedMs(): Float = (linearMmS.value / 1000f).coerceIn(0.01f, 0.5f)

    /** 作业转向角速度（rad/s）：滑杆 0~100% 线性映射 0.04~0.15 */
    fun workTurnSpeedRadS(): Float =
        (WORK_TURN_RAD_S_MIN +
            angularPercent.value / 100f * (WORK_TURN_RAD_S_MAX - WORK_TURN_RAD_S_MIN))
            .coerceIn(WORK_TURN_RAD_S_MIN, WORK_TURN_RAD_S_MAX)
}
