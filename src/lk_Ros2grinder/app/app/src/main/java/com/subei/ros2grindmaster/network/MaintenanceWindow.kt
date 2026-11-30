package com.subei.ros2grindmaster.network

import android.os.Handler
import android.os.Looper

/**
 * 维护窗口 — 主动维护期间（环境自检「一键修复」）主控会重启 / 车机程序会中断，这段时间
 * 内的 WS 断开与状态异常都是预期行为，不该弹全局告警盖住操作者正在看的修复结果。
 *
 * 与 [UpgradeProgressWatcher.isUpgrading] 用途相同但来源不同：升级有状态帧推送、由升级
 * 流程自己开关；修复没有推送，只能由发起方在请求前后开窗/关窗。因此必须带兜底超时，
 * 否则异常路径（如请求超时后进程被回收）会让窗口一直开着，之后真的失联也不弹告警。
 */
object MaintenanceWindow {

    @Volatile
    var active: Boolean = false
        private set

    private val handler = Handler(Looper.getMainLooper())
    private val closeTask = Runnable { active = false }

    /** 开窗 [timeoutMs] 毫秒；重复调用会重置超时 */
    fun begin(timeoutMs: Long) {
        active = true
        handler.removeCallbacks(closeTask)
        handler.postDelayed(closeTask, timeoutMs)
    }

    /** 维护结束，立即关窗 */
    fun end() {
        handler.removeCallbacks(closeTask)
        active = false
    }
}
