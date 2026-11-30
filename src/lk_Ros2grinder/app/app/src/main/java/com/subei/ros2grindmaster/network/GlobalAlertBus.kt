package com.subei.ros2grindmaster.network

import com.subei.ros2grindmaster.data.model.ErrorItem
import kotlinx.coroutines.flow.MutableSharedFlow
import kotlinx.coroutines.flow.SharedFlow
import kotlinx.coroutines.flow.asSharedFlow

/**
 * 全局告警事件总线 — 单例
 * 
 * 用于发布各种全局告警事件，包括：
 * - 连接断开/重连
 * - 故障告警
 * - 机器人状态异常
 * 
 * 所有页面通过 GlobalAlertWatcher 统一监听并显示系统级弹窗
 */
object GlobalAlertBus {

    /** 告警事件类型 */
    sealed class AlertEvent {
        // 连接相关
        data class Disconnected(val reason: String) : AlertEvent()
        object Reconnected : AlertEvent()
        
        // 故障告警
        data class FaultDetected(val errors: List<ErrorItem>) : AlertEvent()
        object FaultCleared : AlertEvent()
        
        // 机器人状态异常
        data class RobotStatusAbnormal(val status: String, val reason: String?) : AlertEvent()
        object RobotStatusNormal : AlertEvent()
    }

    private val _events = MutableSharedFlow<AlertEvent>(extraBufferCapacity = 10)
    val events: SharedFlow<AlertEvent> = _events.asSharedFlow()

    // ── 连接状态 ──
    fun postDisconnected(reason: String) {
        _events.tryEmit(AlertEvent.Disconnected(reason))
    }

    fun postReconnected() {
        _events.tryEmit(AlertEvent.Reconnected)
    }

    // ── 故障告警 ──
    fun postFaultDetected(errors: List<ErrorItem>) {
        _events.tryEmit(AlertEvent.FaultDetected(errors))
    }

    fun postFaultCleared() {
        _events.tryEmit(AlertEvent.FaultCleared)
    }

    // ── 机器人状态 ──
    fun postRobotStatusAbnormal(status: String, reason: String?) {
        _events.tryEmit(AlertEvent.RobotStatusAbnormal(status, reason))
    }

    fun postRobotStatusNormal() {
        _events.tryEmit(AlertEvent.RobotStatusNormal)
    }
}
