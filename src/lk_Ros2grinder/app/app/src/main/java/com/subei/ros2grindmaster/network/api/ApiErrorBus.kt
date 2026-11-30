package com.subei.ros2grindmaster.network.api

import kotlinx.coroutines.flow.MutableSharedFlow
import kotlinx.coroutines.flow.SharedFlow
import kotlinx.coroutines.flow.asSharedFlow

/**
 * API 全局错误事件总线。
 * 当 [safeApiCall] 捕获到异常时自动发射错误消息，
 * 页面可通过 [collectErrors] 扩展函数监听并显示 Toast。
 */
object ApiErrorBus {

    private val _errors = MutableSharedFlow<String>(extraBufferCapacity = 5)
    val errors: SharedFlow<String> = _errors.asSharedFlow()

    fun post(message: String) {
        _errors.tryEmit(message)
    }
}
