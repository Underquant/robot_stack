package com.subei.ros2grindmaster.widget.util

/**
 * 列表工具扩展。
 */

/** 超出 [max] 时从头部丢弃最旧元素（日志列表统一裁剪口径） */
fun <T> MutableList<T>.trimHead(max: Int) {
    if (size > max) subList(0, size - max).clear()
}
