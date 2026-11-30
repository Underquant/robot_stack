package com.subei.ros2grindmaster.data.model

/**
 * 错误日志条目 — 记录 App 运行中发生的各类错误
 *
 * @param id 自增 ID
 * @param timestamp 错误发生时间戳
 * @param time 格式化的时间字符串（如 "14:30:25"）
 * @param source 错误来源（如 "ApiClient", "WebSocket", "Login", "Task" 等）
 * @param errorCode 错误代码（如 "NETWORK_ERROR", "SERVER_ERROR", "TIMEOUT" 等）
 * @param message 错误描述信息
 * @param detail 详细错误信息（可选，如堆栈或响应正文）
 */
data class SysLogErr(
    val id: Long,
    val timestamp: Long,
    val time: String,
    val source: String,
    val errorCode: String,
    val message: String,
    val detail: String = ""
) {
    companion object {
        private var nextId = 0L

        /** 生成自增 ID */
        fun nextId(): Long = nextId++
    }

    /** 根据错误代码返回严重级别 */
    fun severity(): String = when {
        errorCode.contains("NETWORK") || errorCode.contains("TIMEOUT") -> "warning"
        errorCode.contains("SERVER") || errorCode.contains("AUTH") -> "error"
        errorCode.contains("NOT_FOUND") -> "info"
        // 后端 level 直转的码(见 MyLogErrsActivity.levelToErrorCode): WARNING / INFO
        // 不含上面任何关键字 ⟹ 原先一律落到 else 的 "error", 警告/提示被标成红色「错误」
        errorCode.contains("WARN") -> "warning"
        errorCode.contains("INFO") -> "info"
        else -> "error"
    }
}
