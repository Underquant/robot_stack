package com.subei.ros2grindmaster.data.model

/**
 * 操作日志条目 — 记录用户在 App 中的关键操作
 *
 * @param id 自增 ID
 * @param timestamp 操作发生的时间戳
 * @param time 格式化的时间字符串（如 "14:30:25"）
 * @param action 操作动作标识（如 "manual"）
 * @param description 操作的详细描述
 * @param category 操作分类（manual, map, navigation, other）
 * @param result 操作结果："success" 或 "failure"
 */
data class SysLog(
    val id: Long,
    val timestamp: Long,
    val time: String,
    val action: String,
    val description: String,
    val category: String,
    val result: String = "success"
) {
    companion object {
        private var nextId = 0L

        /** 生成自增 ID */
        fun nextId(): Long = nextId++
    }
}
