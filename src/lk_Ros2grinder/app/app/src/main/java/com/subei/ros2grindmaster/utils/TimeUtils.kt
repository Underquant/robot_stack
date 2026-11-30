package com.subei.ros2grindmaster.utils

/**
 * 时间展示辅助 — 后端时间串（如 "yyyy-MM-dd HH:mm:ss"）与 UI 展示格式的转换。
 * 原逻辑在 MyLogsActivity / MyLogErrsActivity 各复制一份，收敛至此。
 */
object TimeUtils {

    /** 从后端 createdAt 提取时间部分 "HH:mm:ss"（长度不足时原样返回） */
    fun timePart(createdAt: String): String =
        if (createdAt.length >= 19) createdAt.substring(11, 19) else createdAt
}
