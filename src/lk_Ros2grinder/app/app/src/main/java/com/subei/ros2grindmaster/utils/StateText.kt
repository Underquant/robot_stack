package com.subei.ros2grindmaster.utils

/**
 * 底盘等硬件状态的文字映射 — 解决 档位/刹车 在多个页面重复手写映射的问题。
 */
object StateText {

    /** 档位：0=N / 1=前进 / 2=后退 / null=-- */
    fun gear(gear: Int?): String = when (gear) {
        0 -> "N"
        1 -> "前进"
        2 -> "后退"
        null -> "--"
        else -> "$gear"
    }

    /** 刹车：null=-- / >0=刹车 / 其余=释放 */
    fun brake(brake: Int?): String = when {
        brake == null -> "--"
        brake > 0 -> "刹车"
        else -> "释放"
    }
}
