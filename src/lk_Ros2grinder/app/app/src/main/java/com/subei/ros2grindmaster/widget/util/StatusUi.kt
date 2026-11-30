package com.subei.ros2grindmaster.widget.util

import com.subei.ros2grindmaster.config.Config
import com.subei.ros2grindmaster.widget.manager.ThemeColors

/**
 * 主题色 × 业务状态的映射 — 统一 运行状态/电量 的配色规则。
 * 原实现散落在 RobotSystemActivity / TopBarGlobalInfo / RecordFragment 等页面。
 */

/** 运行状态中文文本 → 主题色：在线=绿 / 异常=红 / 其余（离线等）=弱化灰 */
fun ThemeColors.statusColor(statusText: String?): Int = when (statusText) {
    Config.RobotStatus.ONLINE -> accentGreen
    Config.RobotStatus.ERROR -> accentRed
    else -> textDim
}

/** 电量三档配色：≤低电量阈值(20%) 红 / ≤50% 橙 / >50% 绿 */
fun ThemeColors.socColor(soc: Int): Int = when {
    soc <= Config.LOW_BATTERY_THRESHOLD -> accentRed
    soc <= 50 -> accentOrange
    else -> accentGreen
}
