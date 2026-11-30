package com.subei.ros2grindmaster.widget.common

import android.content.Context
import com.subei.ros2grindmaster.config.Config

/** 自动作业页左侧“任务 + 参数”面板的显示状态。 */
object AutoPanelVisibilityPref {
    fun isVisible(context: Context): Boolean =
        context.getSharedPreferences(Config.PREFS_NAME, Context.MODE_PRIVATE)
            .getBoolean(Config.KEY_AUTO_LEFT_PANEL_VISIBLE, true)

    fun setVisible(context: Context, visible: Boolean) {
        context.getSharedPreferences(Config.PREFS_NAME, Context.MODE_PRIVATE)
            .edit()
            .putBoolean(Config.KEY_AUTO_LEFT_PANEL_VISIBLE, visible)
            .apply()
    }
}
