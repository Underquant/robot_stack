package com.subei.ros2grindmaster.widget.common

import android.content.Context
import com.subei.ros2grindmaster.config.Config

/**
 * 主界面左侧边栏显示状态。
 *
 * 通用设置页负责写入；MainActivity 在启动、返回前台和顶栏菜单操作时读取并立即应用。
 * 默认显示，避免升级后首次启动突然丢失主导航。
 */
object SidebarVisibilityPref {
    fun isVisible(context: Context): Boolean =
        context.getSharedPreferences(Config.PREFS_NAME, Context.MODE_PRIVATE)
            .getBoolean(Config.KEY_SIDEBAR_VISIBLE, true)

    fun setVisible(context: Context, visible: Boolean) {
        context.getSharedPreferences(Config.PREFS_NAME, Context.MODE_PRIVATE)
            .edit()
            .putBoolean(Config.KEY_SIDEBAR_VISIBLE, visible)
            .apply()
    }
}
