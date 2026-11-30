package com.subei.ros2grindmaster.widget.sbMapCommon.model

import android.content.Context
import com.subei.ros2grindmaster.config.Config

/**
 * 地图机器人图标样式
 *
 * 在“主题设置 → 机器人图标样式”中切换，全部地图界面（GL/PRO/legacy2d）统一生效。
 * 渲染器每帧读取 [RobotIconStylePref.current] 内存值，切换即时生效、无需重建界面。
 */
enum class SbRobotIconStyle(val label: String, val attrIndex: Int) {
    /** 水滴定位：光晕圆 + 后圆头前尖的水滴三角（默认） */
    TRIANGLE("定位水滴", 0),
    /** 圆点定位：光晕 + 主题色圆点 + 前向白色指示灯 */
    DOT("圆点定位", 1),
    /** 方向箭头：光晕 + 圆头粗前向箭头 */
    ARROW("方向箭头", 2),
    /** 简洁机身：光晕 + 圆头胶囊 + 前向指示灯 */
    AGV("胶囊机身", 3),
    /** 四轮小车：光晕 + 圆头机身 + 四角车轮（俯视） */
    FOUR_WHEEL("4轮小车", 4),
    /** 圆盘扫地机：大圆机身 + 前向深色传感条 + 顶部圆点 */
    DISK_CLEANER("圆盘扫地机", 5);

    companion object {
        fun fromAttr(v: Int): SbRobotIconStyle =
            entries.firstOrNull { it.attrIndex == v } ?: TRIANGLE
    }
}

/** 当前生效的机器人图标样式（内存缓存，避免渲染线程每帧读库） */
object RobotIconStylePref {
    @Volatile
    var current: SbRobotIconStyle = SbRobotIconStyle.TRIANGLE
        private set

    private var appContext: Context? = null

    /** 应用启动时从本地配置恢复一次（由 App.onCreate 调用） */
    fun initFromStore(context: Context) {
        appContext = context.applicationContext
        val raw = context.getSharedPreferences(Config.PREFS_NAME, Context.MODE_PRIVATE)
            .getInt(Config.KEY_ROBOT_ICON_STYLE, SbRobotIconStyle.TRIANGLE.attrIndex)
        current = SbRobotIconStyle.fromAttr(raw)
    }

    /** 切换样式并持久化（设置页调用） */
    fun set(style: SbRobotIconStyle) {
        current = style
        appContext?.getSharedPreferences(Config.PREFS_NAME, Context.MODE_PRIVATE)
            ?.edit()?.putInt(Config.KEY_ROBOT_ICON_STYLE, style.attrIndex)?.apply()
    }
}
