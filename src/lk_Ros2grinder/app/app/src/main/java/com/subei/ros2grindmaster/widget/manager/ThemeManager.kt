package com.subei.ros2grindmaster.widget.manager

import android.content.Context
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.widget.sbMapCommon.container.SbMapHostContainer
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbThemeColors

object ThemeManager {

    private const val PREFS_KEY = "theme_prefs"
    private const val KEY_COMBINED_INDEX = "combined_theme_index"

    /** 当前激活的 combined index (0-3) */
    var currentCombinedIndex: Int = 0
        private set

    val currentThemeEntry: ThemeEntry
        get() = ThemeConfig.getTheme(currentCombinedIndex)

    val isDarkMode: Boolean
        get() = currentThemeEntry.isDark

    /** 当前主题的 Android StyleRes ID */
    val currentStyleRes: Int
        get() = currentThemeEntry.styleRes

    /** 当前主题的代码色值（兼容旧有代码） */
    val currentColors: ThemeColors
        get() = ThemeConfig.getColors(currentCombinedIndex)

    // ── 变更追踪（让后台 Activity 检测到主题切换后 recreate） ──
    private var _themeGeneration = 0L

    fun getThemeGeneration(): Long = _themeGeneration

    // ── 初始化 ──

    /**
     * 用户手动选过主题 → 以用户选择为准；从未选过 → 用出厂默认主题。
     */
    fun init(context: Context) {
        val prefs = context.getSharedPreferences(PREFS_KEY, Context.MODE_PRIVATE)
        val stored = prefs.getInt(KEY_COMBINED_INDEX, -1)
        currentCombinedIndex = if (stored >= 0) {
            stored.coerceIn(ThemeConfig.ALL_THEMES.indices)
        } else {
            ThemeConfig.DEFAULT_COMBINED_INDEX
        }
    }

    /** 直接设置指定 combined index */
    fun setThemeDirect(context: Context, combinedIndex: Int): Boolean {
        val idx = combinedIndex.coerceIn(ThemeConfig.ALL_THEMES.indices)
        if (idx == currentCombinedIndex) return false
        return applyTheme(context, idx)
    }

    private fun applyTheme(context: Context, newIndex: Int): Boolean {
        currentCombinedIndex = newIndex
        _themeGeneration++
        val prefs = context.getSharedPreferences(PREFS_KEY, Context.MODE_PRIVATE)
        prefs.edit().putInt(KEY_COMBINED_INDEX, newIndex).apply()
        _listeners.forEach { it.invoke() }
        return true
    }

    // ── 监听器 ──

    private val _listeners = mutableListOf<() -> Unit>()

    fun addChangeListener(listener: () -> Unit) {
        _listeners.add(listener)
    }

    fun removeChangeListener(listener: () -> Unit) {
        _listeners.remove(listener)
    }

    // ── 预览色块 ──

    fun getPreviewColors(index: Int): IntArray {
        // 返回主题预览色块 [背景层, 强调色, 成功色, 辅助色, 文字色]
        // 五块颜色互不重复，能完整代表主题的层次/强调/文字观感
        // 颜色值从 ThemeConfig 获取，与 themes.xml 完全一致
        val colors = ThemeConfig.getColors(
            index.coerceIn(ThemeConfig.ALL_THEMES.indices)
        )
        return intArrayOf(
            colors.bgSecondary,
            colors.accentColor,
            colors.accentGreen,
            colors.accentPurple,
            colors.textPrimary,
        )
    }

    /** 从 themeGroupIndex(0/1) 和 isDark 获取预览色块 */
    fun getPreviewColorsForGroup(themeGroupIdx: Int, dark: Boolean): IntArray {
        val ci = ThemeConfig.getCombinedIndex(themeGroupIdx, dark)
        return getPreviewColors(ci)
    }
}

/**
 * 统一地图配色（全 app 一套），跟随当前主题深浅自动切换：
 *   仅两色：可行走/未探索/未建图区域 = 与背景同一底色；障碍 = 另一色。
 *   浅色 → 白底 + 黑障碍；深色 → 深底 + 亮白障碍。
 */
fun mapThemeColors(): SbThemeColors {
    val base = SbThemeColors.fromThemeColors(ThemeManager.currentColors)
    return if (ThemeManager.isDarkMode) {
        val bg = 0xFF0F1114.toInt()
        base.copy(
            bg = bg,
            free = bg,
            unknown = bg,
            occupied = 0xFFEFF2F5.toInt(),
            occupiedHot = 0xFFF5F7F9.toInt(),
            occupiedCool = 0xFF9AA2AB.toInt(),
        )
    } else {
        val bg = android.graphics.Color.WHITE
        base.copy(
            bg = bg,
            free = bg,
            unknown = bg,
            occupied = android.graphics.Color.BLACK,
            occupiedHot = android.graphics.Color.BLACK,
            occupiedCool = android.graphics.Color.parseColor("#666666"),
        )
    }
}

/** 应用统一地图配色（随当前主题深浅） */
fun SbMapHostContainer.applyMapTheme() {
    themeColors = mapThemeColors()
}
