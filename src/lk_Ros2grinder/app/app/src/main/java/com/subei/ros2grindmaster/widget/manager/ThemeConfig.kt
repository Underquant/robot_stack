package com.subei.ros2grindmaster.widget.manager

import android.graphics.Color
import androidx.annotation.StyleRes
import com.subei.ros2grindmaster.R

/**
 * 主题索引映射（与 values/themes.xml 中 themeIndex 保持一致）：
 *   0 = 暖灰深色  WarmDark
 *   1 = 暖灰浅色  WarmLight
 *   2 = 深蓝深色  SlateDark
 *   3 = 深蓝浅色  SlateLight
 *   4 = 炭黑深色  CarbonDark
 *   5 = 炭黑浅色  CarbonLight
 *   6 = 琥珀深色  AmberDark
 *   7 = 琥珀浅色  AmberLight
 */
data class ThemeEntry(
    val name: String,
    val nameEn: String,
    @StyleRes val styleRes: Int,
    val isDark: Boolean
)

/** 代码中使用的主题色值（所有 hex 值与 themes.xml 完全一致） */
data class ThemeColors(
    // ── 背景层 ──
    val bgSecondary: Int,
    // ── 卡片 ──
    val cardBg: Int,
    val cardBorder: Int,
    // ── 地图 ──
    val mapBg: Int,
    val mapUnknown: Int,
    val mapFree: Int,
    val mapOccupied: Int,
    // ── 主色 (accent) ──
    val accentColor: Int,
    val accentCyan: Int,
    val accentCyanDim: Int,
    val accentGreen: Int,
    val accentPurple: Int,
    val accentRed: Int,
    val accentYellow: Int,
    val accentOrange: Int,
    // ── 文字 ──
    val textPrimary: Int,
    val textSecondary: Int,
    val textDim: Int,
    val textMuted: Int,
    // ── 导航 ──
    val navActive: Int,
    val navInactive: Int,
    // ── Surface ──
    val surface: Int,
    val surfaceVariant: Int,
    // ── Outline ──
    val outline: Int,
    val outlineVariant: Int,
    // ── 状态色 ──
    val success: Int,
    val warning: Int,
    val info: Int,
    // ── 错误色 ──
    val error: Int,
    // ── 研磨机横屏侧边栏 ──
    val sidebarItemBgActive: Int,
    val sidebarItemBgInactive: Int,
    val sidebarItemTextActive: Int,
    val sidebarItemTextInactive: Int,
    val sidebarItemIconActive: Int,
    val sidebarItemIconInactive: Int,
    val sidebarIndicator: Int,
)

object ThemeConfig {

    val WARM_DARK = ThemeEntry(
        name = "暖灰-深色", nameEn = "Warm Dark",
        styleRes = R.style.Theme_ROS2Controller_WarmDark,
        isDark = true
    )
    val WARM_LIGHT = ThemeEntry(
        name = "暖灰-浅色", nameEn = "Warm Light",
        styleRes = R.style.Theme_ROS2Controller_WarmLight,
        isDark = false
    )
    val SLATE_DARK = ThemeEntry(
        name = "深蓝-深色", nameEn = "Slate Dark",
        styleRes = R.style.Theme_ROS2Controller_SlateDark,
        isDark = true
    )
    val SLATE_LIGHT = ThemeEntry(
        name = "深蓝-浅色", nameEn = "Slate Light",
        styleRes = R.style.Theme_ROS2Controller_SlateLight,
        isDark = false
    )
    val CARBON_DARK = ThemeEntry(
        name = "炭黑-深色", nameEn = "Carbon Dark",
        styleRes = R.style.Theme_ROS2Controller_CarbonDark,
        isDark = true
    )
    val CARBON_LIGHT = ThemeEntry(
        name = "炭黑-浅色", nameEn = "Carbon Light",
        styleRes = R.style.Theme_ROS2Controller_CarbonLight,
        isDark = false
    )
    val AMBER_DARK = ThemeEntry(
        name = "琥珀-深色", nameEn = "Amber Dark",
        styleRes = R.style.Theme_ROS2Controller_AmberDark,
        isDark = true
    )
    val AMBER_LIGHT = ThemeEntry(
        name = "琥珀-浅色", nameEn = "Amber Light",
        styleRes = R.style.Theme_ROS2Controller_AmberLight,
        isDark = false
    )

    val ALL_THEMES = listOf(
        WARM_DARK, WARM_LIGHT,
        SLATE_DARK, SLATE_LIGHT,
        CARBON_DARK, CARBON_LIGHT,
        AMBER_DARK, AMBER_LIGHT
    )

    /** 用户从未手动选过主题时的出厂默认（暖灰-浅色） */
    const val DEFAULT_COMBINED_INDEX = 1

    data class ThemeGroup(val name: String, val nameEn: String, val darkIndex: Int, val lightIndex: Int)

    val THEME_GROUPS = listOf(
        ThemeGroup("暖灰", "Warm",   0, 1),
        ThemeGroup("深蓝", "Slate",  2, 3),
        ThemeGroup("炭黑", "Carbon", 4, 5),
        ThemeGroup("琥珀", "Amber",  6, 7)
    )

    fun getTheme(combinedIndex: Int): ThemeEntry =
        ALL_THEMES.getOrElse(combinedIndex) { WARM_DARK }

    fun getCombinedIndex(themeIndex: Int, isDark: Boolean): Int = when {
        themeIndex == 0 && isDark  -> 0
        themeIndex == 0 && !isDark -> 1
        themeIndex == 1 && isDark  -> 2
        themeIndex == 1 && !isDark -> 3
        themeIndex == 2 && isDark  -> 4
        themeIndex == 2 && !isDark -> 5
        themeIndex == 3 && isDark  -> 6
        themeIndex == 3 && !isDark -> 7
        else -> 0
    }

    fun getColorsForEntry(entry: ThemeEntry): ThemeColors = when (entry.nameEn) {
        "Warm Dark"   -> WARM_DARK_COLORS
        "Warm Light"  -> WARM_LIGHT_COLORS
        "Slate Dark"  -> SLATE_DARK_COLORS
        "Slate Light" -> SLATE_LIGHT_COLORS
        "Carbon Dark"  -> CARBON_DARK_COLORS
        "Carbon Light" -> CARBON_LIGHT_COLORS
        "Amber Dark"   -> AMBER_DARK_COLORS
        "Amber Light"  -> AMBER_LIGHT_COLORS
        else          -> WARM_DARK_COLORS
    }

    fun getColors(combinedIndex: Int): ThemeColors = getColorsForEntry(getTheme(combinedIndex))

    // ═══════════════════════════════════════════════════════════════
    // 颜色定义 —【唯一真源是 values/themes.xml】，这里是它的镜像
    // 使用 Long.toColor() 避免 Color.rgb() 的精度误差
    //
    // ⚠ 改色必须两处同步：themes.xml 的 <item name="sb_*"> 改了，这里同名
    //   字段必须跟着改，否则「XML 用 ?attr 渲染 / Kotlin 用本类渲染」的
    //   同一个控件会呈现两种颜色（历史上暖灰主题就是因此长期显示旧红色）。
    //
    // 设计理念：
    // - 暖灰：中性暖调 + 工业琥珀橙强调（红色只留给 error/急停）
    // - 深蓝：冷调深蓝 + 蓝色强调，背景带明显蓝底色，适合控制台/仪表盘
    // - 四色系 + 深浅模式 = 8 套主题
    // - 所有颜色为工业专业配色，无霓虹/发光/赛博风格
    // ═══════════════════════════════════════════════════════════════

    private fun Long.toColor(): Int = this.toInt()

    /** 暖灰-深色 — 硬核工程风深色面板（工业琥珀橙强调） */
    private val WARM_DARK_COLORS = ThemeColors(
        // 背景（层次递进，避免纯黑）
        bgSecondary   = 0xFF1E2127.toColor(),
        // 卡片
        cardBg        = 0xFF21252C.toColor(),
        cardBorder    = 0xFF3A414A.toColor(),
        // 地图（深色模式：可行走区为暗灰蓝，障碍物为白色高亮）
        mapBg         = 0xFF17191E.toColor(),
        mapUnknown    = 0xFF2A2E36.toColor(),
        mapFree       = 0xFF3C434E.toColor(),
        mapOccupied   = 0xFFFFFFFF.toColor(),
        // 主色（工业琥珀橙 #F58A2C，与 themes.xml sb_accent_cyan 一致）
        accentColor   = 0xFFF58A2C.toColor(),
        accentCyan    = 0xFFF58A2C.toColor(),
        accentCyanDim = 0xFFC9721F.toColor(),
        // 辅助色
        accentGreen    = 0xFF4CC38A.toColor(),
        // 第三色
        accentPurple  = 0xFF9AA6F2.toColor(),
        // 警示/错误（红色独占，不与品牌色混用）
        accentRed     = 0xFFE05555.toColor(),
        // 其它强调
        accentYellow  = 0xFFD9C253.toColor(),
        accentOrange  = 0xFFF58A2C.toColor(),
        // 文字
        textPrimary   = 0xFFEFF2F6.toColor(),
        textSecondary = 0xFFA3AAB4.toColor(),
        textDim       = 0xFF747C88.toColor(),
        textMuted     = 0xFF5E6670.toColor(),
        // 导航
        navActive     = 0xFFF58A2C.toColor(),
        navInactive   = 0xFF5E6670.toColor(),
        // Surface
        surface          = 0xFF21252C.toColor(),
        surfaceVariant   = 0xFF262A31.toColor(),
        // Outline
        outline        = 0xFF474E58.toColor(),
        outlineVariant = 0xFF3A414A.toColor(),
        // 状态
        success          = 0xFF4CC38A.toColor(),
        warning          = 0xFFD9C253.toColor(),
        info             = 0xFF56A8E0.toColor(),
        // 错误
        error            = 0xFFE05555.toColor(),
        // 侧边栏 (WarmDark)
        sidebarItemBgActive     = 0xFF1E2127.toColor(),
        sidebarItemBgInactive   = 0x00000000,
        sidebarItemTextActive   = 0xFFEFF2F6.toColor(),
        sidebarItemTextInactive = 0xFFA3AAB4.toColor(),
        sidebarItemIconActive   = 0xFFF58A2C.toColor(),
        sidebarItemIconInactive = 0xFF5E6670.toColor(),
        sidebarIndicator        = 0xFFF58A2C.toColor(),
    )

    /** 暖灰-浅色 — 明亮工业控制面板（工业琥珀橙强调，高对比） */
    private val WARM_LIGHT_COLORS = ThemeColors(
        bgSecondary   = 0xFFE3E6EB.toColor(),
        cardBg        = 0xFFFFFFFF.toColor(),
        cardBorder    = 0xFFB7BDC7.toColor(),
        mapBg         = 0xFFD9DCE2.toColor(),
        mapUnknown    = 0xFF9098A6.toColor(),
        mapFree       = 0xFFFCFDFE.toColor(),
        mapOccupied   = 0xFFFFFFFF.toColor(),
        // 主色（工业琥珀橙 #D9741E，浅色背景上取深版保 4.5:1 对比度）
        accentColor   = 0xFFD9741E.toColor(),
        accentCyan    = 0xFFD9741E.toColor(),
        accentCyanDim = 0xFFB05A12.toColor(),
        accentGreen    = 0xFF2E9359.toColor(),
        accentPurple  = 0xFF6E7FD8.toColor(),
        accentRed     = 0xFFCC3B3B.toColor(),
        accentYellow  = 0xFFA08A28.toColor(),
        accentOrange  = 0xFFD9741E.toColor(),
        // 文字（对比度修复后的值，与 themes.xml 一致）
        textPrimary   = 0xFF14161B.toColor(),
        textSecondary = 0xFF3A4250.toColor(),
        textDim       = 0xFF5C6573.toColor(),
        textMuted     = 0xFF7B8290.toColor(),
        navActive     = 0xFFD9741E.toColor(),
        navInactive   = 0xFF5C6573.toColor(),
        surface          = 0xFFFFFFFF.toColor(),
        surfaceVariant   = 0xFFF2F4F7.toColor(),
        outline        = 0xFF98A0AC.toColor(),
        outlineVariant = 0xFFB7BDC7.toColor(),
        success          = 0xFF2E9359.toColor(),
        warning          = 0xFFA08A28.toColor(),
        info             = 0xFF3D74C4.toColor(),
        error            = 0xFFCC3B3B.toColor(),
        // 侧边栏 (WarmLight)
        sidebarItemBgActive     = 0xFFD9DCE2.toColor(),
        sidebarItemBgInactive   = 0x00000000,
        sidebarItemTextActive   = 0xFF14161B.toColor(),
        sidebarItemTextInactive = 0xFF3A4250.toColor(),
        sidebarItemIconActive   = 0xFFD9741E.toColor(),
        sidebarItemIconInactive = 0xFF7B8290.toColor(),
        sidebarIndicator        = 0xFFD9741E.toColor(),
    )

    /** 深蓝-深色 — 控制台/仪表盘深色 */
    private val SLATE_DARK_COLORS = ThemeColors(
        bgSecondary   = 0xFF141C2C.toColor(),
        cardBg        = 0xFF172033.toColor(),
        cardBorder    = 0xFF2C3A58.toColor(),
        mapBg         = 0xFF0E1422.toColor(),
        mapUnknown    = 0xFF222C46.toColor(),
        mapFree       = 0xFF35425C.toColor(),
        mapOccupied   = 0xFFFFFFFF.toColor(),
        accentColor   = 0xFF4D9FFF.toColor(),
        accentCyan    = 0xFF4D9FFF.toColor(),
        accentCyanDim = 0xFF3B75D6.toColor(),
        accentGreen    = 0xFF3FBF8A.toColor(),
        accentPurple  = 0xFF7B90F0.toColor(),
        accentRed     = 0xFFE86A6A.toColor(),
        accentYellow  = 0xFFD4BC54.toColor(),
        accentOrange  = 0xFFDCA04C.toColor(),
        textPrimary   = 0xFFE5ECF8.toColor(),
        textSecondary = 0xFF8E9DBB.toColor(),
        textDim       = 0xFF5C6C96.toColor(),
        textMuted     = 0xFF46546F.toColor(),
        navActive     = 0xFF4D9FFF.toColor(),
        navInactive   = 0xFF46546F.toColor(),
        surface          = 0xFF172033.toColor(),
        surfaceVariant   = 0xFF1B2540.toColor(),
        outline        = 0xFF2C3A58.toColor(),
        outlineVariant = 0xFF22304E.toColor(),
        success          = 0xFF3FBF8A.toColor(),
        warning          = 0xFFD4BC54.toColor(),
        info             = 0xFF4D9FFF.toColor(),
        error            = 0xFFE86A6A.toColor(),
        // 侧边栏 (SlateDark)
        sidebarItemBgActive     = 0xFF141C2C.toColor(),
        sidebarItemBgInactive   = 0x00000000,
        sidebarItemTextActive   = 0xFFE5ECF8.toColor(),
        sidebarItemTextInactive = 0xFF8E9DBB.toColor(),
        sidebarItemIconActive   = 0xFF4D9FFF.toColor(),
        sidebarItemIconInactive = 0xFF46546F.toColor(),
        sidebarIndicator        = 0xFF4D9FFF.toColor(),
    )

    /** 深蓝-浅色 — 清爽控制界面（高对比） */
    private val SLATE_LIGHT_COLORS = ThemeColors(
        bgSecondary   = 0xFFE2E8F4.toColor(),
        cardBg        = 0xFFFFFFFF.toColor(),
        cardBorder    = 0xFFB7C2D8.toColor(),
        mapBg         = 0xFFD8E0EF.toColor(),
        mapUnknown    = 0xFF9098A6.toColor(),
        mapFree       = 0xFFFCFDFE.toColor(),
        mapOccupied   = 0xFFFFFFFF.toColor(),
        accentColor   = 0xFF2F6FDB.toColor(),
        accentCyan    = 0xFF2F6FDB.toColor(),
        accentCyanDim = 0xFF2358B8.toColor(),
        accentGreen    = 0xFF2E9A6A.toColor(),
        accentPurple  = 0xFF667AE0.toColor(),
        accentRed     = 0xFFCC4648.toColor(),
        accentYellow  = 0xFFA08A28.toColor(),
        accentOrange  = 0xFFC07C38.toColor(),
        textPrimary   = 0xFF131B2B.toColor(),
        textSecondary = 0xFF3D4A66.toColor(),
        textDim       = 0xFF5E6B92.toColor(),
        textMuted     = 0xFF8C98B8.toColor(),
        navActive     = 0xFF2F6FDB.toColor(),
        navInactive   = 0xFF5E6B92.toColor(),
        surface          = 0xFFFFFFFF.toColor(),
        surfaceVariant   = 0xFFE8EDF8.toColor(),
        outline        = 0xFF8C98B8.toColor(),
        outlineVariant = 0xFFB7C2D8.toColor(),
        success          = 0xFF2E9A6A.toColor(),
        warning          = 0xFFA08A28.toColor(),
        info             = 0xFF2F6FDB.toColor(),
        error            = 0xFFCC4648.toColor(),
        // 侧边栏 (SlateLight)
        sidebarItemBgActive     = 0xFFD8E0EF.toColor(),
        sidebarItemBgInactive   = 0x00000000,
        sidebarItemTextActive   = 0xFF131B2B.toColor(),
        sidebarItemTextInactive = 0xFF3D4A66.toColor(),
        sidebarItemIconActive   = 0xFF2F6FDB.toColor(),
        sidebarItemIconInactive = 0xFF8C98B8.toColor(),
        sidebarIndicator        = 0xFF2F6FDB.toColor(),
    )

    /** 炭黑-深色 — 西门子/ABB 工业经典（电光蓝强调） */
    private val CARBON_DARK_COLORS = ThemeColors(
        bgSecondary   = 0xFF12141A.toColor(),
        cardBg        = 0xFF16191F.toColor(),
        cardBorder    = 0xFF2A2F38.toColor(),
        mapBg         = 0xFF1A1D24.toColor(),
        mapUnknown    = 0xFF22262E.toColor(),
        mapFree       = 0xFF2A2F38.toColor(),
        mapOccupied   = 0xFFFFFFFF.toColor(),
        accentColor   = 0xFF00A8E8.toColor(),
        accentCyan    = 0xFF00A8E8.toColor(),
        accentCyanDim = 0xFF0090C8.toColor(),
        accentGreen    = 0xFF3FBF8A.toColor(),
        accentPurple  = 0xFF8A9AF0.toColor(),
        accentRed     = 0xFFE84848.toColor(),
        accentYellow  = 0xFFD4BC54.toColor(),
        accentOrange  = 0xFFFF9A3C.toColor(),
        textPrimary   = 0xFFF2F4F7.toColor(),
        textSecondary = 0xFFA8B0BD.toColor(),
        textDim       = 0xFF6B7280.toColor(),
        textMuted     = 0xFF525864.toColor(),
        navActive     = 0xFF00A8E8.toColor(),
        navInactive   = 0xFF525864.toColor(),
        surface          = 0xFF16191F.toColor(),
        surfaceVariant   = 0xFF1A1D24.toColor(),
        outline        = 0xFF3A3F4A.toColor(),
        outlineVariant = 0xFF2A2F38.toColor(),
        success          = 0xFF3FBF8A.toColor(),
        warning          = 0xFFD4BC54.toColor(),
        info             = 0xFF00A8E8.toColor(),
        error            = 0xFFE84848.toColor(),
        sidebarItemBgActive     = 0xFF12141A.toColor(),
        sidebarItemBgInactive   = 0x00000000,
        sidebarItemTextActive   = 0xFFF2F4F7.toColor(),
        sidebarItemTextInactive = 0xFFA8B0BD.toColor(),
        sidebarItemIconActive   = 0xFF00A8E8.toColor(),
        sidebarItemIconInactive = 0xFF525864.toColor(),
        sidebarIndicator        = 0xFF00A8E8.toColor(),
    )

    /** 炭黑-浅色 — 极简白工业（深电光蓝） */
    private val CARBON_LIGHT_COLORS = ThemeColors(
        bgSecondary   = 0xFFE9EBEF.toColor(),
        cardBg        = 0xFFFFFFFF.toColor(),
        cardBorder    = 0xFFC8CCD3.toColor(),
        mapBg         = 0xFFDEE1E7.toColor(),
        mapUnknown    = 0xFFB0B6C2.toColor(),
        mapFree       = 0xFFFCFDFE.toColor(),
        mapOccupied   = 0xFF000000.toColor(),
        accentColor   = 0xFF0078B8.toColor(),
        accentCyan    = 0xFF0078B8.toColor(),
        accentCyanDim = 0xFF00609A.toColor(),
        accentGreen    = 0xFF1F8A60.toColor(),
        accentPurple  = 0xFF5A6FD8.toColor(),
        accentRed     = 0xFFC83838.toColor(),
        accentYellow  = 0xFF9A8220.toColor(),
        accentOrange  = 0xFFC07C20.toColor(),
        textPrimary   = 0xFF0A0B0D.toColor(),
        textSecondary = 0xFF3A4250.toColor(),
        textDim       = 0xFF5C6573.toColor(),
        textMuted     = 0xFF7B8290.toColor(),
        navActive     = 0xFF0078B8.toColor(),
        navInactive   = 0xFF5C6573.toColor(),
        surface          = 0xFFFFFFFF.toColor(),
        surfaceVariant   = 0xFFF8F9FB.toColor(),
        outline        = 0xFF8E96A4.toColor(),
        outlineVariant = 0xFFC8CCD3.toColor(),
        success          = 0xFF1F8A60.toColor(),
        warning          = 0xFF9A8220.toColor(),
        info             = 0xFF0078B8.toColor(),
        error            = 0xFFC83838.toColor(),
        sidebarItemBgActive     = 0xFFDEE1E7.toColor(),
        sidebarItemBgInactive   = 0x00000000,
        sidebarItemTextActive   = 0xFF0A0B0D.toColor(),
        sidebarItemTextInactive = 0xFF3A4250.toColor(),
        sidebarItemIconActive   = 0xFF0078B8.toColor(),
        sidebarItemIconInactive = 0xFF8E96A4.toColor(),
        sidebarIndicator        = 0xFF0078B8.toColor(),
    )

    /** 琥珀-深色 — CRT 终端/复古工业（深琥珀强调） */
    private val AMBER_DARK_COLORS = ThemeColors(
        bgSecondary   = 0xFF1A1612.toColor(),
        cardBg        = 0xFF1C1812.toColor(),
        cardBorder    = 0xFF3D3528.toColor(),
        mapBg         = 0xFF241F18.toColor(),
        mapUnknown    = 0xFF2D271E.toColor(),
        mapFree       = 0xFF3D3528.toColor(),
        mapOccupied   = 0xFFFFD9A0.toColor(),
        accentColor   = 0xFFFF8C00.toColor(),
        accentCyan    = 0xFFFF8C00.toColor(),
        accentCyanDim = 0xFFD87800.toColor(),
        accentGreen    = 0xFFC8B450.toColor(),
        accentPurple  = 0xFFC49A6E.toColor(),
        accentRed     = 0xFFE86848.toColor(),
        accentYellow  = 0xFFE0C868.toColor(),
        accentOrange  = 0xFFFF8C00.toColor(),
        textPrimary   = 0xFFFFD9A0.toColor(),
        textSecondary = 0xFFC4A878.toColor(),
        textDim       = 0xFF7E6E54.toColor(),
        textMuted     = 0xFF5A4E3A.toColor(),
        navActive     = 0xFFFF8C00.toColor(),
        navInactive   = 0xFF5A4E3A.toColor(),
        surface          = 0xFF1C1812.toColor(),
        surfaceVariant   = 0xFF241F18.toColor(),
        outline        = 0xFF5A4E3A.toColor(),
        outlineVariant = 0xFF3D3528.toColor(),
        success          = 0xFFC8B450.toColor(),
        warning          = 0xFFFF8C00.toColor(),
        info             = 0xFFD4A030.toColor(),
        error            = 0xFFE86848.toColor(),
        sidebarItemBgActive     = 0xFF1A1612.toColor(),
        sidebarItemBgInactive   = 0x00000000,
        sidebarItemTextActive   = 0xFFFFD9A0.toColor(),
        sidebarItemTextInactive = 0xFFC4A878.toColor(),
        sidebarItemIconActive   = 0xFFFF8C00.toColor(),
        sidebarItemIconInactive = 0xFF5A4E3A.toColor(),
        sidebarIndicator        = 0xFFFF8C00.toColor(),
    )

    /** 琥珀-浅色 — 米黄/牛皮纸（深琥珀） */
    private val AMBER_LIGHT_COLORS = ThemeColors(
        bgSecondary   = 0xFFEAE2D0.toColor(),
        cardBg        = 0xFFFFFAF0.toColor(),
        cardBorder    = 0xFFC8B898.toColor(),
        mapBg         = 0xFFDFD5BC.toColor(),
        mapUnknown    = 0xFFB8A878.toColor(),
        mapFree       = 0xFFF8F0E0.toColor(),
        mapOccupied   = 0xFF1F1408.toColor(),
        accentColor   = 0xFFB86800.toColor(),
        accentCyan    = 0xFFB86800.toColor(),
        accentCyanDim = 0xFF945200.toColor(),
        accentGreen    = 0xFF5A7820.toColor(),
        accentPurple  = 0xFF8A6840.toColor(),
        accentRed     = 0xFFB84820.toColor(),
        accentYellow  = 0xFF945200.toColor(),
        accentOrange  = 0xFFB86800.toColor(),
        textPrimary   = 0xFF1F1408.toColor(),
        textSecondary = 0xFF3A2A14.toColor(),
        textDim       = 0xFF5C4A2E.toColor(),
        textMuted     = 0xFF7E6840.toColor(),
        navActive     = 0xFFB86800.toColor(),
        navInactive   = 0xFF5C4A2E.toColor(),
        surface          = 0xFFFFFAF0.toColor(),
        surfaceVariant   = 0xFFF8F0E0.toColor(),
        outline        = 0xFFA89878.toColor(),
        outlineVariant = 0xFFC8B898.toColor(),
        success          = 0xFF5A7820.toColor(),
        warning          = 0xFF945200.toColor(),
        info             = 0xFF8A6818.toColor(),
        error            = 0xFFB84820.toColor(),
        sidebarItemBgActive     = 0xFFDFD5BC.toColor(),
        sidebarItemBgInactive   = 0x00000000,
        sidebarItemTextActive   = 0xFF1F1408.toColor(),
        sidebarItemTextInactive = 0xFF3A2A14.toColor(),
        sidebarItemIconActive   = 0xFFB86800.toColor(),
        sidebarItemIconInactive = 0xFFA89878.toColor(),
        sidebarIndicator        = 0xFFB86800.toColor(),
    )
}
