package com.subei.ros2grindmaster.widget.util

import android.graphics.Color
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import kotlin.math.pow

/**
 * 颜色工具扩展。
 */

/**
 * 选中项底色（列表行 / 卡片）：用语义色做低透明度叠色，叠在卡片底色上。
 *
 * 注意不要用不透明的 `accentCyanDim` 直接当底：它与选中态常用的文字色 `accentCyan`
 * 属同一色系，叠加后对比度不足 1.5:1，文字几乎看不见。
 * 叠色 + 主文字色（`textPrimary`）的表达方式在四种皮肤下都清晰。
 */
fun selectionTint(color: Int): Int = color.withAlpha(if (ThemeManager.isDarkMode) 44 else 30)

/** 将颜色转为半透明版（保持 RGB 不变，仅调整 alpha），用作徽章背景以确保文字可读。 */
fun Int.withAlphaFraction(fraction: Float): Int {
    return Color.argb(
        (Color.alpha(this) * fraction).toInt().coerceIn(0, 255),
        Color.red(this),
        Color.green(this),
        Color.blue(this)
    )
}

/** 替换 alpha 通道（0-255），RGB 保持不变 */
fun Int.withAlpha(alpha: Int): Int =
    Color.argb(alpha.coerceIn(0, 255), Color.red(this), Color.green(this), Color.blue(this))

/** 相对亮度（0-255）：0.299R + 0.587G + 0.114B */
val Int.luminance: Float
    get() = 0.299f * Color.red(this) + 0.587f * Color.green(this) + 0.114f * Color.blue(this)

/** 是否为深色（亮度 < 128），用于决定深浅背景上的文字/图标颜色（如状态栏图标明暗） */
fun Int.isDarkColor(): Boolean = luminance < 128f

/**
 * 浅色底上使用的深墨色（近黑的深灰，白底上比纯黑柔和）。
 *
 * 唯一来源：地图机器人图标的 `RobotIconPainter.inkOn()` 与 [onColor] 共用此值。
 */
const val INK_ON_LIGHT = 0xFF1C2028.toInt()

/** WCAG 相对亮度（0-1） */
private fun Int.wcagLuminance(): Double {
    fun channel(value: Int): Double {
        val s = value / 255.0
        return if (s <= 0.03928) s / 12.92 else ((s + 0.055) / 1.055).pow(2.4)
    }
    return 0.2126 * channel(Color.red(this)) +
        0.7152 * channel(Color.green(this)) +
        0.0722 * channel(Color.blue(this))
}

private fun contrastRatio(a: Double, b: Double): Double =
    (maxOf(a, b) + 0.05) / (minOf(a, b) + 0.05)

/**
 * 实心色块（按钮 / 徽章 / 选中态 chip）上的可读前景色。
 *
 * 单一白色无法覆盖所有情况：深蓝皮肤的强调色 `#4D9FFF` 上白字对比度仅约 2.7:1，
 * 而语义色（红/绿/橙/紫）亮度差异也很大。故按 WCAG 相对亮度在白与深墨之间取对比度更高的一侧。
 */
fun Int.onColor(): Int {
    val bg = wcagLuminance()
    val onWhite = contrastRatio(bg, 1.0)
    val onInk = contrastRatio(bg, INK_ON_LIGHT.wcagLuminance())
    return if (onWhite >= onInk) Color.WHITE else INK_ON_LIGHT
}
