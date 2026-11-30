package com.subei.ros2grindmaster.widget.util

import android.content.res.ColorStateList
import android.graphics.Color
import android.graphics.drawable.GradientDrawable
import android.graphics.drawable.RippleDrawable

/**
 * Drawable 工厂 — 收敛列表/对话框/类型按钮中反复手写的
 * GradientDrawable（圆角矩形/椭圆）与 RippleDrawable（bg + mask）样板。
 *
 * 半径/线宽均为 px，调用方用 [dp] 转换：
 * ```
 * btn.background = rippleRoundBackground(color, dp(8f))
 * ```
 */

/** 圆角矩形填充 drawable；[strokeColor] 非空且 [strokeWidthPx] > 0 时带描边 */
fun roundedRectDrawable(
    fillColor: Int,
    radiusPx: Float,
    strokeColor: Int? = null,
    strokeWidthPx: Int = 0
): GradientDrawable = GradientDrawable().apply {
    shape = GradientDrawable.RECTANGLE
    cornerRadius = radiusPx
    setColor(fillColor)
    if (strokeColor != null && strokeWidthPx > 0) {
        setStroke(strokeWidthPx, strokeColor)
    }
}

/** 椭圆（圆形）填充 drawable */
fun ovalDrawable(fillColor: Int): GradientDrawable = GradientDrawable().apply {
    shape = GradientDrawable.OVAL
    setColor(fillColor)
}

/**
 * 带水波纹的圆角实心按钮背景：填充色 + 同形状白色 mask。
 * @param rippleColor 波纹颜色，默认白色 60/255 透明
 */
fun rippleRoundBackground(
    fillColor: Int,
    radiusPx: Float,
    rippleColor: Int = Color.argb(60, 255, 255, 255)
): RippleDrawable = RippleDrawable(
    ColorStateList.valueOf(rippleColor),
    roundedRectDrawable(fillColor, radiusPx),
    roundedRectDrawable(Color.WHITE, radiusPx)
)

/**
 * 可选类型 chip 的底色：
 * - 选中：实心填充 [color]
 * - 未选中：透明底 + [color] 40% 透明度描边
 *
 * 配合 [chipRippleColor] 包一层 RippleDrawable 即可得到可点选类型按钮。
 */
fun chipBackground(
    color: Int,
    selected: Boolean,
    radiusPx: Float,
    strokeWidthPx: Int
): GradientDrawable = GradientDrawable().apply {
    shape = GradientDrawable.RECTANGLE
    cornerRadius = radiusPx
    if (selected) {
        setColor(color)
    } else {
        setColor(Color.TRANSPARENT)
        setStroke(strokeWidthPx, color.withAlphaFraction(0.4f))
    }
}

/** 类型 chip 的水波纹颜色：[color] 的 30/255 透明版 */
fun chipRippleColor(color: Int): Int =
    Color.argb(30, Color.red(color), Color.green(color), Color.blue(color))

/**
 * 可点选类型 chip 的完整背景（含水波纹）：
 * - 选中：实心 [color]；未选中：透明底 + 40% 透明度描边
 *
 * 用于区域/路标类型选择按钮组。
 */
fun chipRippleBackground(
    color: Int,
    selected: Boolean,
    radiusPx: Float,
    strokeWidthPx: Int
): RippleDrawable = RippleDrawable(
    ColorStateList.valueOf(chipRippleColor(color)),
    chipBackground(color, selected, radiusPx, strokeWidthPx),
    roundedRectDrawable(Color.WHITE, radiusPx)
)
