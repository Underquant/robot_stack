package com.subei.ros2grindmaster.widget.common

import android.content.Context
import android.content.res.ColorStateList
import android.util.AttributeSet
import android.util.TypedValue
import com.google.android.material.card.MaterialCardView
import com.subei.ros2grindmaster.R

/**
 * 语义化盒子（卡片）—— 替代 `<MaterialCardView style="@style/Widget.SB.Card.L1">`
 *
 * 解决的问题：原写法每个卡片都要重复 `style="@style/Widget.SB.Card.L1"`，
 * 全文 126+ 次。SbBox 用 `app:boxLevel` enum 让 IDE 自动补全、杜绝拼写错，
 * 并把"卡片/容器/浮层"语义显式化（flat/compact/raised/L1/L2/L3）。
 *
 * 用法（推荐）：
 * ```
 * <com.subei.ros2grindmaster.widget.common.SbBox
 *     android:layout_width="match_parent"
 *     android:layout_height="wrap_content"
 *     app:boxLevel="L1"
 *     app:boxInteractive="true">
 *     ...
 * </com.subei.ros2grindmaster.widget.common.SbBox>
 * ```
 *
 * 与旧 `MaterialCardView style="@style/...Card.L1"` 写法**并存**，
 * 旧调用 126+ 处无需改动，新页面建议用 SbBox。
 */
open class SbBox @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null,
    defStyleAttr: Int = 0
) : MaterialCardView(context, attrs, defStyleAttr) {

    enum class Level(val styleRes: Int) {
        FLAT(R.style.Widget_SB_Card),
        COMPACT(R.style.Widget_SB_Card_Compact),
        RAISED(R.style.Widget_SB_Card_Raised),
        L1(R.style.Widget_SB_Card_L1),
        L2(R.style.Widget_SB_Card_L2),
        L3(R.style.Widget_SB_Card_L3)
    }

    init {
        val ta = context.obtainStyledAttributes(attrs, R.styleable.SbBox)
        try {
            // 1) 读 boxLevel → 应用对应 style
            val levelIdx = ta.getInt(R.styleable.SbBox_boxLevel, Level.L1.ordinal)
            val level = Level.values().getOrNull(levelIdx) ?: Level.L1
            applyLevelStyle(level)

            // 2) 读 boxInteractive → 加 ripple
            val interactive = ta.getBoolean(R.styleable.SbBox_boxInteractive, false)
            if (interactive) {
                isClickable = true
                isFocusable = true
                val tv = TypedValue()
                if (context.theme.resolveAttribute(R.attr.sb_accent_cyan_alpha, tv, true)) {
                    rippleColor = ColorStateList.valueOf(tv.data)
                }
            }
        } finally {
            ta.recycle()
        }
    }

    /**
     * 从 style res 读 cardBackgroundColor / cardCornerRadius / cardElevation /
     * strokeColor / strokeWidth 并应用到当前 view
     */
    @android.annotation.SuppressLint("ResourceType")
    private fun applyLevelStyle(level: Level) {
        val matAttrs = intArrayOf(
            com.google.android.material.R.attr.cardBackgroundColor,
            com.google.android.material.R.attr.cardCornerRadius,
            com.google.android.material.R.attr.cardElevation,
            com.google.android.material.R.attr.strokeColor,
            com.google.android.material.R.attr.strokeWidth
        )
        val ta = context.obtainStyledAttributes(level.styleRes, matAttrs)
        try {
            ta.getColor(0, cardBackgroundColor?.defaultColor ?: 0)
                .also { if (it != 0) setCardBackgroundColor(it) }
            ta.getDimension(1, -1f).takeIf { it >= 0 }?.let { radius = it }
            ta.getDimension(2, -1f).takeIf { it >= 0 }?.let { cardElevation = it }
            ta.getColor(3, 0).takeIf { it != 0 }?.let { setStrokeColor(it) }
            ta.getDimension(4, -1f).takeIf { it >= 0 }?.let { strokeWidth = it.toInt() }
        } finally {
            ta.recycle()
        }
    }
}
