package com.subei.ros2grindmaster.widget.common

import android.animation.ValueAnimator
import android.content.Context
import android.graphics.Color
import android.util.AttributeSet
import android.util.TypedValue
import android.view.Gravity
import android.view.View
import android.widget.FrameLayout
import android.widget.LinearLayout
import android.widget.TextView
import androidx.annotation.ColorInt
import androidx.core.content.res.use
import androidx.core.view.isVisible
import com.subei.ros2grindmaster.R
import android.view.animation.OvershootInterpolator

/**
 * 分段控制器（Segmented Control）
 *
 * 2~5 个分段，单选。选中段有滑动指示器 + 颜色变化，切换时 220ms 弹性动画。
 *
 * 用法:
 * ```
 * val sc: SbSegmentedControl = findViewById(R.id.sc)
 * sc.setSegments(listOf("深色", "浅色")) { idx -> themeManager.setDark(idx == 0) }
 * sc.setSelectedIndex(0)
 * ```
 *
 * 也支持 XML 静态声明（在子 View 写若干 TextView，运行时识别为 segments）
 */
class SbSegmentedControl @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null,
    defStyleAttr: Int = 0
) : FrameLayout(context, attrs, defStyleAttr) {

    private val labelsContainer = LinearLayout(context).apply {
        orientation = LinearLayout.HORIZONTAL
        layoutParams = LayoutParams(LayoutParams.MATCH_PARENT, LayoutParams.MATCH_PARENT)
    }

    private val thumb = View(context).apply {
        background = resources.getDrawable(R.drawable.bg_segment_thumb, context.theme)
        visibility = View.INVISIBLE  // 等 layout 完成后再显示
    }

    private val segments = mutableListOf<TextView>()
    private var selectedIndex = -1
    private var onSelected: ((Int) -> Unit)? = null

    @ColorInt private var selectedTextColor: Int = Color.WHITE
    @ColorInt private var unselectedTextColor: Int = 0xFF6B7280.toInt()
    @ColorInt private var thumbColor: Int = 0xFF00A8E8.toInt()
    private var textSizePx: Float = 14 * resources.displayMetrics.density

    private val density = resources.displayMetrics.density
    private val thumbMargin = 2 * density  // 指示器与轨道边缘间距

    init {
        addView(thumb)
        addView(labelsContainer)

        // 读取自定义属性
        context.obtainStyledAttributes(attrs, R.styleable.SbSegmentedControl).use { ta ->
            textSizePx = ta.getDimension(R.styleable.SbSegmentedControl_scTextSize, textSizePx)
            selectedTextColor = ta.getColor(R.styleable.SbSegmentedControl_scSelectedColor, selectedTextColor)
            unselectedTextColor = ta.getColor(R.styleable.SbSegmentedControl_scUnselectedColor, unselectedTextColor)
            thumbColor = ta.getColor(R.styleable.SbSegmentedControl_scThumbColor, thumbColor)
        }

        // 解析主题色（如果用户没显式设）
        selectedTextColor = resolveThemeColor(R.attr.sb_text_on_primary, selectedTextColor)
        unselectedTextColor = resolveThemeColor(R.attr.sb_text_secondary, unselectedTextColor)
        thumbColor = resolveThemeColor(R.attr.sb_accent_cyan, thumbColor)

        // 轨道背景
        setBackgroundResource(R.drawable.bg_segment_track)

        setPadding(
            (thumbMargin).toInt(),
            (thumbMargin).toInt(),
            (thumbMargin).toInt(),
            (thumbMargin).toInt()
        )
    }

    /**
     * 设置分段文本列表（会清空旧的）
     * @param items 分段文本（2~5 项）
     * @param onSelected 选中回调
     */
    fun setSegments(items: List<String>, onSelected: (Int) -> Unit = {}) {
        this.onSelected = onSelected
        segments.clear()
        labelsContainer.removeAllViews()

        items.forEachIndexed { i, text ->
            val tv = TextView(context).apply {
                this.text = text
                gravity = Gravity.CENTER
                setTextSize(TypedValue.COMPLEX_UNIT_PX, textSizePx)
                setTextColor(unselectedTextColor)
                background = resources.getDrawable(R.drawable.bg_segment_unselected, context.theme)
                isClickable = true
                isFocusable = true
                layoutParams = LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.MATCH_PARENT, 1f).apply {
                    setMargins(2, 0, 2, 0)
                }
                setOnClickListener {
                    setSelectedIndex(i, animate = true)
                    onSelected(i)
                }
            }
            segments.add(tv)
            labelsContainer.addView(tv)
        }
        // 默认选中 0
        if (items.isNotEmpty() && selectedIndex < 0) {
            setSelectedIndex(0, animate = false)
        }
    }

    /**
     * 设置当前选中段
     * @param index 段索引
     * @param animate 是否带滑动动画
     */
    fun setSelectedIndex(index: Int, animate: Boolean = true) {
        if (index < 0 || index >= segments.size) return
        val prev = selectedIndex
        selectedIndex = index

        // 文字色切换
        segments.forEachIndexed { i, tv ->
            tv.setTextColor(if (i == index) selectedTextColor else unselectedTextColor)
        }

        // thumb 滑动
        post {
            val w = width
            if (w == 0 || segments.isEmpty()) return@post
            val segW = w / segments.size
            val targetX = (index * segW).toFloat()

            if (prev < 0 || !animate) {
                thumb.translationX = targetX
                thumb.visibility = View.VISIBLE
            } else {
                thumb.visibility = View.VISIBLE
                ValueAnimator.ofFloat(thumb.translationX, targetX).apply {
                    duration = 220
                    interpolator = OvershootInterpolator(0.8f)
                    addUpdateListener {
                        thumb.translationX = it.animatedValue as Float
                    }
                    start()
                }
            }
        }
    }

    fun getSelectedIndex(): Int = selectedIndex

    override fun onSizeChanged(w: Int, h: Int, oldw: Int, oldh: Int) {
        super.onSizeChanged(w, h, oldw, oldh)
        if (w == 0 || segments.isEmpty()) return
        val segW = w / segments.size
        val thumbW = segW - 2 * thumbMargin.toInt() * 2
        thumb.layoutParams = LayoutParams(thumbW, h - 2 * thumbMargin.toInt()).apply {
            leftMargin = (thumbMargin).toInt() + selectedIndex * segW
            topMargin = (thumbMargin).toInt()
        }
        // 直接定位（不走 translationX）
        if (selectedIndex >= 0) {
            thumb.translationX = (selectedIndex * segW).toFloat()
        }
    }

    @ColorInt
    private fun resolveThemeColor(@androidx.annotation.AttrRes attr: Int, @ColorInt fallback: Int): Int {
        val tv = TypedValue()
        return if (context.theme.resolveAttribute(attr, tv, true)) tv.data else fallback
    }
}
