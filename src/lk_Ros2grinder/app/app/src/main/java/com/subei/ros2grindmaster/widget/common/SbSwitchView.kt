package com.subei.ros2grindmaster.widget.common

import android.animation.ArgbEvaluator
import android.animation.ValueAnimator
import android.content.Context
import android.graphics.Canvas
import android.graphics.Paint
import android.graphics.RectF
import android.util.AttributeSet
import android.view.View
import android.view.animation.DecelerateInterpolator
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.widget.dialog.common.resolveThemeColor

/**
 * 通用开关（自绘）—— 胶囊轨道 + 圆形滑块，开=强调色、关=描边色
 *
 * 替换 SwitchCompat 的原因：原生开关轨道只有 2dp 高、滑块是带描边的圆圈，
 * 在平板上偏小、与卡片里其它控件（圆角格、强调色）不成一套。这里：
 *   - 轨道 52×28dp 圆角胶囊，滑块 22dp 白色实心圆，尺寸与卡片控件同量级
 *   - 切换时滑块位移 + 轨道颜色渐变（180ms Decelerate），按下时滑块轻微放大
 *   - 颜色全部取自主题属性，深浅皮肤自动跟随；禁用态整体换弱化色
 *
 * 用法:
 *   val sw = SbSwitchView(ctx)
 *   sw.isChecked = true                     // 程序化赋值不触发回调
 *   sw.setOnCheckedChangeListener { on -> }  // 只在用户点击时回调
 *   sw.dimWhenDisabled = true                // 禁用时弱化（默认开）
 */
class SbSwitchView @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null
) : View(context, attrs) {

    private val trackWidth = dp(52f)
    private val trackHeight = dp(28f)
    private val thumbDiameter = dp(22f)
    private val thumbPadding = dp(3f)
    private val animDuration = 180L

    private val trackPaint = Paint(Paint.ANTI_ALIAS_FLAG)
    private val thumbPaint = Paint(Paint.ANTI_ALIAS_FLAG)
    private val trackRect = RectF()
    private val argb = ArgbEvaluator()

    private var colorOn = resolveThemeColor(context, R.attr.sb_accent_cyan)
    private var colorOff = resolveThemeColor(context, R.attr.sb_outline_variant)
    private var colorThumb = resolveThemeColor(context, R.attr.sb_on_overlay)
    private var colorDisabled = resolveThemeColor(context, R.attr.sb_text_disabled)

    /** 0 = 关，1 = 开；动画期间取中间值，位移与颜色都由它插值 */
    private var progress = 0f
    private var animator: ValueAnimator? = null

    /** 按下时滑块放大倍数（1.0 常态，1.12 按下） */
    private var pressScale = 1f

    private var checkedState = false
    private var changeListener: ((Boolean) -> Unit)? = null

    /** 禁用时是否弱化配色；不需要弱化（如作为纯展示）可置 false */
    var dimWhenDisabled = true

    var isChecked: Boolean
        get() = checkedState
        set(value) = setChecked(value, animate = false, notify = false)

    init {
        // 代码创建时默认自身可点；XML 里若显式写了 clickable="false"（整行代理点击，
        // 如系统设置项）则尊重之 —— super 构造函数已解析过 XML，此处不判断就会覆盖回去。
        val selfClickable = attrs?.let { declaredClickable(it) } ?: true
        isClickable = selfClickable
        isFocusable = selfClickable
        setOnClickListener {
            if (isEnabled) setChecked(!checkedState, animate = true, notify = true)
        }
    }

    /** XML 是否声明了可点击（未声明按可点处理） */
    private fun declaredClickable(attrs: AttributeSet): Boolean {
        val ta = context.obtainStyledAttributes(attrs, intArrayOf(android.R.attr.clickable))
        val clickable = if (ta.hasValue(0)) ta.getBoolean(0, true) else true
        ta.recycle()
        return clickable
    }

    /** 用户点击时回调（程序化赋值不触发） */
    fun setOnCheckedChangeListener(listener: ((Boolean) -> Unit)?) {
        changeListener = listener
    }

    /** 等价于 `isChecked = !isChecked`，供点击标签等外部入口调用 */
    fun toggle() {
        if (isEnabled) setChecked(!checkedState, animate = true, notify = true)
    }

    /** 重新解析主题配色 —— 对话框这类不重建、靠 ThemeManager 监听刷新的场景需手动调用 */
    fun refreshTheme() {
        colorOn = resolveThemeColor(context, R.attr.sb_accent_cyan)
        colorOff = resolveThemeColor(context, R.attr.sb_outline_variant)
        colorThumb = resolveThemeColor(context, R.attr.sb_on_overlay)
        colorDisabled = resolveThemeColor(context, R.attr.sb_text_disabled)
        invalidate()
    }

    private fun setChecked(value: Boolean, animate: Boolean, notify: Boolean) {
        if (checkedState == value) return
        checkedState = value
        val target = if (value) 1f else 0f
        animator?.cancel()
        if (animate && isAttachedToWindow) {
            animator = ValueAnimator.ofFloat(progress, target).apply {
                duration = animDuration
                interpolator = DecelerateInterpolator()
                addUpdateListener {
                    progress = it.animatedValue as Float
                    invalidate()
                }
                start()
            }
        } else {
            progress = target
            invalidate()
        }
        if (notify) changeListener?.invoke(value)
    }

    override fun setEnabled(enabled: Boolean) {
        if (isEnabled == enabled) return
        super.setEnabled(enabled)
        invalidate()
    }

    override fun drawableStateChanged() {
        super.drawableStateChanged()
        val target = if (isPressed) 1.12f else 1f
        if (pressScale == target) return
        ValueAnimator.ofFloat(pressScale, target).apply {
            duration = 120L
            addUpdateListener {
                pressScale = it.animatedValue as Float
                invalidate()
            }
            start()
        }
    }

    override fun onMeasure(widthMeasureSpec: Int, heightMeasureSpec: Int) {
        // 宽度固定（开关不该被拉长），空间不足时让位给容器
        val available = MeasureSpec.getSize(widthMeasureSpec)
        val want = trackWidth.toInt()
        setMeasuredDimension(if (available > 0) minOf(want, available) else want, trackHeight.toInt())
    }

    override fun onDetachedFromWindow() {
        animator?.cancel()
        animator = null
        super.onDetachedFromWindow()
    }

    override fun onDraw(canvas: Canvas) {
        val w = width.toFloat()
        val h = height.toFloat()
        val radius = h / 2f
        trackRect.set(0f, 0f, w, h)

        val trackColor = when {
            !isEnabled && dimWhenDisabled -> colorDisabled
            else -> argb.evaluate(progress, colorOff, colorOn) as Int
        }
        trackPaint.color = trackColor
        canvas.drawRoundRect(trackRect, radius, radius, trackPaint)

        val thumbRadius = thumbDiameter / 2f * pressScale
        val inset = thumbPadding + (thumbDiameter * (pressScale - 1f)) / 2f
        val startX = inset + thumbDiameter / 2f
        val endX = w - inset - thumbDiameter / 2f
        val cx = startX + (endX - startX) * progress
        val cy = h / 2f

        thumbPaint.color = if (!isEnabled && dimWhenDisabled) colorDisabled else colorThumb
        canvas.drawCircle(cx, cy, thumbRadius, thumbPaint)
    }

    private fun dp(value: Float): Int = (value * resources.displayMetrics.density).toInt()
}
