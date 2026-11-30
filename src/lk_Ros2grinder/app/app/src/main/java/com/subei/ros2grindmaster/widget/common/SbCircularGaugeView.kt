package com.subei.ros2grindmaster.widget.common

import android.animation.ValueAnimator
import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.graphics.RectF
import android.graphics.SweepGradient
import android.util.AttributeSet
import android.view.View
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.config.Config
import com.subei.ros2grindmaster.utils.Fmt
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import kotlin.math.cos
import kotlin.math.min
import kotlin.math.sin

/**
 * 半圆弧仪表盘控件
 *
 * 从 135° 到 405°（270° 弧度范围）绘制进度弧线，
 * 支持数值进出场动画（OvershootInterpolator），
 * 弧线端点带实色圆点指示（无发光效果）。
 *
 * 配色跟随 ThemeManager.currentColors.accentColor 动态切换。
 */
class SbCircularGaugeView @JvmOverloads constructor(
    context: Context, attrs: AttributeSet? = null, defStyleAttr: Int = 0
) : View(context, attrs, defStyleAttr) {

    // —— 画笔对象 ——
    private val bgArcPaint = Paint(Paint.ANTI_ALIAS_FLAG)   // 背景弧线（半透明底色）
    private val fgArcPaint = Paint(Paint.ANTI_ALIAS_FLAG)   // 前景弧线（渐变进度）
    private val capPaint = Paint(Paint.ANTI_ALIAS_FLAG)     // 弧线端点圆点
    private val valuePaint = Paint(Paint.ANTI_ALIAS_FLAG)   // 数值文字
    private val labelPaint = Paint(Paint.ANTI_ALIAS_FLAG)   // 单位文字

    // —— 布局尺寸 ——
    private var centerX = 0f
    private var centerY = 0f
    private var radius = 0f          // 仪表盘半径
    private var strokeWidth = 0f     // 弧线宽度

    // —— 数据 ——
    var maxValue: Float = 100f
    var currentValue: Float = 0f
        set(value) {
            val clamped = value.coerceIn(0f, maxValue)
            if (field != clamped) {
                animateValue(field, clamped)
            }
            field = clamped
        }
    var gaugeLabel: String = ""
    var gaugeUnit: String = ""
    var valueColor: Int = ThemeManager.currentColors.accentColor

    /** 渐变起止色（布局 cgv_gradient_start/end 指定；0 表示未指定，回退主题强调色） */
    private var gradientStartColor: Int = 0
    private var gradientEndColor: Int = 0

    private var animatedValue: Float = 0f  // 动画插值后的当前显示值
    private var sweepAngle: Float = 0f     // 弧线扫过的角度

    private val rectF = RectF()

    /** 缓存 SweepGradient，避免 onDraw 每帧创建 */
    private var cachedGradient: SweepGradient? = null
    /** 上次创建渐变时使用的 accentColor，用于脏检测 */
    private var cachedGradientAccent: Int = 0

    init {
        bgArcPaint.style = Paint.Style.STROKE
        bgArcPaint.strokeCap = Paint.Cap.ROUND

        fgArcPaint.style = Paint.Style.STROKE
        fgArcPaint.strokeCap = Paint.Cap.ROUND

        capPaint.style = Paint.Style.FILL

        valuePaint.style = Paint.Style.FILL
        valuePaint.textAlign = Paint.Align.CENTER
        valuePaint.isFakeBoldText = true

        labelPaint.style = Paint.Style.FILL
        labelPaint.textAlign = Paint.Align.CENTER

        // ── 读取布局中 cgv_* 属性 ──
        if (attrs != null) {
            val a = context.obtainStyledAttributes(attrs, R.styleable.SbCircularGaugeView)
            maxValue = a.getFloat(R.styleable.SbCircularGaugeView_cgv_max, maxValue)
            gaugeUnit = a.getString(R.styleable.SbCircularGaugeView_cgv_unit) ?: ""
            gradientStartColor = a.getColor(R.styleable.SbCircularGaugeView_cgv_gradient_start, 0)
            gradientEndColor = a.getColor(R.styleable.SbCircularGaugeView_cgv_gradient_end, 0)
            a.recycle()
        }
    }

    override fun onSizeChanged(w: Int, h: Int, oldw: Int, oldh: Int) {
        super.onSizeChanged(w, h, oldw, oldh)
        centerX = w / 2f
        centerY = h / 2f
        radius = minOf(w, h) / 2f * 0.75f
        strokeWidth = radius * 0.22f

        bgArcPaint.strokeWidth = strokeWidth
        fgArcPaint.strokeWidth = strokeWidth

        val padding = strokeWidth / 2f + 10f
        rectF.set(
            centerX - radius + padding,
            centerY - radius + padding,
            centerX + radius - padding,
            centerY + radius - padding
        )
    }

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)

        val ac = ThemeManager.currentColors.accentColor
        val acR = Color.red(ac); val acG = Color.green(ac); val acB = Color.blue(ac)

        // —— 背景弧线（半透明） ——
        bgArcPaint.color = Color.argb(20, acR, acG, acB)
        canvas.drawArc(rectF, 135f, 270f, false, bgArcPaint)

        // —— 进度比例 ——
        val progress = (animatedValue / maxValue).coerceIn(0f, 1f)
        sweepAngle = 270f * progress

        if (sweepAngle > 0f) {
            val startAngle = 135f
            val endAngle = startAngle + sweepAngle

            // 渐变起止色：优先布局指定，否则回退主题强调色
            val g0 = if (gradientStartColor != 0) gradientStartColor else ac
            val g1 = if (gradientEndColor != 0) gradientEndColor else ac

            // 只有主题色变化时才重建 SweepGradient，否则复用上次对象
            if (cachedGradient == null || g0 != cachedGradientAccent) {
                val arcColors = intArrayOf(g0, g1)
                cachedGradient = SweepGradient(
                    centerX, centerY,
                    arcColors,
                    floatArrayOf(startAngle / 360f, endAngle / 360f)
                )
                cachedGradientAccent = g0
            }
            fgArcPaint.shader = cachedGradient

            // —— 前景进度弧线 ——
            canvas.drawArc(rectF, startAngle, sweepAngle, false, fgArcPaint)

            // —— 弧线端点圆点（实色，无发光效果） ——
            val capAngle = Math.toRadians((startAngle + sweepAngle).toDouble())
            val capX = centerX + (radius - strokeWidth / 3f) * cos(capAngle).toFloat()
            val capY = centerY + (radius - strokeWidth / 3f) * sin(capAngle).toFloat()
            capPaint.color = g1
            canvas.drawCircle(capX, capY, strokeWidth * 0.35f, capPaint)
        }

        // —— 数值文字 ——
        val textSize = radius * 0.35f
        valuePaint.textSize = textSize
        valuePaint.color = valueColor
        canvas.drawText(
            Fmt.n0(animatedValue),
            centerX, centerY + textSize * 0.35f,
            valuePaint
        )

        // —— 单位文字 ——
        if (gaugeUnit.isNotEmpty()) {
            val tm = ThemeManager.currentColors.textMuted
            labelPaint.textSize = textSize * 0.35f
            labelPaint.color = tm
            canvas.drawText(gaugeUnit, centerX, centerY + textSize * 0.35f + textSize * 0.45f, labelPaint)
        }
    }

    /**
     * 数值进出动画
     * 从当前值动画过渡到目标值，使用 OvershootInterpolator 产生轻微过冲效果
     *
     * 复用同一个 ValueAnimator：数值约 2Hz 刷新、动画时长 400ms，原实现每次
     * new 一个动画且不取消旧的，值连续变化时会叠着跑多个动画（每帧互相覆盖
     * animatedValue、产生抖动，并制造垃圾）。
     */
    private val valueAnimator = ValueAnimator().apply {
        duration = Config.GAUGE_ANIM_MS
        interpolator = android.view.animation.OvershootInterpolator()
        addUpdateListener { anim ->
            // 显式限定外层字段：apply 块内 ValueAnimator.animatedValue 会遮蔽同名属性
            this@SbCircularGaugeView.animatedValue = anim.animatedValue as Float
            invalidate()
        }
    }

    private fun animateValue(from: Float, to: Float) {
        valueAnimator.cancel()
        valueAnimator.setFloatValues(from, to)
        valueAnimator.start()
    }

    /** 无动画直接设置值 */
    fun setValueImmediate(value: Float) {
        valueAnimator.cancel()
        animatedValue = value.coerceIn(0f, maxValue)
        currentValue = value
        invalidate()
    }
}
