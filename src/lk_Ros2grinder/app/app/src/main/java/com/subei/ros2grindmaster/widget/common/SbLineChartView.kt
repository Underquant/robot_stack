package com.subei.ros2grindmaster.widget.common

import android.animation.ValueAnimator
import android.content.Context
import android.graphics.Canvas
import android.graphics.LinearGradient
import android.graphics.Paint
import android.graphics.Path
import android.graphics.Shader
import android.util.AttributeSet
import android.view.View
import android.view.animation.DecelerateInterpolator
import com.subei.ros2grindmaster.utils.Fmt
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.util.dp
import com.subei.ros2grindmaster.widget.util.sp
import kotlin.math.log10
import kotlin.math.pow

/**
 * 轻量折线趋势图（工业风格自绘，无第三方依赖）
 *
 * 用于看板"开机统计"：近 N 天开机时长折线。
 * 绘制：水平网格 + 渐变填充折线 + 数据点 + 底部日期标签 + 左轴刻度。
 * 配色跟随主题（默认 accentCyan）。
 */
class SbLineChartView @JvmOverloads constructor(
    context: Context, attrs: AttributeSet? = null, defStyleAttr: Int = 0
) : View(context, attrs, defStyleAttr) {

    private val gridPaint = Paint(Paint.ANTI_ALIAS_FLAG)
    private val linePaint = Paint(Paint.ANTI_ALIAS_FLAG)
    private val fillPaint = Paint(Paint.ANTI_ALIAS_FLAG)
    private val pointPaint = Paint(Paint.ANTI_ALIAS_FLAG)
    private val labelPaint = Paint(Paint.ANTI_ALIAS_FLAG)
    private val axisPaint = Paint(Paint.ANTI_ALIAS_FLAG)

    private var labels: List<String> = emptyList()
    private var values: List<Float> = emptyList()
    private var lineColor = ThemeManager.currentColors.accentCyan

    private val path = Path()

    // ── 描画动画：0→1 从左到右揭示折线 ──
    private var reveal = 1f
    private var revealAnim: ValueAnimator? = null

    init {
        gridPaint.style = Paint.Style.STROKE
        gridPaint.strokeWidth = dp(1f)

        linePaint.style = Paint.Style.STROKE
        linePaint.strokeWidth = dp(3f)
        linePaint.strokeCap = Paint.Cap.ROUND
        linePaint.strokeJoin = Paint.Join.ROUND

        fillPaint.style = Paint.Style.FILL

        pointPaint.style = Paint.Style.FILL

        labelPaint.textAlign = Paint.Align.CENTER
        labelPaint.textSize = sp(10f)

        axisPaint.textAlign = Paint.Align.RIGHT
        axisPaint.textSize = sp(9f)
    }

    fun setData(labels: List<String>, values: List<Float>, color: Int = ThemeManager.currentColors.accentCyan) {
        val dataChanged = this.values != values
        this.labels = labels
        this.values = values
        this.lineColor = color
        if (dataChanged) startReveal() else invalidate()
    }

    /** 数据变化时从左到右描画折线（400ms 缓出）；仅换色（主题切换）不重播 */
    private fun startReveal() {
        if (values.isEmpty()) {
            reveal = 1f
            invalidate()
            return
        }
        revealAnim?.cancel()
        reveal = 0f
        revealAnim = ValueAnimator.ofFloat(0f, 1f).apply {
            duration = 260
            interpolator = DecelerateInterpolator()
            addUpdateListener {
                reveal = it.animatedValue as Float
                invalidate()
            }
            start()
        }
    }

    /** 数值轴上限（取 1/2/5 的整数倍，避免小数刻度） */
    private fun niceMax(maxVal: Float): Float {
        if (maxVal <= 0f) return 1f
        val mag = 10f.pow(log10(maxVal.toDouble()).toInt().toFloat())
        val norm = maxVal / mag
        val nice = when {
            norm <= 1f -> 1f
            norm <= 2f -> 2f
            norm <= 5f -> 5f
            else -> 10f
        }
        return nice * mag
    }

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        if (values.isEmpty()) {
            // 空数据占位
            labelPaint.color = ThemeManager.currentColors.textDim
            labelPaint.textSize = sp(12f)
            canvas.drawText("暂无数据", width / 2f, height / 2f - dp(6f), labelPaint)
            return
        }

        val w = width.toFloat()
        val h = height.toFloat()
        val chartLeft = dp(34f)
        val chartRight = w - dp(6f)
        val chartTop = dp(8f)
        val chartBottom = h - dp(20f)
        val chartW = chartRight - chartLeft
        val chartH = chartBottom - chartTop

        val maxY = niceMax(values.maxOrNull() ?: 1f)
        val n = values.size
        if (n == 0) return
        val slot = chartW / n

        val gridColor = ThemeManager.currentColors.textMuted
        gridPaint.color = (gridColor and 0x00FFFFFF) or 0x33000000
        labelPaint.color = ThemeManager.currentColors.textSecondary
        axisPaint.color = ThemeManager.currentColors.textDim

        // ── 水平网格（3 条）+ 左轴刻度 ──
        axisPaint.textSize = sp(9f)
        for (i in 0..3) {
            val y = chartTop + chartH * i / 3f
            if (i == 0) continue
            canvas.drawLine(chartLeft, y, chartRight, y, gridPaint)
            val tick = maxY * (3 - i) / 3f
            canvas.drawText(formatAxis(tick), chartLeft - dp(6f), y + dp(3f), axisPaint)
        }
        // 底部 0 刻度
        canvas.drawText("0", chartLeft - dp(6f), chartBottom + dp(3f), axisPaint)

        // ── 折线 + 渐变填充（裁剪到 reveal 进度：左→右描画）──
        val x = { i: Int -> chartLeft + slot * i + slot / 2f }
        val y = { v: Float -> chartBottom - (v.coerceIn(0f, maxY) / maxY) * chartH }

        canvas.save()
        canvas.clipRect(0f, 0f, chartLeft + chartW * reveal + dp(6f), h)

        linePaint.color = lineColor
        pointPaint.color = lineColor
        fillPaint.shader = buildFillShader(lineColor, chartTop, chartBottom)
        path.reset()
        path.moveTo(x(0), y(values[0]))
        for (i in 1 until n) path.lineTo(x(i), y(values[i]))
        // 闭合到底部做渐变填充
        path.lineTo(x(n - 1), chartBottom)
        path.lineTo(x(0), chartBottom)
        path.close()
        canvas.drawPath(path, fillPaint)

        val linePath = Path()
        linePath.moveTo(x(0), y(values[0]))
        for (i in 1 until n) linePath.lineTo(x(i), y(values[i]))
        canvas.drawPath(linePath, linePaint)

        // ── 数据点（最后一点用白色描边强调今日） ──
        val pointR = dp(3.5f)
        for (i in 0 until n) {
            canvas.drawCircle(x(i), y(values[i]), pointR, pointPaint)
        }
        if (n > 0) {
            val last = Path()
            last.addCircle(x(n - 1), y(values[n - 1]), pointR + dp(2f), Path.Direction.CW)
            linePaint.strokeWidth = dp(2f)
            linePaint.color = ThemeManager.currentColors.cardBg
            canvas.drawPath(last, linePaint)
            linePaint.strokeWidth = dp(3f)
        }

        // ── 底部日期标签 ──
        labelPaint.textSize = sp(10f)
        for (i in 0 until n) {
            canvas.drawText(labels[i], x(i), h - dp(6f), labelPaint)
        }
        canvas.restore()
    }

    private fun buildFillShader(color: Int, top: Float, bottom: Float): Shader {
        val c1 = (color and 0x00FFFFFF) or 0x50000000  // 线上 50% 透明
        val c2 = (color and 0x00FFFFFF) or 0x08000000  // 线下 5% 透明
        return LinearGradient(0f, top, 0f, bottom, c1, c2, Shader.TileMode.CLAMP)
    }

    private fun formatAxis(v: Float): String = Fmt.axisLabel(v)
}
