package com.subei.ros2grindmaster.widget.common

import android.animation.ValueAnimator
import android.content.Context
import android.graphics.Canvas
import android.graphics.Paint
import android.graphics.Path
import android.graphics.RectF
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
 * 轻量柱状趋势图（工业风格自绘，无第三方依赖）
 *
 * 用于看板"作业面积趋势"：近 N 天作业面积柱状。
 * 绘制：水平网格 + 圆角柱（今日高亮）+ 底部日期标签 + 左轴刻度。
 * 配色跟随主题（默认 accentCyan）。
 */
class SbBarChartView @JvmOverloads constructor(
    context: Context, attrs: AttributeSet? = null, defStyleAttr: Int = 0
) : View(context, attrs, defStyleAttr) {

    private val gridPaint = Paint(Paint.ANTI_ALIAS_FLAG)
    private val barPaint = Paint(Paint.ANTI_ALIAS_FLAG)
    private val barDimPaint = Paint(Paint.ANTI_ALIAS_FLAG)
    private val labelPaint = Paint(Paint.ANTI_ALIAS_FLAG)
    private val axisPaint = Paint(Paint.ANTI_ALIAS_FLAG)

    private var labels: List<String> = emptyList()
    private var values: List<Float> = emptyList()
    private var barColor = ThemeManager.currentColors.accentCyan

    private val barRect = RectF()
    private val roundPath = Path()

    // ── 生长动画：0→1 柱体从底部长高 ──
    private var reveal = 1f
    private var revealAnim: ValueAnimator? = null

    init {
        gridPaint.style = Paint.Style.STROKE
        gridPaint.strokeWidth = dp(1f)

        barPaint.style = Paint.Style.FILL
        barDimPaint.style = Paint.Style.FILL

        labelPaint.textAlign = Paint.Align.CENTER
        labelPaint.textSize = sp(10f)

        axisPaint.textAlign = Paint.Align.RIGHT
        axisPaint.textSize = sp(9f)
    }

    fun setData(labels: List<String>, values: List<Float>, color: Int = ThemeManager.currentColors.accentCyan) {
        val dataChanged = this.values != values
        this.labels = labels
        this.values = values
        this.barColor = color
        if (dataChanged) startReveal() else invalidate()
    }

    /** 数据变化时柱体从底部长高（400ms 缓出）；仅换色（主题切换）不重播 */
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

    /** 数值轴上限（取 1/2/5 的整数倍） */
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
        val barW = (slot * 0.45f).coerceAtLeast(dp(4f))
        val corner = dp(3f)

        gridPaint.color = (ThemeManager.currentColors.textMuted and 0x00FFFFFF) or 0x33000000
        labelPaint.color = ThemeManager.currentColors.textSecondary
        axisPaint.color = ThemeManager.currentColors.textDim

        // ── 水平网格（3 条）+ 左轴刻度 ──
        for (i in 0..3) {
            val y = chartTop + chartH * i / 3f
            if (i == 0) continue
            canvas.drawLine(chartLeft, y, chartRight, y, gridPaint)
            val tick = maxY * (3 - i) / 3f
            canvas.drawText(formatAxis(tick), chartLeft - dp(6f), y + dp(3f), axisPaint)
        }
        canvas.drawText("0", chartLeft - dp(6f), chartBottom + dp(3f), axisPaint)

        // ── 柱体（今日=实色强调，历史=半透明） ──
        val solid = barColor
        val dim = (barColor and 0x00FFFFFF) or 0x66000000
        barPaint.color = solid
        barDimPaint.color = dim

        for (i in 0 until n) {
            val v = values[i].coerceIn(0f, maxY)
            val barH = (v / maxY) * chartH * reveal
            val cx = chartLeft + slot * i + slot / 2f
            barRect.set(cx - barW / 2f, chartBottom - barH, cx + barW / 2f, chartBottom)
            val paint = if (i == n - 1) barPaint else barDimPaint
            drawRoundedBar(canvas, barRect, corner, paint)
        }

        // ── 底部日期标签 ──
        for (i in 0 until n) {
            canvas.drawText(labels[i], chartLeft + slot * i + slot / 2f, h - dp(6f), labelPaint)
        }
    }

    private fun drawRoundedBar(canvas: Canvas, rect: RectF, corner: Float, paint: Paint) {
        if (rect.height() <= 0.1f) return
        // 小圆角工业风格柱体
        roundPath.reset()
        roundPath.addRoundRect(rect, corner, corner, Path.Direction.CW)
        canvas.drawPath(roundPath, paint)
    }

    private fun formatAxis(v: Float): String = Fmt.axisLabel(v)
}
