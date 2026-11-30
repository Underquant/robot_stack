package com.subei.ros2grindmaster.widget.custom

import android.content.Context
import android.graphics.Canvas
import android.graphics.DashPathEffect
import android.graphics.Paint
import android.graphics.RectF
import android.util.AttributeSet
import android.view.View
import com.subei.ros2grindmaster.widget.manager.ThemeColors
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.util.dp

/**
 * 路径方案缩略预览（自动页路径方案选择对话框）
 *
 * 根据前端方案编号 1~24 绘制扫描路径示意（对齐后端 grinder_utils.py variant 0~23）：
 *   弓字 1~8（variant = N % 8）：
 *     扫描方向：N∈{1,2,3,8} 横向扫描，N∈{4,5,6,7} 纵向扫描（variant%8 < 4 为横向）
 *     起点角：start_idx = variant%4 → 0左下 1右下 2右上 3左上
 *     图形：区域圆角框 + 虚线扫描线 + 起点圆点 + 首段方向箭头
 *   螺旋 9~12（外圈→内圈，variant=N-1，起点角 = variant%4）
 *   螺旋 13~16（内圈→外圈，variant=N-1，终点角 = variant%4）
 *     图形：同心矩形环 + 起点/终点圆点 + 绕行方向箭头
 *   错位交错光栅 17~24（variant=N-1，N≤20 横向 / N>20 纵向，起点角 = (N-17)%4）：
 *     图形：密集虚线扫描线（行距减半示意 50% 重叠），奇数行横向错开
 *   颜色跟随当前主题，主题切换后自动重绘。
 */
class RobotVariantPreviewView @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null,
    defStyleAttr: Int = 0
) : View(context, attrs, defStyleAttr) {

    /** 前端路径方案编号 1~24 */
    var variant: Int = 1
        set(value) {
            field = value.coerceIn(1, 24)
            invalidate()
        }

    private val borderPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = dp(1.2f)
    }
    private val linePaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = dp(1f)
    }
    private val arrowPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = dp(1.8f)
        strokeCap = Paint.Cap.ROUND
    }
    private val dotPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.FILL
    }
    private val dotRingPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = dp(1f)
    }

    /** 角落坐标：0左下 1右下 2右上 3左上 */
    private fun cornerPoint(corner: Int, r: RectF): Pair<Float, Float> = when (corner) {
        0 -> r.left to r.bottom
        1 -> r.right to r.bottom
        2 -> r.right to r.top
        else -> r.left to r.top
    }

    /** 从角点编号 + 扫描方向计算起点坐标 */
    private fun startPoint(corner: Int, region: RectF): Pair<Float, Float> {
        val x = if (corner == 1 || corner == 2) region.right else region.left
        val y = if (corner == 2 || corner == 3) region.top else region.bottom
        return x to y
    }

    /** 从起点沿扫描方向画首段箭头 */
    private fun drawStartArrow(
        canvas: Canvas, horizontal: Boolean,
        startX: Float, startY: Float, region: RectF
    ) {
        val arrowLen = if (horizontal) region.width() * 0.40f else region.height() * 0.40f
        val endX = if (horizontal) startX + if (startX == region.left) arrowLen else -arrowLen else startX
        val endY = if (horizontal) startY else startY + if (startY == region.top) arrowLen else -arrowLen
        drawArrow(canvas, startX, startY, endX, endY)
    }

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        val colors = ThemeManager.currentColors
        val w = width.toFloat()
        val h = height.toFloat()
        if (w <= 0f || h <= 0f) return

        val region = RectF(dp(6f), dp(6f), w - dp(6f), h - dp(6f))
        val radius = dp(3f)

        // 区域边框
        borderPaint.color = colors.textDim
        canvas.drawRoundRect(region, radius, radius, borderPaint)

        if (variant in 9..16) {
            drawSpiral(canvas, colors, region)
            return
        }

        if (variant in 17..24) {
            drawStagger(canvas, colors, region)
            return
        }

        // ── 弓字形（1~8） ──
        // 扫描方向：variant%8 < 4 → 横向，否则纵向
        val horizontal = (variant % 8) < 4

        // 起点角：start_idx = variant%4（0左下 1右下 2右上 3左上）
        val startIdx = (variant % 8) % 4
        val (startX, startY) = startPoint(startIdx, region)

        // 虚线扫描线（等距分隔）
        linePaint.color = colors.accentCyan
        linePaint.alpha = 190
        linePaint.pathEffect = DashPathEffect(floatArrayOf(dp(2.5f), dp(2f)), 0f)
        val lines = 5
        if (horizontal) {
            for (i in 1..lines) {
                val y = region.top + region.height() * i / (lines + 1)
                canvas.drawLine(region.left, y, region.right, y, linePaint)
            }
        } else {
            for (i in 1..lines) {
                val x = region.left + region.width() * i / (lines + 1)
                canvas.drawLine(x, region.top, x, region.bottom, linePaint)
            }
        }
        linePaint.pathEffect = null
        linePaint.alpha = 255

        // 首段方向箭头（从起点角向扫描方向延伸）
        arrowPaint.color = colors.accentCyan
        drawStartArrow(canvas, horizontal, startX, startY, region)

        // 起点圆点（带底色描边，增强与扫描线区分）
        drawDot(canvas, colors, startX, startY)
    }

    /** 错位交错光栅（17~24）：密集虚线扫描线（行距减半示意 50% 重叠）+ 奇数行错开 + 起点圆点 */
    private fun drawStagger(canvas: Canvas, colors: ThemeColors, region: RectF) {
        val horizontal = variant <= 20
        // 起角：0左下 1右下 2右上 3左上（对齐后端 variant=N-1 的 corner = (N-17)%4）
        val corner = (variant - 17) % 4

        // 密集虚线扫描线，奇数线两端内缩（错位交错示意）
        linePaint.color = colors.accentCyan
        linePaint.alpha = 190
        linePaint.pathEffect = DashPathEffect(floatArrayOf(dp(2.5f), dp(2f)), 0f)
        val lines = 6
        if (horizontal) {
            val gap = region.height() / (lines + 1)
            val offset = gap * 0.5f
            for (i in 1..lines) {
                val y = region.top + gap * i
                if (i % 2 == 1) {
                    canvas.drawLine(region.left + offset, y, region.right - offset, y, linePaint)
                } else {
                    canvas.drawLine(region.left, y, region.right, y, linePaint)
                }
            }
        } else {
            val gap = region.width() / (lines + 1)
            val offset = gap * 0.5f
            for (i in 1..lines) {
                val x = region.left + gap * i
                if (i % 2 == 1) {
                    canvas.drawLine(x, region.top + offset, x, region.bottom - offset, linePaint)
                } else {
                    canvas.drawLine(x, region.top, x, region.bottom, linePaint)
                }
            }
        }
        linePaint.pathEffect = null
        linePaint.alpha = 255

        // 起点圆点 + 首段方向箭头（复用弓字逻辑）
        val (startX, startY) = startPoint(corner, region)
        arrowPaint.color = colors.accentCyan
        drawStartArrow(canvas, horizontal, startX, startY, region)
        drawDot(canvas, colors, startX, startY)
    }

    /** 螺旋（9~16）：同心矩形环 + 起点/终点圆点 + 绕行方向箭头 */
    private fun drawSpiral(canvas: Canvas, colors: ThemeColors, region: RectF) {
        val spiralIn = variant in 9..12
        val corner = if (spiralIn) variant - 9 else variant - 13  // 0左下 1右下 2右上 3左上

        // 同心矩形环（3 圈，向中心收缩）
        val gap = minOf(region.width(), region.height()) / 7f
        linePaint.color = colors.accentCyan
        linePaint.alpha = 190
        val rings = 3
        for (k in 0 until rings) {
            val inset = k * gap
            val rr = RectF(
                region.left + inset, region.top + inset,
                region.right - inset, region.bottom - inset
            )
            canvas.drawRoundRect(rr, dp(2f), dp(2f), linePaint)
        }
        linePaint.alpha = 255

        // 起点/终点圆点（最外环角点）
        val (cx, cy) = cornerPoint(corner, region)

        // 绕行方向箭头（沿最外环边缘）
        val len = minOf(region.width(), region.height()) * 0.30f
        val (ax, ay) = when (corner) {
            0 -> region.left + len to region.bottom
            1 -> region.right to region.bottom + len
            2 -> region.right - len to region.top
            else -> region.left to region.top + len
        }
        arrowPaint.color = colors.accentCyan
        if (spiralIn) {
            // 外圈→内圈：从起点角沿边缘顺时针出发
            drawArrow(canvas, cx, cy, ax, ay)
        } else {
            // 内圈→外圈：沿边缘顺时针收束到终点角
            drawArrow(canvas, ax, ay, cx, cy)
        }
        drawDot(canvas, colors, cx, cy)
    }

    private fun drawDot(canvas: Canvas, colors: ThemeColors, x: Float, y: Float) {
        val dotR = dp(3f)
        dotPaint.color = colors.accentCyan
        dotRingPaint.color = colors.surface
        canvas.drawCircle(x, y, dotR + dp(0.8f), dotRingPaint)
        canvas.drawCircle(x, y, dotR, dotPaint)
    }

    private fun drawArrow(canvas: Canvas, sx: Float, sy: Float, ex: Float, ey: Float) {
        canvas.drawLine(sx, sy, ex, ey, arrowPaint)
        val ang = Math.atan2((ey - sy).toDouble(), (ex - sx).toDouble())
        val head = dp(4f)
        val spread = Math.toRadians(28.0)
        val lx = (ex - head * Math.cos(ang - spread)).toFloat()
        val ly = (ey - head * Math.sin(ang - spread)).toFloat()
        val rx = (ex - head * Math.cos(ang + spread)).toFloat()
        val ry = (ey - head * Math.sin(ang + spread)).toFloat()
        canvas.drawLine(ex, ey, lx, ly, arrowPaint)
        canvas.drawLine(ex, ey, rx, ry, arrowPaint)
    }
}
