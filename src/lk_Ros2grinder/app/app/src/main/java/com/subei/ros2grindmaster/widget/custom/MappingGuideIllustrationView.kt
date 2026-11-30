package com.subei.ros2grindmaster.widget.custom

import android.content.Context
import android.graphics.Canvas
import android.graphics.DashPathEffect
import android.graphics.Paint
import android.graphics.Path
import android.graphics.PathMeasure
import android.graphics.RectF
import android.util.AttributeSet
import android.view.View
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.widget.dialog.common.resolveThemeColor
import com.subei.ros2grindmaster.widget.util.dp
import com.subei.ros2grindmaster.widget.util.withAlpha
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin

/**
 * 建图指引示意图（俯视）：房间地面 + 点阵 + 墙体 + 沿边覆盖带 + 虚线路径 + 方向箭头 + 机器人。
 *
 * 配在「建图指引」弹框里，用一张图说明「贴着边界绕一圈、保持方向连续」，
 * 比纯文字更直观。纯 Canvas 绘制，不依赖图片资源与网络，颜色取自主题，
 * 深浅色模式都协调。
 */
class MappingGuideIllustrationView @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null,
    defStyleAttr: Int = 0,
) : View(context, attrs, defStyleAttr) {

    private val bgPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.FILL
        color = resolveThemeColor(context, R.attr.sb_bg_secondary)
    }
    private val borderPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = dp(1f)
        color = resolveThemeColor(context, R.attr.sb_card_border)
    }
    /** 地面：比卡片底稍亮/稍深一档，把「室内区域」从卡片上分出来 */
    private val floorPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.FILL
        color = resolveThemeColor(context, R.attr.sb_bg_primary)
    }
    private val gridPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.FILL
        color = resolveThemeColor(context, R.attr.sb_outline).withAlpha(0x38)
    }
    private val wallPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = dp(2.5f)
        strokeCap = Paint.Cap.ROUND
        strokeJoin = Paint.Join.ROUND
        color = resolveThemeColor(context, R.attr.sb_text_secondary)
    }
    /** 扫过的区域：沿路径的淡色宽带，暗示「覆盖到的地图」 */
    private val coveragePaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = dp(18f)
        strokeCap = Paint.Cap.ROUND
        color = resolveThemeColor(context, R.attr.sb_accent_cyan).withAlpha(0x24)
    }
    private val routePaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = dp(2f)
        strokeCap = Paint.Cap.ROUND
        color = resolveThemeColor(context, R.attr.sb_accent_cyan)
        pathEffect = DashPathEffect(floatArrayOf(dp(7f), dp(6f)), 0f)
    }
    private val arrowPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = dp(2f)
        strokeCap = Paint.Cap.ROUND
        color = resolveThemeColor(context, R.attr.sb_accent_cyan)
    }
    private val robotHaloPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.FILL
        color = resolveThemeColor(context, R.attr.sb_accent_green).withAlpha(0x30)
    }
    private val robotPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.FILL
        color = resolveThemeColor(context, R.attr.sb_accent_green)
    }

    private val wallPath = Path()
    private val routePath = Path()
    private val routeMeasure = PathMeasure()
    private val nosePath = Path()
    private val tmpRect = RectF()
    private val floorRect = RectF()
    private val pos = FloatArray(2)
    private val tan = FloatArray(2)

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        val w = width.toFloat()
        val h = height.toFloat()
        if (w <= 0f || h <= 0f) return

        // 示意图卡片底 + 描边
        tmpRect.set(0f, 0f, w, h)
        canvas.drawRoundRect(tmpRect, dp(10f), dp(10f), bgPaint)
        canvas.drawRoundRect(tmpRect, dp(10f), dp(10f), borderPaint)

        // 房间：地面 + 点阵（地图画布的观感）
        val pad = dp(14f)
        val l = pad
        val t = pad
        val r = w - pad
        val b = h - pad
        floorRect.set(l, t, r, b)
        canvas.drawRoundRect(floorRect, dp(7f), dp(7f), floorPaint)
        drawGrid(canvas, floorRect)

        // 墙体（底部中间留门洞）
        val doorHalf = (r - l) * 0.06f
        val cx = (l + r) / 2f
        wallPath.reset()
        wallPath.moveTo(l, b)
        wallPath.lineTo(l, t)
        wallPath.lineTo(r, t)
        wallPath.lineTo(r, b)
        wallPath.lineTo(cx + doorHalf, b)
        wallPath.moveTo(cx - doorHalf, b)
        wallPath.lineTo(l, b)
        canvas.drawPath(wallPath, wallPaint)

        // 沿边巡检路径：贴墙内缩一圈的圆角矩形
        val inset = dp(15f)
        tmpRect.set(l + inset, t + inset, r - inset, b - inset)
        routePath.reset()
        routePath.addRoundRect(tmpRect, dp(9f), dp(9f), Path.Direction.CW)

        // 覆盖带 → 虚线中心线
        canvas.drawPath(routePath, coveragePaint)
        canvas.drawPath(routePath, routePaint)

        // 方向箭头 + 起点机器人
        routeMeasure.setPath(routePath, false)
        val length = routeMeasure.length
        if (length > 0f) {
            for (f in floatArrayOf(0.16f, 0.40f, 0.64f, 0.88f)) {
                if (routeMeasure.getPosTan(length * f, pos, tan)) {
                    drawChevron(canvas, pos[0], pos[1], tan[0], tan[1])
                }
            }
            if (routeMeasure.getPosTan(0f, pos, tan)) {
                drawRobot(canvas, pos[0], pos[1], tan[0], tan[1])
            }
        }
    }

    /** 室内点阵：细密圆点铺在地面上，弱化空白、贴近地图画布质感 */
    private fun drawGrid(canvas: Canvas, rect: RectF) {
        val step = dp(16f)
        val radius = dp(0.9f)
        var y = rect.top + step / 2f
        while (y < rect.bottom) {
            var x = rect.left + step / 2f
            while (x < rect.right) {
                canvas.drawCircle(x, y, radius, gridPaint)
                x += step
            }
            y += step
        }
    }

    /** V 形箭头：两条从尖端向后张开的短线，指明行进方向 */
    private fun drawChevron(canvas: Canvas, x: Float, y: Float, tx: Float, ty: Float) {
        val angle = atan2(ty.toDouble(), tx.toDouble())
        val size = dp(4f)
        val spread = Math.toRadians(150.0)
        for (sign in intArrayOf(1, -1)) {
            val a = angle + sign * spread
            canvas.drawLine(
                x, y,
                x + (size * cos(a)).toFloat(),
                y + (size * sin(a)).toFloat(),
                arrowPaint
            )
        }
    }

    /** 机器人：淡色光晕 + 圆角车体 + 车头三角，按行进方向旋转 */
    private fun drawRobot(canvas: Canvas, x: Float, y: Float, tx: Float, ty: Float) {
        val half = dp(6f)
        val angle = Math.toDegrees(atan2(ty.toDouble(), tx.toDouble())).toFloat()
        canvas.drawCircle(x, y, dp(11f), robotHaloPaint)
        canvas.save()
        canvas.rotate(angle, x, y)
        tmpRect.set(x - half, y - half, x + half, y + half)
        canvas.drawRoundRect(tmpRect, dp(2.5f), dp(2.5f), robotPaint)
        nosePath.reset()
        nosePath.moveTo(x + half + dp(4.5f), y)
        nosePath.lineTo(x + half - dp(0.5f), y - dp(4f))
        nosePath.lineTo(x + half - dp(0.5f), y + dp(4f))
        nosePath.close()
        canvas.drawPath(nosePath, robotPaint)
        canvas.restore()
    }
}
