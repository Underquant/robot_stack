package com.subei.ros2grindmaster.widget.common

import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.graphics.RectF
import android.util.AttributeSet
import android.view.View
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import kotlin.math.cos
import kotlin.math.min
import kotlin.math.sin

/**
 * 雷达纠偏标定 — 过程可视化表盘
 *
 * 车原地自转时，把「转到哪了、哪些方向已经采够点」画出来，替代原来只有一根进度条的表达：
 *   · 外圈 8 个 45° 扇区 = 后端自检用的同一套划分（见 lidar_offset_calib._sector_of）。
 *     未采 → 暗淡；采到但不够 → 半透明；够 [sectorMin] 点 → 实色。
 *   · 内圈细弧 = 已转角度 / 目标角度。
 *   · 指针 = 车体当前朝向（map 系 yaw）。
 *   · 圆心大字 = 已转角度。
 *
 * 角度映射：map 系 yaw（+x 向右、逆时针为正）→ 屏幕角 α = -yaw（Android 画布 y 轴向下、
 * 角度顺时针为正），于是扇区 i 的屏幕弧段为 start=-45(i+1)、sweep=+45，几何上与地图一致。
 *
 * 配色全部取自 ThemeManager.currentColors，随主题自动切换。
 */
class SbLidarCalibDialView @JvmOverloads constructor(
    context: Context, attrs: AttributeSet? = null, defStyleAttr: Int = 0
) : View(context, attrs, defStyleAttr) {

    // —— 画笔 ——
    private val sectorPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.STROKE }
    private val trackPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.STROKE }
    private val ringPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.STROKE }
    private val needlePaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeCap = Paint.Cap.ROUND
    }
    private val hubPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.FILL }
    private val valuePaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.FILL
        textAlign = Paint.Align.CENTER
        isFakeBoldText = true
    }
    private val labelPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.FILL
        textAlign = Paint.Align.CENTER
    }

    // —— 几何（onSizeChanged 计算） ——
    private var cx = 0f
    private var cy = 0f
    private var radius = 0f
    private var stroke = 0f
    private val ringRect = RectF()
    private val innerRect = RectF()

    // —— 数据 ——
    private var turnDeg = 0f
    private var targetDeg = 1f
    private var yawDeg = 0f
    private var buckets = IntArray(SECTORS)
    private var sectorMin = 1

    /** 刷新数据（轮询到新状态时调用） */
    fun update(turnDeg: Float, targetDeg: Float, yawDeg: Float, buckets: List<Int>, sectorMin: Int) {
        this.turnDeg = turnDeg
        this.targetDeg = targetDeg.coerceAtLeast(1f)
        this.yawDeg = yawDeg
        this.buckets = IntArray(SECTORS) { buckets.getOrElse(it) { 0 } }
        this.sectorMin = sectorMin.coerceAtLeast(1)
        contentDescription = "已转 ${this.turnDeg.toInt()}°，目标 ${this.targetDeg.toInt()}°，" +
            "已采够 ${satisfiedSectors()} 个方向"
        invalidate()
    }

    private fun satisfiedSectors(): Int = buckets.count { it >= sectorMin }

    override fun onSizeChanged(w: Int, h: Int, oldw: Int, oldh: Int) {
        super.onSizeChanged(w, h, oldw, oldh)
        cx = w / 2f
        cy = h / 2f
        // 环的外沿贴到 radius，故弧线矩形按 stroke/2 内缩
        radius = min(w, h) / 2f * 0.86f
        stroke = radius * 0.20f
        ringRect.set(cx - radius + stroke / 2f, cy - radius + stroke / 2f,
            cx + radius - stroke / 2f, cy + radius - stroke / 2f)
        val innerR = radius - stroke * 1.9f
        val innerStroke = radius * 0.035f
        innerRect.set(cx - innerR + innerStroke / 2f, cy - innerR + innerStroke / 2f,
            cx + innerR - innerStroke / 2f, cy + innerR - innerStroke / 2f)
        sectorPaint.strokeWidth = stroke
        trackPaint.strokeWidth = stroke
        ringPaint.strokeWidth = innerStroke
        needlePaint.strokeWidth = stroke * 0.22f
    }

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        if (radius <= 0f) return

        val c = ThemeManager.currentColors
        val accent = c.accentColor
        val acR = Color.red(accent)
        val acG = Color.green(accent)
        val acB = Color.blue(accent)

        // —— 底圈 + 8 个扇区 ——
        trackPaint.color = c.outlineVariant
        canvas.drawCircle(cx, cy, radius - stroke / 2f, trackPaint)

        for (i in 0 until SECTORS) {
            val n = buckets[i]
            sectorPaint.color = when {
                n >= sectorMin -> Color.argb(230, acR, acG, acB)
                n > 0 -> Color.argb(60 + 120 * n / sectorMin, acR, acG, acB)
                else -> Color.argb(26, acR, acG, acB)
            }
            // 扇区 i: map yaw ∈ [45i, 45i+45) → 屏幕 start = -45(i+1), sweep = +45
            canvas.drawArc(ringRect, -SECTOR_DEG * (i + 1) + GAP_DEG / 2f,
                SECTOR_DEG - GAP_DEG, false, sectorPaint)
        }

        // —— 内圈：已转 / 目标 ——
        ringPaint.color = c.outlineVariant
        canvas.drawArc(innerRect, 0f, -360f, false, ringPaint)
        val ratio = (turnDeg / targetDeg).coerceIn(0f, 1f)
        if (ratio > 0f) {
            ringPaint.color = c.accentGreen
            canvas.drawArc(innerRect, 0f, -360f * ratio, false, ringPaint)
        }

        // —— 朝向指针 ——
        val a = Math.toRadians(-yawDeg.toDouble())
        val tipR = radius - stroke * 1.25f
        val nx = cx + tipR * cos(a).toFloat()
        val ny = cy + tipR * sin(a).toFloat()
        needlePaint.color = c.textPrimary
        canvas.drawLine(cx, cy, nx, ny, needlePaint)
        hubPaint.color = c.textPrimary
        canvas.drawCircle(cx, cy, stroke * 0.26f, hubPaint)

        // —— 圆心读数 ——
        val valueSize = radius * 0.42f
        valuePaint.textSize = valueSize
        valuePaint.color = c.textPrimary
        canvas.drawText("${turnDeg.toInt()}°", cx, cy + valueSize * 0.34f, valuePaint)

        labelPaint.textSize = radius * 0.15f
        labelPaint.color = c.textDim
        canvas.drawText("目标 ${targetDeg.toInt()}°", cx, cy + valueSize * 0.34f + radius * 0.26f,
            labelPaint)
    }

    private companion object {
        const val SECTORS = 8
        const val SECTOR_DEG = 360f / SECTORS
        /** 扇区之间的视觉间隔，纯观感，不参与计算 */
        const val GAP_DEG = 5f
    }
}
