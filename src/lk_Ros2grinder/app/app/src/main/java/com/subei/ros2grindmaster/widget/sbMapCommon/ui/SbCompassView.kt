package com.subei.ros2grindmaster.widget.sbMapCommon.ui

import android.content.Context
import android.graphics.*
import android.util.AttributeSet
import android.view.View
import kotlin.math.*
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbThemeColors

/**
 * 罗盘 — 自定义 View，固定像素尺寸，显示方向 N/E/S/W 和方向指针。
 * 共享组件：sbMapGl / sbMapCanvas / sbMapHost 均引用此实现。
 */
class SbCompassView @JvmOverloads constructor(
    context: Context, attrs: AttributeSet? = null, defStyle: Int = 0
) : View(context, attrs, defStyle) {

    companion object {
        /** 罗盘圆心 Y（px，与地图 View 像素坐标系一致） */
        const val COMPASS_CY = 90f
        /** 罗盘半径（px） */
        const val COMPASS_RADIUS = 42f
        /** 罗盘底边 Y（px） */
        val compassBottomPx get() = COMPASS_CY + COMPASS_RADIUS
        /** 罗盘整图尺寸（含描边边距），固定 px */
        const val SIZE_PX = 104

        private const val RAD_PER_DEG = (Math.PI / 180.0).toFloat()
        private val COMPASS_DIRS = arrayOf(
            Triple(0, "N", true), Triple(90, "E", false),
            Triple(180, "S", false), Triple(270, "W", false)
        )
    }

    private val bg = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.FILL }
    private val stroke = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.STROKE; strokeWidth = 1.5f }
    private val tickMaj = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.STROKE; strokeWidth = 2f; strokeCap = Paint.Cap.ROUND }
    private val tickMin = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.STROKE; strokeWidth = 1f; strokeCap = Paint.Cap.ROUND }
    private val arrow = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.FILL }
    private val arrowStroke = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.STROKE; strokeWidth = 1.5f }
    private val label = Paint(Paint.ANTI_ALIAS_FLAG).apply { textSize = 18f; typeface = Typeface.DEFAULT; textAlign = Paint.Align.CENTER }
    private val labelN = Paint(Paint.ANTI_ALIAS_FLAG).apply { textSize = 20f; typeface = Typeface.DEFAULT_BOLD; textAlign = Paint.Align.CENTER }
    private val centerDot = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.FILL }

    private var theme: SbThemeColors? = null
    private var themeDirty = true

    /** 相机 yaw（弧度），由外部每帧同步 */
    var yaw = 0f
    var visible = true

    private val arrowPath = Path()
    private var cache: Bitmap? = null

    fun applyTheme(t: SbThemeColors) {
        theme = t
        bg.color = t.overlayBg; stroke.color = t.overlayText; stroke.alpha = 60
        tickMaj.color = t.overlayText; tickMin.color = t.overlayText; tickMin.alpha = 100
        arrow.color = t.accent; arrowStroke.color = t.overlayText
        label.color = t.overlayText; labelN.color = t.accent
        centerDot.color = t.accent
        themeDirty = true
        cache?.recycle(); cache = null
        invalidate()
    }

    private fun ensureCache() {
        if (!themeDirty && cache != null) return
        cache?.recycle()
        val s = SIZE_PX.toFloat()
        cache = Bitmap.createBitmap(s.toInt(), s.toInt(), Bitmap.Config.ARGB_4444)
        val c = Canvas(cache!!)
        c.drawCircle(s / 2f, s / 2f, COMPASS_RADIUS, bg)
        c.drawCircle(s / 2f, s / 2f, COMPASS_RADIUS, stroke)
        for (deg in 0 until 360 step 5) {
            val rad = deg * RAD_PER_DEG
            val r0 = if (deg % 90 == 0) COMPASS_RADIUS - 6f
            else if (deg % 45 == 0) COMPASS_RADIUS - 10f else COMPASS_RADIUS - 13f
            val r1 = COMPASS_RADIUS - 4f
            val x0 = s / 2f + sin(rad) * r0; val y0 = s / 2f - cos(rad) * r0
            val x1 = s / 2f + sin(rad) * r1; val y1 = s / 2f - cos(rad) * r1
            c.drawLine(x0, y0, x1, y1, if (deg % 90 == 0) tickMaj else tickMin)
        }
        val lr = COMPASS_RADIUS - 20f
        for ((deg, ch, isN) in COMPASS_DIRS) {
            val rad = deg * RAD_PER_DEG
            val lx = s / 2f + sin(rad) * lr; val ly = s / 2f - cos(rad) * lr + 6f
            c.drawText(ch, lx, ly, if (isN) labelN else label)
        }
        tickMin.alpha = 255
        themeDirty = false
    }

    override fun onDraw(canvas: Canvas) {
        if (!visible) return
        ensureCache()
        val s = SIZE_PX.toFloat()
        val cx = width / 2f; val cy = height / 2f
        canvas.drawBitmap(cache!!, cx - s / 2f, cy - s / 2f, null)

        val topAngleDeg = (yaw - Math.PI.toFloat() / 2f) / RAD_PER_DEG
        canvas.save()
        canvas.rotate(-topAngleDeg, cx, cy)
        arrowPath.reset()
        val arrowH = 16f; val arrowW = 8f
        arrowPath.moveTo(cx, cy - COMPASS_RADIUS + 6f)
        arrowPath.lineTo(cx - arrowW, cy - COMPASS_RADIUS + 6f + arrowH)
        arrowPath.lineTo(cx + arrowW, cy - COMPASS_RADIUS + 6f + arrowH)
        arrowPath.close()
        canvas.drawPath(arrowPath, arrow)
        canvas.drawPath(arrowPath, arrowStroke)
        canvas.drawCircle(cx, cy, 4f, centerDot)
        canvas.restore()
    }

    override fun onMeasure(widthMeasureSpec: Int, heightMeasureSpec: Int) {
        setMeasuredDimension(SIZE_PX, SIZE_PX)
    }
}
