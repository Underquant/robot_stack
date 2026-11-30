package com.subei.ros2grindmaster.widget.common

import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.graphics.Rect
import android.graphics.RectF
import android.util.AttributeSet
import android.view.View
import com.subei.ros2grindmaster.data.model.CameraRecognitionItem
import kotlin.math.max
import kotlin.math.min

/** Renders recognition boxes returned by the industrial PC; no vision work runs here. */
class RecognitionOverlayView @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null,
) : View(context, attrs) {

    private var frameWidth = 0
    private var frameHeight = 0
    private var fillMode = true
    private var items: List<CameraRecognitionItem> = emptyList()

    private val borderPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = 2.5f * resources.displayMetrics.density
    }
    private val labelPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = 0xCC101318.toInt()
    }
    private val textPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.WHITE
        textSize = 12f * resources.displayMetrics.scaledDensity
        typeface = android.graphics.Typeface.DEFAULT_BOLD
    }
    private val guidePaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        color = 0x5CFFFFFF
        strokeWidth = 1.4f * resources.displayMetrics.density
    }
    private val crosshairPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        color = 0x73FFFFFF
        strokeWidth = 1f * resources.displayMetrics.density
    }

    fun setFrameSize(width: Int, height: Int) {
        frameWidth = width
        frameHeight = height
        invalidate()
    }

    fun setFillMode(fill: Boolean) {
        fillMode = fill
        invalidate()
    }

    fun submit(value: List<CameraRecognitionItem>) {
        items = value
        invalidate()
    }

    fun clear() {
        items = emptyList()
        invalidate()
    }

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        if (width <= 0 || height <= 0) return
        drawCameraGuides(canvas)
        if (frameWidth <= 0 || frameHeight <= 0 || items.isEmpty()) return
        val scale = if (fillMode) {
            max(width.toFloat() / frameWidth, height.toFloat() / frameHeight)
        } else {
            min(width.toFloat() / frameWidth, height.toFloat() / frameHeight)
        }
        val offsetX = (width - frameWidth * scale) / 2f
        val offsetY = (height - frameHeight * scale) / 2f

        for (item in items) {
            val color = when (item.kind) {
                "ocr" -> 0xFF46D8E8.toInt()
                "qr" -> 0xFF43E58B.toInt()
                "object" -> 0xFF6EA8FF.toInt()
                else -> 0xFFFFA33C.toInt()
            }
            val rect = RectF(
                offsetX + item.left * scale,
                offsetY + item.top * scale,
                offsetX + item.right * scale,
                offsetY + item.bottom * scale,
            )
            borderPaint.color = color
            canvas.drawRoundRect(rect, 4f, 4f, borderPaint)
            val label = item.text.replace('\n', ' ').take(40)
            if (label.isBlank()) continue
            val labelWidth = textPaint.measureText(label)
            val labelHeight = textPaint.textSize + 8f
            val left = rect.left.coerceIn(0f, (width - labelWidth - 12f).coerceAtLeast(0f))
            val top = (rect.top - labelHeight).coerceAtLeast(0f)
            canvas.drawRoundRect(
                left,
                top,
                left + labelWidth + 12f,
                top + labelHeight,
                4f,
                4f,
                labelPaint,
            )
            canvas.drawText(label, left + 6f, top + labelHeight - 5f, textPaint)
        }
    }

    /**
     * 轻量取景辅助线：只占画面边缘，不遮挡视频和识别框，但能让监控页更像
     * 专用视觉工作台。画面内容始终是视觉主体。
     */
    private fun drawCameraGuides(canvas: Canvas) {
        val inset = 18f * resources.displayMetrics.density
        val arm = 24f * resources.displayMetrics.density
        val right = width - inset
        val bottom = height - inset
        val left = inset
        val top = inset
        canvas.drawLine(left, top, left + arm, top, guidePaint)
        canvas.drawLine(left, top, left, top + arm, guidePaint)
        canvas.drawLine(right - arm, top, right, top, guidePaint)
        canvas.drawLine(right, top, right, top + arm, guidePaint)
        canvas.drawLine(left, bottom - arm, left, bottom, guidePaint)
        canvas.drawLine(left, bottom, left + arm, bottom, guidePaint)
        canvas.drawLine(right - arm, bottom, right, bottom, guidePaint)
        canvas.drawLine(right, bottom - arm, right, bottom, guidePaint)

        val cx = width / 2f
        val cy = height / 2f
        val cross = 7f * resources.displayMetrics.density
        canvas.drawCircle(cx, cy, cross, crosshairPaint)
        canvas.drawLine(cx - cross * 1.8f, cy, cx - cross * 1.15f, cy, crosshairPaint)
        canvas.drawLine(cx + cross * 1.15f, cy, cx + cross * 1.8f, cy, crosshairPaint)
        canvas.drawLine(cx, cy - cross * 1.8f, cx, cy - cross * 1.15f, crosshairPaint)
        canvas.drawLine(cx, cy + cross * 1.15f, cx, cy + cross * 1.8f, crosshairPaint)
    }
}
