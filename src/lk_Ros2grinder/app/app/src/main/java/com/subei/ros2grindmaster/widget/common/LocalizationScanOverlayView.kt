package com.subei.ros2grindmaster.widget.common

import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.util.AttributeSet
import android.view.View
import com.subei.ros2grindmaster.widget.sbMapCommon.container.SbMapHostContainer

/** Lightweight Canvas overlay for the 720-beam localization scan. */
class LocalizationScanOverlayView @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null,
) : View(context, attrs) {

    private var mapView: SbMapHostContainer? = null
    private var points: List<Pair<Double, Double>> = emptyList()

    private val pointPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.rgb(0, 210, 255)
        style = Paint.Style.FILL
    }

    init {
        isClickable = false
        isFocusable = false
        importantForAccessibility = IMPORTANT_FOR_ACCESSIBILITY_NO
        setWillNotDraw(false)
    }

    fun attachMap(map: SbMapHostContainer) {
        mapView = map
    }

    fun setScanPoints(value: List<Pair<Double, Double>>) {
        points = value
        invalidate()
    }

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        val map = mapView ?: return
        val radius = dp(2.2f)
        for ((x, y) in points) {
            val screen = map.worldToScreen(x, y) ?: continue
            if (screen.first < -radius || screen.second < -radius ||
                screen.first > width + radius || screen.second > height + radius
            ) {
                continue
            }
            canvas.drawCircle(screen.first, screen.second, radius, pointPaint)
        }
    }

    private fun dp(value: Float): Float =
        value * resources.displayMetrics.density
}
