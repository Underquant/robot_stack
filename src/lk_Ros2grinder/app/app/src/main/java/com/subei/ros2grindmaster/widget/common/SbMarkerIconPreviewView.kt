package com.subei.ros2grindmaster.widget.common

import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.graphics.Path
import android.util.AttributeSet
import android.view.View
import com.subei.ros2grindmaster.widget.dialog.common.resolveThemeColor
import com.subei.ros2grindmaster.widget.sbMapCommon.model.MarkerIconStylePref
import com.subei.ros2grindmaster.widget.sbMapCommon.model.MarkerPinGeometry
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMarkerIconStyle

/**
 * 站点标点样式小预览（用于“通用设置 → 站点标点样式”选择器）。
 * 几何画法与各引擎 overlay 绘制保持一致（大头钉家族，尖尾落于锚点），
 * 颜色用主题强调色示例。
 */
class SbMarkerIconPreviewView @JvmOverloads constructor(
    context: Context, attrs: AttributeSet? = null, defStyleAttr: Int = 0
) : View(context, attrs, defStyleAttr) {

    /** 当前预览的样式 */
    var style: SbMarkerIconStyle = MarkerIconStylePref.current
        set(value) {
            field = value
            invalidate()
        }

    /** 主题强调色（宿主在主题应用后调用 setAccentColor 同步） */
    var accentColor: Int = resolveThemeColor(context, android.R.attr.colorAccent)
        set(value) {
            field = value
            invalidate()
        }

    private val fill = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.FILL }
    private val stroke = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = 2f
        color = Color.WHITE
    }
    private val ring = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.STROKE }
    private val path = Path()

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        if (width <= 0 || height <= 0) return
        val cx = width / 2f
        val cy = height / 2f
        val r = minOf(width, height) * 0.3f
        val accent = accentColor

        // 锚点 = 尖尾坐标；头部向上延伸，整体在控件内垂直居中
        val anchorY = cy + MarkerPinGeometry.maxUp(style, r) / 2f

        // 大头钉轮廓
        path.reset()
        var first = true
        for ((lx, ly) in MarkerPinGeometry.silhouettePoints(style, r)) {
            if (first) {
                path.moveTo(cx + lx, anchorY - ly)
                first = false
            } else {
                path.lineTo(cx + lx, anchorY - ly)
            }
        }
        path.close()

        // 头部中心（白芯/中心点位置）
        val (hOffX, hOffUp) = MarkerPinGeometry.headCenter(style, r)
        val hcx = cx + hOffX
        val hcy = anchorY - hOffUp

        when (style) {
            SbMarkerIconStyle.PIN_SOLID -> {
                fill.color = accent
                canvas.drawPath(path, fill)
                stroke.strokeWidth = (r * 0.12f).coerceAtLeast(2f)
                canvas.drawPath(path, stroke)
            }
            SbMarkerIconStyle.PIN_RING -> {
                ring.color = accent
                ring.strokeWidth = (r * 0.2f).coerceIn(2f, 14f)
                canvas.drawPath(path, ring)
                stroke.strokeWidth = 2f
                canvas.drawPath(path, stroke)
                fill.color = Color.WHITE
                canvas.drawCircle(hcx, hcy, r * 0.3f, fill)
            }
            SbMarkerIconStyle.PIN_DOT -> {
                fill.color = accent
                canvas.drawPath(path, fill)
                stroke.strokeWidth = (r * 0.12f).coerceAtLeast(2f)
                canvas.drawPath(path, stroke)
                fill.color = Color.WHITE
                canvas.drawCircle(hcx, hcy, r * 0.62f, fill)
            }
            SbMarkerIconStyle.PIN_BADGE -> {
                fill.color = accent
                canvas.drawPath(path, fill)
                stroke.strokeWidth = (r * 0.12f).coerceAtLeast(2f)
                canvas.drawPath(path, stroke)
            }
        }
    }
}
