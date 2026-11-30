package com.subei.ros2grindmaster.widget.sbMapCommon.render

import android.content.Context
import android.graphics.*
import com.subei.ros2grindmaster.utils.Fmt
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbThemeColors

/**
 * HUD 覆盖层渲染器
 *
 * 负责绘制地图上的非 3D 元素：比例尺、十字准星、信息面板。
 * 使用 Android Canvas 在透明 Bitmap 上绘制，由 [SbMapView] 叠加显示。
 */
internal class HudRenderer(
    private val context: Context,
    private var themeColors: SbThemeColors,
) {
    private val paint = Paint(Paint.ANTI_ALIAS_FLAG)
    private val textPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        textSize = 28f
        typeface = Typeface.DEFAULT_BOLD
    }
    private val smallTextPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { textSize = 20f }

    /** HUD 渲染目标 Bitmap，由外部设置尺寸 */
    var hudBitmap: Bitmap? = null
    var hudCanvas: Canvas? = null
        private set

    fun updateTheme(colors: SbThemeColors) {
        themeColors = colors
    }

    fun resize(w: Int, h: Int) {
        if (w <= 0 || h <= 0) return
        if (hudBitmap != null && hudBitmap!!.width == w && hudBitmap!!.height == h) return
        hudBitmap?.recycle()
        hudBitmap = Bitmap.createBitmap(w, h, Bitmap.Config.ARGB_8888)
        hudCanvas = Canvas(hudBitmap!!)
    }

    /**
     * 绘制 HUD 元素至 [hudBitmap]。
     * 应在渲染循环中每次调用，或在需要更新时调用。
     */
    fun renderHud(
        scaleBarVisible: Boolean,
        crosshairVisible: Boolean,
        mapScaleM: Float,        // 地图上 1m 对应多少世界单位
        crosshairX: Float,       // 十字准星屏幕 x
        crosshairY: Float,       // 十字准星屏幕 y
    ) {
        val canvas = hudCanvas ?: return
        val w = hudBitmap!!.width.toFloat()
        val h = hudBitmap!!.height.toFloat()

        // 清空
        canvas.drawColor(Color.TRANSPARENT, PorterDuff.Mode.CLEAR)

        // ── 比例尺 ──
        if (scaleBarVisible) {
            drawScaleBar(canvas, w, h, mapScaleM)
        }

        // ── 十字准星 ──
        if (crosshairVisible) {
            drawCrosshair(canvas, crosshairX, crosshairY)
        }
    }

    /** 右下角比例尺 */
    private fun drawScaleBar(canvas: Canvas, vw: Float, vh: Float, mapScaleM: Float) {
        val barW = 160f
        val barH = 20f
        val margin = 24f
        val barLeft = vw - barW - margin
        val barTop = vh - barH - margin - 44f

        // 背景
        paint.style = Paint.Style.FILL
        paint.color = themeColors.overlayBg
        canvas.drawRoundRect(barLeft - 12f, barTop - 8f, barLeft + barW + 12f, barTop + barH + 24f, 10f, 10f, paint)

        // 比例尺条
        val realDist = 1f / mapScaleM * 160f  // 160像素对应的大致物理长度
        val unitText = formatDistance(realDist)

        paint.style = Paint.Style.FILL
        paint.color = themeColors.accent
        canvas.drawRect(barLeft, barTop, barLeft + barW, barTop + barH / 2f, paint)

        paint.color = themeColors.accentDim
        canvas.drawRect(barLeft, barTop + barH / 2f, barLeft + barW / 2f, barTop + barH, paint)

        paint.color = themeColors.accent
        canvas.drawRect(barLeft + barW / 2f, barTop + barH / 2f, barLeft + barW, barTop + barH, paint)

        // 文字
        textPaint.color = themeColors.overlayText
        canvas.drawText(unitText, barLeft, barTop + barH + 18f, textPaint)
    }

    /** 十字准星（屏幕中央或指定位置） */
    private fun drawCrosshair(canvas: Canvas, cx: Float, cy: Float) {
        val outerR = 48f
        val innerLen = 18f

        paint.style = Paint.Style.FILL
        paint.color = themeColors.pickCrosshairOuter
        paint.alpha = 40
        canvas.drawCircle(cx, cy, outerR, paint)

        paint.style = Paint.Style.STROKE
        paint.strokeWidth = 2f
        paint.color = themeColors.pickCrosshairLine
        paint.alpha = 200
        canvas.drawLine(cx - innerLen, cy, cx - 6f, cy, paint)
        canvas.drawLine(cx + 6f, cy, cx + innerLen, cy, paint)
        canvas.drawLine(cx, cy - innerLen, cx, cy - 6f, paint)
        canvas.drawLine(cx, cy + 6f, cx, cy + innerLen, paint)

        // 内圈
        paint.style = Paint.Style.STROKE
        paint.strokeWidth = 1.5f
        paint.color = themeColors.pickCrosshairInner
        paint.alpha = 160
        canvas.drawCircle(cx, cy, 5f, paint)

        // 中心点
        paint.style = Paint.Style.FILL
        paint.color = themeColors.pickCrosshairDot
        paint.alpha = 255
        canvas.drawCircle(cx, cy, 2.5f, paint)

        paint.strokeWidth = 1f
        paint.alpha = 255
    }

    private fun formatDistance(meters: Float): String = Fmt.distanceMeters(meters)

    fun release() {
        hudBitmap?.recycle()
        hudBitmap = null
        hudCanvas = null
    }
}
