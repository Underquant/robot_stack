package com.subei.ros2grindmaster.widget.sbMapCommon.ui

import android.graphics.*
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbThemeColors
import kotlin.math.*

/**
 * 地图加载中 / 无数据 / 错误状态绘制器。
 *
 * 纯绘制逻辑层，不耦合 Android [android.view.View] 体系 — 外部只需设置 [state] 和 [label]，
 * 调用 [draw] 绘制，并用 [frameTick] 驱动旋转动画。
 *
 * 主题色通过 [refreshPaintsFromTheme] 同步；颜色完全跟随主题，不使用硬编码。
 *
 * 适配两类渲染场景：
 * 1. 主动渲染引擎（SurfaceView/Canvas 渲染循环，如 sbMapCanvas 引擎）：每帧调用 [draw]，
 *    通过递增 frameTick 驱动旋转动画。
 * 2. 被动渲染 View（普通 ViewGroup 子 View，如 sbMapGl 容器的加载覆盖层）：
 *    包装为 [com.subei.ros2grindmaster.widget.sbMapCommon.engine.sbMapGl.ui.SbMapLoading]，
 *    在 `onDraw` 中委托给本类，使用 `ValueAnimator` 递增 frameTick。
 */
internal class SbMapLoading {

    enum class State { LOADING, NO_DATA, ERROR, HIDDEN }

    companion object {
        private const val RAD_PER_DEG = (Math.PI / 180.0).toFloat()
        private const val SPINNER_DOTS = 12
        private const val SPINNER_RADIUS = 32f
        private const val SPINNER_LINE_LEN = 8f
    }

    var state = State.HIDDEN
    var label = ""

    /**
     * 自定义消息（如错误详情），非空时在标题下方显示。
     * 与旧版 sbMapGl 视图的 `message` 属性语义一致。
     */
    var message: String = ""

    // ── 兼容旧 API 的便利方法 ──
    private var lastReportedProgress = -1
    private val progressReportStep = 5

    /** 开始加载，显示加载中界面 */
    fun begin() {
        state = State.LOADING
        label = "加载中..."
        message = ""
        lastReportedProgress = -1
    }

    /** 是否应该上报当前进度（节流，避免日志洪水） */
    fun shouldReport(progress: Int): Boolean {
        return progress - lastReportedProgress >= progressReportStep
                || progress >= 100
                || progress <= 0
    }

    /** 设置加载进度（百分比 0-100） */
    fun setProgress(progress: Int) {
        lastReportedProgress = progress
        label = "${progress.coerceIn(0, 100)}%"
        message = ""
    }

    /** 加载完成 */
    fun complete() {
        state = State.HIDDEN
        label = "✓ 加载完成"
        message = ""
    }

    /** 加载失败 */
    fun fail() {
        state = State.ERROR
    }

    /** 完全隐藏 */
    fun clear() {
        state = State.HIDDEN
        label = ""
        message = ""
    }
    // ── 兼容方法结束 ──

    private val bgPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.FILL }
    private val titlePaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        textSize = 32f; typeface = Typeface.DEFAULT_BOLD; textAlign = Paint.Align.CENTER
        setShadowLayer(2f, 0f, 1f, Color.BLACK)
    }
    private val subtitlePaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        textSize = 22f; textAlign = Paint.Align.CENTER
        setShadowLayer(1.5f, 0f, 1f, Color.BLACK)
    }
    private val iconPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE; strokeWidth = 3f; strokeCap = Paint.Cap.ROUND
    }

    /** 当前主题色缓存，便于 draw 时取色（错误状态用 accentRed、空数据用 accentDim） */
    private var theme: SbThemeColors = SbThemeColors.fromThemeColors(
        com.subei.ros2grindmaster.widget.manager.ThemeManager.currentColors
    )

    /**
     * 同步主题色。所有颜色完全来自主题，不使用硬编码：
     * - 背景：使用主题 [SbThemeColors.overlayBg]（半透明叠加色，深浅主题各自适配）
     * - 标题：[SbThemeColors.overlayText]
     * - 副标题：[SbThemeColors.textDim]
     * - 图标：[SbThemeColors.accent]（错误态切到 [SbThemeColors.accentRed]）
     */
    fun refreshPaintsFromTheme(theme: SbThemeColors) {
        this.theme = theme
        bgPaint.color = theme.overlayBg
        titlePaint.color = theme.overlayText
        subtitlePaint.color = theme.textDim
        iconPaint.color = theme.accent
    }

    fun draw(canvas: Canvas, w: Float, h: Float, frameTick: Int) {
        if (state == State.HIDDEN) return
        canvas.drawColor(bgPaint.color)
        val cx = w / 2f; val mid = h * 0.42f

        when (state) {
            State.LOADING -> drawLoading(canvas, cx, mid, frameTick)
            State.NO_DATA -> drawNoData(canvas, cx, mid)
            State.ERROR -> drawError(canvas, cx, mid)
            else -> {}
        }

        val title = when (state) {
            State.LOADING -> if (label.isNotEmpty()) label else "加载中..."
            State.NO_DATA -> "暂无地图数据"
            State.ERROR -> "加载失败"
            else -> ""
        }
        canvas.drawText(title, cx, mid + 70f, titlePaint)
        if (message.isNotEmpty()) {
            canvas.drawText(message, cx, mid + 110f, subtitlePaint)
        }
    }

    private fun drawLoading(canvas: Canvas, cx: Float, mid: Float, frameTick: Int) {
        // 平滑旋转，避免 Math.toRadians double→float 转换
        val rotation = (frameTick * 6) % 360 * RAD_PER_DEG
        canvas.save(); canvas.rotate(rotation / RAD_PER_DEG, cx, mid)

        val stepRad = 360f / SPINNER_DOTS * RAD_PER_DEG
        for (i in 0 until SPINNER_DOTS) {
            val angle = i * stepRad
            val cosA = cos(angle); val sinA = sin(angle)
            val x1 = cx + cosA * SPINNER_RADIUS; val y1 = mid + sinA * SPINNER_RADIUS
            val x2 = cx + cosA * (SPINNER_RADIUS + SPINNER_LINE_LEN)
            val y2 = mid + sinA * (SPINNER_RADIUS + SPINNER_LINE_LEN)
            // 后部点更透明，产生旋转拖尾感
            iconPaint.alpha = ((i + 1) * 255 / SPINNER_DOTS).coerceIn(20, 255)
            canvas.drawLine(x1, y1, x2, y2, iconPaint)
        }
        iconPaint.alpha = 255
        canvas.restore()
    }

    private fun drawNoData(canvas: Canvas, cx: Float, mid: Float) {
        iconPaint.strokeWidth = 4f
        canvas.drawRoundRect(cx - 30f, mid - 30f, cx + 30f, mid + 30f, 8f, 8f, iconPaint)
        iconPaint.strokeWidth = 3f
        canvas.drawLine(cx - 12f, mid, cx + 12f, mid, iconPaint)
        canvas.drawLine(cx, mid - 12f, cx, mid + 12f, iconPaint)
    }

    private fun drawError(canvas: Canvas, cx: Float, mid: Float) {
        // 错误状态：图标切到红色，绘制后恢复
        val savedColor = iconPaint.color
        iconPaint.color = theme.accentRed
        val x0 = cx - 22f; val x1 = cx + 22f; val y0 = mid - 22f; val y1 = mid + 22f
        canvas.drawLine(x0, y0, x1, y1, iconPaint)
        canvas.drawLine(x1, y0, x0, y1, iconPaint)
        iconPaint.color = savedColor
    }
}
