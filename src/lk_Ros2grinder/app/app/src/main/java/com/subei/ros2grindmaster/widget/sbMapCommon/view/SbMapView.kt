package com.subei.ros2grindmaster.widget.sbMapCommon.view

import android.annotation.SuppressLint
import android.content.Context
import android.graphics.*
import android.util.AttributeSet
import android.opengl.GLSurfaceView
import android.graphics.PixelFormat
import android.os.Handler
import android.os.Looper
import android.view.*
import android.widget.FrameLayout
import javax.microedition.khronos.egl.EGL10
import javax.microedition.khronos.egl.EGLConfig
import javax.microedition.khronos.egl.EGLDisplay
import com.subei.ros2grindmaster.widget.manager.mapThemeColors
import com.subei.ros2grindmaster.widget.sbMapCommon.render.MapRenderSource
import com.subei.ros2grindmaster.widget.sbMapCommon.render.MapProjector
import com.subei.ros2grindmaster.widget.sbMapCommon.model.*
import com.subei.ros2grindmaster.widget.sbMapCommon.render.SbMapRenderer
import com.subei.ros2grindmaster.widget.sbMapCommon.utils.MapAreaUtils
import kotlin.math.*

// ═══════════════════════════════════════════
// SbMapView — 地图主视图 (OpenGL ES)
// ═══════════════════════════════════════════

class SbMapView @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null,
    /** 启用透明 GLSurfaceView 模式（供 sbMapOsm 作为 OSM 底图上的叠加层使用） */
    private val transparentMode: Boolean = false
) : FrameLayout(context, attrs), MapRenderSource {

    // ═══════════════════════════════════════════
    // Companion
    // ═══════════════════════════════════════════
    companion object {
        const val MIN_DIST = 0.2f
        const val MAX_DIST_3D = 100f
        const val MAX_DIST_2D = 40f
        const val MIN_DIST_2D = 2f
        const val DEFAULT_DIST_3D = 20f
        const val DEFAULT_DIST_2D = 10f
        const val FLING_VELOCITY_SCALE = 0.008f
        const val FOLLOW_SMOOTHING = 0.15f
        const val TAP_SLOP = 20f
        const val TAP_SLOP_SQ = TAP_SLOP * TAP_SLOP
        const val CLICK_TIME_MS = 300L
        const val ZOOM_ANIM_DURATION = 300L

        /** 多重采样点数（4x MSAA）：路径/分区/机器人图标都是三角带，无 MSAA 时斜边是硬台阶 */
        const val MSAA_SAMPLES = 4
    }

    // ═══════════════════════════════════════════
    // Camera presets
    // ═══════════════════════════════════════════
    enum class CameraPreset(val distance: Float, val yaw: Float, val pitch: Float, val label: String) {
        PRESET_TOP(20f, 0f, 0f, "俯视"),
        PRESET_OBLIQUE(20f, -(PI / 4f).toFloat(), 0.9f, "斜视"),
        PRESET_FRONT(20f, -(PI / 2f).toFloat(), 1.0f, "前视"),
        PRESET_BACK(20f, (PI / 2f).toFloat(), 1.0f, "后视"),
        PRESET_LEFT(20f, PI.toFloat(), 1.0f, "左视"),
        PRESET_RIGHT(20f, 0f, 1.0f, "右视"),
        PRESET_PANO(40f, -(PI / 4f).toFloat(), 1.2f, "全景");

        fun toFloatArray() = floatArrayOf(distance, yaw, pitch)
    }

    enum class TwoDDirection(val label: String) {
        NORTH("北"), SOUTH("南"), EAST("东"), WEST("西")
    }

    // ═══════════════════════════════════════════
    // GLSurfaceView — GL 渲染容器
    // ═══════════════════════════════════════════
    val renderer: SbMapRenderer = SbMapRenderer(context)

    /**
     * GL 渲染容器。
     * 透明模式下使用 setZOrderMediaOverlay(true) + TRANSLUCENT 像素格式 + Alpha 通道 EGL 配置，
     * 使 GL 透明叠加层绘制在 OSM MapView 之上而不遮挡其瓦片。
     */
    private val glSurfaceView: GLSurfaceView = GLSurfaceView(context).apply {
        // 透明模式（sbMapOsm）必须用 setZOrderMediaOverlay(true)：
        //   - setZOrderOnTop(true) 会让 GL Surface 霸占整个 Window 顶层，
        //     即使 GL 清屏为透明，OSM MapView（普通 View，绘制在 Window Surface 上）
        //     会被 GL Surface 的"洞"覆盖，瓦片不可见。
        //   - setZOrderMediaOverlay(true) 让 GL Surface 位于普通 View 之上、
        //     其他 SurfaceView 之下，配合 TRANSLUCENT 像素格式 + glClearColor(0,0,0,0)，
        //     下方 OSM MapView 瓦片可见，GL 叠加层（标记/机器人）正常绘制。
        setZOrderMediaOverlay(true)
        setEGLContextClientVersion(2)
        // EGL 配置必须在 setRenderer 之前设置
        if (transparentMode) {
            // 透明模式必须带 Alpha 通道（8/8/8/8）
            setEGLConfigChooser(MsaaConfigChooser(8, 8, 8, 8, 16, MSAA_SAMPLES))
            holder.setFormat(PixelFormat.TRANSLUCENT)
        } else {
            // 非透明模式：8/8/8/0（默认配置没有 Alpha 通道，这里显式声明便于 MSAA 申请成功）
            setEGLConfigChooser(MsaaConfigChooser(8, 8, 8, 0, 16, MSAA_SAMPLES))
        }
        setRenderer(renderer)
        renderMode = GLSurfaceView.RENDERMODE_WHEN_DIRTY
        layoutParams = LayoutParams(LayoutParams.MATCH_PARENT, LayoutParams.MATCH_PARENT)
        isFocusable = false
        isFocusableInTouchMode = false
    }

    /**
     * 带多重采样的 EGL 配置选择器。
     *
     * GLSurfaceView 自带的 setEGLConfigChooser 没有采样数参数，只能自己实现：先按
     * sampleCount 个采样点申请，设备/驱动不支持（或与色深/深度位组合后被筛掉）时退回
     * 同色深的无 MSAA 配置 —— 避免 eglChooseConfig 拿不到配置导致 surface 建不出来
     * （表现为地图整块黑屏，比锯齿严重得多）。
     */
    private class MsaaConfigChooser(
        private val redSize: Int,
        private val greenSize: Int,
        private val blueSize: Int,
        private val alphaSize: Int,
        private val depthSize: Int,
        private val sampleCount: Int,
    ) : GLSurfaceView.EGLConfigChooser {

        override fun chooseConfig(egl: EGL10, display: EGLDisplay): EGLConfig? {
            if (sampleCount > 0) choose(egl, display, sampleCount)?.let { return it }
            return choose(egl, display, 0)
        }

        private fun choose(egl: EGL10, display: EGLDisplay, samples: Int): EGLConfig? {
            val attrs = intArrayOf(
                EGL10.EGL_RED_SIZE, redSize,
                EGL10.EGL_GREEN_SIZE, greenSize,
                EGL10.EGL_BLUE_SIZE, blueSize,
                EGL10.EGL_ALPHA_SIZE, alphaSize,
                EGL10.EGL_DEPTH_SIZE, depthSize,
                EGL10.EGL_RENDERABLE_TYPE, EGL_OPENGL_ES2_BIT,
                EGL10.EGL_SAMPLE_BUFFERS, if (samples > 0) 1 else 0,
                EGL10.EGL_SAMPLES, samples,
                EGL10.EGL_NONE,
            )
            val numConfig = IntArray(1)
            if (!egl.eglChooseConfig(display, attrs, null, 0, numConfig) || numConfig[0] <= 0) return null
            val configs = arrayOfNulls<EGLConfig>(numConfig[0])
            if (!egl.eglChooseConfig(display, attrs, configs, numConfig[0], numConfig)) return null
            return configs[0]
        }

        private companion object {
            /** EGL_OPENGL_ES2_BIT：javax 版 EGL10 未声明该常量，按 EGL 规范取字面量 0x0004 */
            const val EGL_OPENGL_ES2_BIT = 0x0004
        }
    }

    private lateinit var overlayView: OverlayView

    private val gestureListener = object : GestureDetector.SimpleOnGestureListener() {
        override fun onDoubleTap(e: MotionEvent): Boolean {
            if (areaDrawingMode) return true
            if (isTwoD) {
                switchTo3D()
            } else {
                switchTo2D()
            }
            return true
        }

        override fun onSingleTapConfirmed(e: MotionEvent): Boolean {
            return true
        }
    }

    private val scaleListener = object : ScaleGestureDetector.SimpleOnScaleGestureListener() {
        override fun onScale(detector: ScaleGestureDetector): Boolean {
            if (areaDrawingMode) return false
            glSurfaceView.queueEvent {
                val factor = 1f / detector.scaleFactor
                val newDist = renderer.cameraDistance * factor
                renderer.cameraDistance = newDist.coerceIn(MIN_DIST_2D, MAX_DIST_2D)
                glSurfaceView.requestRender()
            }
            onCameraChanged?.invoke()
            return true
        }
    }

    private lateinit var gestureDetector: GestureDetector
    private lateinit var scaleDetector: ScaleGestureDetector

    /** 地图渲染主题色（覆盖层/罗盘/十字准星等），皮肤切换时由外部重新赋值 */
    override var theme: SbThemeColors = mapThemeColors()
        set(value) {
            field = value
            // 级联刷新叠加层（十字准星/选点标记）配色，保证跟随主题
            if (::overlayView.isInitialized) overlayView.applyTheme(value)
            // 关键：把主题同步到 GL 渲染器并重建栅格纹理颜色，否则底图仍是旧烘焙色
            glSurfaceView.queueEvent { renderer.updateThemeColors(value) }
            glSurfaceView.requestRender()
        }

    init {
        renderer.transparentBackground = transparentMode
        addView(glSurfaceView)

        val ov = OverlayView(context)
        ov.setLayerType(LAYER_TYPE_SOFTWARE, null)
        addView(ov, LayoutParams(LayoutParams.MATCH_PARENT, LayoutParams.MATCH_PARENT))
        overlayView = ov
        ov.applyTheme(theme)

        gestureDetector = GestureDetector(context, gestureListener)
        scaleDetector = ScaleGestureDetector(context, scaleListener)
    }

    // ═══════════════════════════════════════════
    // OverlayView (crosshair / pick marks)
    // ═══════════════════════════════════════════
    private inner class OverlayView(context: Context) : View(context) {
        private val crosshairPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
            // 默认取当前主题（applyTheme 会再次注入，主题切换后保持同步）
            color = theme.overlayBorder or (0x80 shl 24)
            strokeWidth = 3f
            style = Paint.Style.STROKE
        }
        private val pickPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
            color = theme.pickCrosshairDot
            strokeWidth = 4f
            style = Paint.Style.STROKE
        }
        // 段号标签：描边 + 填充两遍绘制，保证在深浅底图上都可读。
        // 文字用主色（与路径同色，视觉上归属路径），描边用地图底色（压出干净轮廓）。
        private val segLabelFill = Paint(Paint.ANTI_ALIAS_FLAG).apply {
            textAlign = Paint.Align.CENTER
            typeface = Typeface.DEFAULT_BOLD
            style = Paint.Style.FILL
        }
        private val segLabelStroke = Paint(Paint.ANTI_ALIAS_FLAG).apply {
            textAlign = Paint.Align.CENTER
            typeface = Typeface.DEFAULT_BOLD
            style = Paint.Style.STROKE
        }

        var showCrosshair: Boolean = false
        var showPickCrosshair: Boolean = false

        fun applyTheme(colors: SbThemeColors) {
            crosshairPaint.color = colors.overlayBorder or (0x80 shl 24)
            pickPaint.color = colors.pickCrosshairDot
            invalidate()
        }

        override fun onDraw(canvas: Canvas) {
            super.onDraw(canvas)
            val cx = width / 2f
            val cy = height / 2f

            if (showCrosshair || showPickCrosshair) {
                val paint = if (showPickCrosshair) pickPaint else crosshairPaint
                val r = 24f
                canvas.drawLine(cx - r, cy, cx + r, cy, paint)
                canvas.drawLine(cx, cy - r, cx, cy + r, paint)
                canvas.drawCircle(cx, cy, 6f, pickPaint)
            }

            drawSegmentLabels(canvas)
        }

        /** 在每段中点绘制段号（1-based 展示；内部 0-based 与车机同口径）。 */
        private fun drawSegmentLabels(canvas: Canvas) {
            val labels = _segmentLabels
            if (labels.isEmpty()) return
            // 字号屏幕恒定（用 density 而非 scaledDensity，避免系统大字体把地图数字撑爆）
            val ts = 11f * resources.displayMetrics.density
            segLabelFill.textSize = ts
            segLabelStroke.textSize = ts
            segLabelStroke.strokeWidth = (ts * 0.28f).coerceAtLeast(2f)
            segLabelStroke.color = theme.bg
            segLabelFill.color = theme.accent
            val baseOffset = -(segLabelFill.fontMetrics.ascent + segLabelFill.fontMetrics.descent) / 2f
            for (label in labels) {
                val s = worldToScreen(label.x.toFloat(), label.y.toFloat()) ?: continue
                val x = s.first
                val y = s.second + baseOffset
                if (x < -24f || y < -24f || x > width + 24f || y > height + 24f) continue
                val text = (label.index + 1).toString()
                canvas.drawText(text, x, y, segLabelStroke)
                canvas.drawText(text, x, y, segLabelFill)
            }
        }
    }

    // ═══════════════════════════════════════════
    // MapRenderSource 实现
    // ═══════════════════════════════════════════
    private var _markers: MutableList<SbMapMarker> = mutableListOf()
    override val markers: List<SbMapMarker> get() = _markers
    private var _areas: MutableList<SbMapArea> = mutableListOf()
    override val areas: List<SbMapArea> get() = _areas
    private var _robotTrail: MutableList<Pair<Double, Double>> = mutableListOf()
    override val robotTrail: List<Pair<Double, Double>> get() = _robotTrail
    override var robotX: Double = 0.0
    override var robotY: Double = 0.0
    override var robotAngle: Double = 0.0
    override var showRobot: Boolean = true
    var hasRealRobotPos: Boolean = false
    override var navGoalX: Double? = null
        set(value) {
            field = value
            showNavGoal = value != null || navGoalY != null
            syncRenderSource()
        }
    override var navGoalY: Double? = null
        set(value) {
            field = value
            showNavGoal = value != null || navGoalX != null
            syncRenderSource()
        }
    override var navOriginX: Double? = null
        set(value) {
            field = value
            showNavOrigin = value != null || navOriginY != null
        }
    override var navOriginY: Double? = null
        set(value) {
            field = value
            showNavOrigin = value != null || navOriginX != null
        }
    private var _navPath: MutableList<Pair<Double, Double>> = mutableListOf()
    override val navPath: List<Pair<Double, Double>> get() = _navPath
    /** 本次作业的路径着色区间（含端点）；null = 整条路径都用强调色（见 MapRenderSource） */
    private var _navSegExec: SbNavExecRange? = null
    override val navSegExec: SbNavExecRange? get() = _navSegExec
    /** 段号标签（世界坐标中点 + 0-based 段号）；空 = 不显示 */
    private var _segmentLabels: List<SbSegmentLabel> = emptyList()
    override var showNavGoal: Boolean = false
    override var showNavPath: Boolean = false
    override var showNavOrigin: Boolean = false
        set(value) {
            field = value
            syncRenderSource()
        }
    // ═══════════════════════════════════════════
    // 地图数据属性
    // ═══════════════════════════════════════════
    val mapTransform: SbViewTransform
        get() = SbViewTransform(
            originX = renderer.cameraTargetX.toDouble(),
            originY = renderer.cameraTargetZ.toDouble(),
            resolution = renderer.cameraDistance.toDouble() * 0.05,
            mapW = renderer.viewWidth,
            mapH = renderer.viewHeight,
            valid = true
        )

    var mapW: Int = 0; private set
    var mapH: Int = 0; private set
    var rawBytes: ByteArray? = null; private set
    var mapOriginX: Float = 0f; private set
    var mapOriginY: Float = 0f; private set
    var mapResolution: Float = 0.05f; private set

    // ═══════════════════════════════════════════
    // 模式属性
    // ═══════════════════════════════════════════
    var isTwoD: Boolean = true; private set
    var followMode: Boolean = false
    var mode: SbMapMode = SbMapMode.FREE
    var viewLocked: Boolean = false
    var pickMode: Boolean = false
    var areaDrawingMode: Boolean = false

    val currentPresetIndex: Int get() = renderer.presetIndex

    // ═══════════════════════════════════════════
    // 回调
    // ═══════════════════════════════════════════
    var onMapClicked: ((worldX: Float, worldZ: Float) -> Unit)? = null
    var onMapLoadComplete: (() -> Unit)? = null
    var onDimensionChanged: ((width: Int, height: Int) -> Unit)? = null
    var onFollowModeChanged: ((Boolean) -> Unit)? = null
    var onViewLockChanged: ((Boolean) -> Unit)? = null
    var onAreaClicked: ((areaName: String) -> Unit)? = null
    var onCameraChanged: (() -> Unit)? = null
    /** 每帧渲染完成回调（容器注册，用于同步罗盘等叠加层） */
    var onFrame: (() -> Unit)? = null

    // ═══════════════════════════════════════════
    // 主题
    // ═══════════════════════════════════════════
    fun applyAppTheme() {
        val tc = com.subei.ros2grindmaster.widget.manager.ThemeManager.currentColors
        theme = SbThemeColors.fromThemeColors(tc)
        // 同步渲染器主题（清屏色 + 栅格纹理颜色），渲染器状态需在 GL 线程修改
        glSurfaceView.queueEvent {
            renderer.updateThemeColors(theme)
            glSurfaceView.requestRender()
        }
        // 重推标注点/区域/机器人等数据，使配色随主题明暗调整
        syncRenderSource()
    }

    // ═══════════════════════════════════════════
    // 地图数据
    // ═══════════════════════════════════════════
    fun setMapData(data: ByteArray, width: Int, height: Int, originX: Float = 0f, originY: Float = 0f, resolution: Float = 0.05f) {
        // 同一份数据重复设置（WS 定时重推相同 gridmap、页面切换后状态重放）时，
        // 不重复整幅烘焙 + 纹理上传：大地图（2000²）一次上传 ≈ 16MB 像素与一次 O(w*h) 遍历。
        // 数组身份相同即内容必然相同；GL surface 重建后的首帧由 renderer.onSurfaceCreated
        // 用其持有的 mapRawBytes 自动重传，因此这里跳过是安全的。
        val unchanged = data === rawBytes &&
            width == mapW && height == mapH &&
            originX == mapOriginX && originY == mapOriginY && resolution == mapResolution
        if (unchanged) return
        mapW = width; mapH = height
        mapOriginX = originX; mapOriginY = originY; mapResolution = resolution
        rawBytes = data
        glSurfaceView.queueEvent {
            renderer.setMapData(data, width, height, originX, originY, resolution)
        }
        // 原先此处先跑一次 O(width*height) 全图扫描（可行走区包围盒）再回调，扫描结果用于
        // 默认取景与缩放上下限。但本 View 在全工程唯一的实例化点是 SbMapOsmView
        // （透明叠加层：transparentMode=true 使 onTouchEvent 首行直接 return false，
        // 叠加层及其子 View 的触摸被递归禁用），取景与拖动限制实际由 OSM 侧的同名扫描负责
        // ⟹ 那次扫描每次都白跑 400 万格。改为数据入队后直接回调（保留原 post 时序）。
        post {
            onMapLoadComplete?.invoke()
            // 关键：WHEN_DIRTY 模式下上传纹理后必须请求重绘，否则新纹理不会上屏
            glSurfaceView.requestRender()
        }
    }

    fun applyMapDiff(diff: SbMapDiff) {
        glSurfaceView.queueEvent { renderer.applyDiff(diff) }
        glSurfaceView.requestRender()
    }

    fun applyFullDiff(data: ByteArray, width: Int, height: Int) {
        mapW = width; mapH = height
        rawBytes = data
        // 不再重扫可行走区包围盒：其产物（仅缩放上下限）在 PRO 引擎下无消费者，理由见 setMapData。
        glSurfaceView.queueEvent {
            renderer.setMapData(data, width, height)
        }
        glSurfaceView.requestRender()
    }

    fun clearMap() {
        mapW = 0; mapH = 0
        rawBytes = null
        _markers.clear()
        _areas.clear()
        _robotTrail.clear()
        glSurfaceView.queueEvent { renderer.clearMap() }
        glSurfaceView.requestRender()
    }

    // ═══════════════════════════════════════════
    // 坐标转换（OpenGL 投影）
    // ═══════════════════════════════════════════
    fun worldToScreen(worldX: Float, worldZ: Float): Pair<Float, Float>? {
        val td = renderer.cameraDistance
        val cx = renderer.cameraTargetX; val cz = renderer.cameraTargetZ
        val yaw = renderer.cameraYaw; val pitch = renderer.cameraPitch
        val vw = width.toFloat(); val vh = height.toFloat()
        if (vw <= 0 || vh <= 0) return null

        val cosY = cos(yaw.toDouble()).toFloat(); val sinY = sin(yaw.toDouble()).toFloat()
        val relX = worldX - cx; val relZ = worldZ - cz
        val tx = relX * cosY - relZ * sinY
        val tz = relX * sinY + relZ * cosY

        val scale = if (pitch < 0.05f) {
            vh / (td * 2f)
        } else {
            vh / (td * 2f * tan(pitch.toDouble()).toFloat().coerceAtLeast(0.3f))
        }
        return Pair(vw / 2f + tx * scale, vh / 2f - tz * scale)
    }

    fun canvasToWorld(canvasX: Float, canvasY: Float): Pair<Float, Float>? {
        val vw = width.toFloat(); val vh = height.toFloat()
        if (vw <= 0 || vh <= 0) return null

        val td = renderer.cameraDistance
        val cx = renderer.cameraTargetX; val cz = renderer.cameraTargetZ
        val yaw = renderer.cameraYaw; val pitch = renderer.cameraPitch

        val scale = if (pitch < 0.05f) {
            vh / (td * 2f)
        } else {
            vh / (td * 2f * tan(pitch.toDouble()).toFloat().coerceAtLeast(0.3f))
        }

        val tx = (canvasX - vw / 2f) / scale
        val tz = (vh / 2f - canvasY) / scale

        val cosY = cos(yaw.toDouble()).toFloat(); val sinY = sin(yaw.toDouble()).toFloat()
        val wx = cx + tx * cosY + tz * sinY
        val wz = cz - tx * sinY + tz * cosY
        return Pair(wx, wz)
    }

    fun calcCrosshairWorld(): Pair<Float, Float>? {
        return canvasToWorld(width / 2f, height / 2f)
    }

    // ═══════════════════════════════════════════
    // 相机控制
    // ═══════════════════════════════════════════
    fun resetZoom() {
        glSurfaceView.queueEvent {
            renderer.cameraDistance = if (isTwoD) DEFAULT_DIST_2D else DEFAULT_DIST_3D
            renderer.cameraPitch = if (isTwoD) 0f else 0.9f
            renderer.cameraYaw = 0f
            glSurfaceView.requestRender()
        }
    }

    fun resetView() {
        glSurfaceView.queueEvent {
            renderer.cameraTargetX = 0f
            renderer.cameraTargetZ = 0f
            glSurfaceView.requestRender()
        }
    }

    fun resetAll() {
        resetZoom(); resetView()
    }

    fun switchTo2D() {
        if (isTwoD) return
        isTwoD = true
        glSurfaceView.queueEvent {
            renderer.cameraPitch = 0f
            renderer.cameraYaw = 0f
            renderer.cameraDistance = min(
                max(renderer.cameraDistance, MIN_DIST_2D),
                MAX_DIST_2D
            )
            glSurfaceView.requestRender()
        }
        onCameraChanged?.invoke()
    }

    fun switchTo3D() {
        if (!isTwoD) return
        isTwoD = false
        glSurfaceView.queueEvent {
            if (renderer.cameraPitch < 0.05f) renderer.cameraPitch = 0.9f
            renderer.cameraDistance = min(
                max(renderer.cameraDistance, 0.5f),
                MAX_DIST_3D
            )
            glSurfaceView.requestRender()
        }
        onCameraChanged?.invoke()
    }

    fun toggle2D3D() {
        if (isTwoD) switchTo3D() else switchTo2D()
    }

    fun cyclePreset() {
        val next = (renderer.presetIndex + 1) % CameraPreset.entries.size
        applyPreset(next)
    }

    fun applyPreset(index: Int) {
        if (index !in CameraPreset.entries.indices) return
        val preset = CameraPreset.entries[index]
        glSurfaceView.queueEvent {
            renderer.presetIndex = index
            renderer.cameraDistance = preset.distance
            renderer.cameraYaw = preset.yaw
            renderer.cameraPitch = preset.pitch
            isTwoD = preset.pitch < 0.05f
            glSurfaceView.requestRender()
        }
        onCameraChanged?.invoke()
    }

    fun presetLabel(): String {
        return CameraPreset.entries.getOrElse(renderer.presetIndex) { CameraPreset.PRESET_TOP }.label
    }

    fun toggleFollowMode() {
        followMode = !followMode
        onFollowModeChanged?.invoke(followMode)
    }

    fun followOnRobot() {
        if (followMode) {
            glSurfaceView.queueEvent {
                renderer.cameraTargetX += (robotX.toFloat() - renderer.cameraTargetX) * FOLLOW_SMOOTHING
                renderer.cameraTargetZ += (robotY.toFloat() - renderer.cameraTargetZ) * FOLLOW_SMOOTHING
                glSurfaceView.requestRender()
            }
        }
    }

    fun toggleViewLock() {
        viewLocked = !viewLocked
        onViewLockChanged?.invoke(viewLocked)
    }

    fun recenterOnRobot() {
        glSurfaceView.queueEvent {
            renderer.cameraTargetX = robotX.toFloat()
            renderer.cameraTargetZ = robotY.toFloat()
            glSurfaceView.requestRender()
        }
    }

    // ═══════════════════════════════════════════
    // Marker / Area / Trail 数据
    // ═══════════════════════════════════════════
    /**
     * 添加或更新标注点：id 非空且已存在时原地替换（列表长度与顺序保持不变）。
     *
     * 拖动顶点/手柄时每帧都要刷新同一批标记，若按「先移除再添加」实现，标记列表会反复
     * 经历「少一个 → 补回来」的中间态，任何异步的渲染触发都可能把中间态画出去，表现为
     * 图标闪烁。原地替换让列表在整段拖动中保持不变。
     */
    fun addMarker(marker: SbMapMarker) {
        if (marker.id.isEmpty()) {
            _markers.add(marker)
            return
        }
        val index = _markers.indexOfFirst { it.id == marker.id }
        if (index >= 0) _markers[index] = marker else _markers.add(marker)
    }
    fun removeMarker(id: String) { _markers.removeAll { it.id == id } }
    fun clearMarkers() { _markers.clear() }

    fun addArea(area: SbMapArea) { _areas.add(area) }
    fun removeArea(name: String) { _areas.removeAll { it.name == name } }
    fun clearAreas() { _areas.clear() }

    /** 添加轨迹点；与最后一个点相同（机器人静止时的重复推送）时不入队，返回是否新增 */
    fun addTrailPoint(x: Double, y: Double): Boolean {
        val last = _robotTrail.lastOrNull()
        if (last != null && abs(last.first - x) < 1e-6 && abs(last.second - y) < 1e-6) return false
        _robotTrail.add(Pair(x, y))
        if (_robotTrail.size > 500) _robotTrail.removeAt(0)
        return true
    }
    fun clearTrail() { _robotTrail.clear() }

    /**
     * 设置导航路径（世界坐标点序列）。
     *
     * 列表元素可为 null：null 表示"段边界"，渲染器在此断开折线——
     * 后端规划时把被障碍物阻断的路径裁成了多段，段与段之间插 null，
     * 避免前端把两段连成一条穿过障碍物的直线。
     * 传空列表等效于清除。
     */
    fun setNavPath(path: List<Pair<Double, Double>>) {
        _navPath.clear(); _navPath.addAll(path)
        showNavPath = true
    }
    fun clearNavPath() { _navPath.clear(); _navSegExec = null; showNavPath = false }

    /**
     * 设置本次作业的路径着色区间：区间外灰、区间内 `doneTo` 之前为完成色、之后为强调色；
     * null = 整条路径都用强调色（整条路径作业/续打/段数未知）。
     */
    fun setNavSegExec(range: SbNavExecRange?) {
        _navSegExec = range
        syncRenderSource()
    }

    /**
     * 设置段号标签（每段中点绘制段号）；空列表清除。
     * 由 Canvas 叠加层绘制（屏幕空间 Canvas），字号屏幕恒定。
     */
    fun setSegmentLabels(labels: List<SbSegmentLabel>) {
        _segmentLabels = labels
        invalidateSegmentLabels()
    }

    /** 相机变化后重绘段号叠加层（段号投影依赖相机，必须跟随相机刷新） */
    fun invalidateSegmentLabels() {
        if (::overlayView.isInitialized) overlayView.invalidate()
    }

    // ═══════════════════════════════════════════
    // Release
    // ═══════════════════════════════════════════
    fun release() {
        glSurfaceView.queueEvent { renderer.release() }
    }

    /** 暂停 GL 渲染（Fragment 隐藏/Activity 后台时调用，避免 GL Surface 持续渲染） */
    fun onPause() {
        glSurfaceView.onPause()
    }

    /** 恢复 GL 渲染（Fragment 显示/Activity 前台时调用） */
    fun onResume() {
        glSurfaceView.onResume()
    }

    // ═══════════════════════════════════════════
    // 同步数据到 renderer
    // ═══════════════════════════════════════════
    fun syncRenderSource() {
        renderer.renderSource = this
        // 标注点/区域配色跟随主题：推送渲染器时统一做明暗调整（深色皮肤提亮、浅色皮肤压暗）
        renderer.markers = _markers.map {
            SbMarker(it.x, it.y, it.type, MapAreaUtils.adjustSemanticColorForTheme(it.color), it.name, it.id)
        }
        renderer.areas = _areas.map {
            val stroke = MapAreaUtils.adjustSemanticColorForTheme(it.color)
            val fill = MapAreaUtils.adjustSemanticColorForTheme(it.fillColor, Color.alpha(it.fillColor))
            SbRenderArea(it.points, stroke, fill, it.name)
        }
        renderer.showRobot = showRobot
        renderer.robotX = robotX; renderer.robotY = robotY
        renderer.robotAngle = robotAngle
        renderer.robotTrail = _robotTrail.toList()
        // 导航数据同步
        renderer.navGoalX = navGoalX?.toFloat()
        renderer.navGoalY = navGoalY?.toFloat()
        renderer.showNavGoal = showNavGoal
        renderer.navPath = _navPath.toList()
        renderer.navSegExec = _navSegExec
        renderer.showNavPath = showNavPath
        renderer.navOriginX = navOriginX?.toFloat()
        renderer.navOriginY = navOriginY?.toFloat()
        renderer.showNavOrigin = showNavOrigin
        glSurfaceView.requestRender()
    }

    // ═══════════════════════════════════════════
    // Touch 处理
    // ═══════════════════════════════════════════
    private var velocityTracker: VelocityTracker? = null

    private var lastTouchX: Float = 0f
    private var lastTouchY: Float = 0f
    private var isDragging: Boolean = false

    private var tapDownX: Float = 0f
    private var tapDownY: Float = 0f
    private var tapDownTime: Long = 0L
    private var tapMoved: Boolean = false

    private var flingActive: Boolean = false
    private var flingVx: Float = 0f
    private var flingVy: Float = 0f

    // Camera animation
    private var animating: Boolean = false
    private var animStartTime: Long = 0
    private var animDuration: Long = 0
    private var animStartDistance: Float = 0f
    private var animStartPitch: Float = 0f
    private var animStartYaw: Float = 0f
    private var animStartTargetX: Float = 0f
    private var animStartTargetZ: Float = 0f
    private var animTargetDistance: Float = 0f
    private var animTargetPitch: Float = 0f
    private var animTargetYaw: Float = 0f
    private var animTargetTargetX: Float = 0f
    private var animTargetTargetZ: Float = 0f

    @SuppressLint("ClickableViewAccessibility")
    override fun onTouchEvent(event: MotionEvent): Boolean {
        // 透明模式不拦截触摸，让下层 OSM MapView 处理
        if (transparentMode) return false
        if (viewLocked) return true

        when (event.actionMasked) {
            MotionEvent.ACTION_DOWN -> {
                velocityTracker?.recycle()
                velocityTracker = VelocityTracker.obtain()
                velocityTracker?.addMovement(event)
                tapDownX = event.x; tapDownY = event.y
                tapDownTime = System.currentTimeMillis()
                tapMoved = false
                flingActive = false
                parent?.requestDisallowInterceptTouchEvent(true)
            }
            MotionEvent.ACTION_MOVE -> {
                velocityTracker?.addMovement(event)
                val dx = event.x - tapDownX; val dy = event.y - tapDownY
                if (dx * dx + dy * dy > TAP_SLOP_SQ) tapMoved = true
                if (isDragging && !scaleDetector.isInProgress) {
                    handleDrag(event.x, event.y)
                } else {
                    isDragging = true
                    lastTouchX = event.x; lastTouchY = event.y
                }
            }
            MotionEvent.ACTION_UP, MotionEvent.ACTION_CANCEL -> {
                if (!tapMoved && !areaDrawingMode) {
                    val dx = event.x - tapDownX; val dy = event.y - tapDownY
                    if (dx * dx + dy * dy < TAP_SLOP_SQ &&
                        System.currentTimeMillis() - tapDownTime < CLICK_TIME_MS) {
                        handleTap(event.x, event.y)
                    }
                }
                if (isDragging && !areaDrawingMode) {
                    velocityTracker?.let { vt ->
                        vt.addMovement(event)
                        vt.computeCurrentVelocity(1)
                        flingVx = vt.xVelocity * FLING_VELOCITY_SCALE
                        flingVy = vt.yVelocity * FLING_VELOCITY_SCALE
                        if (abs(flingVx) > 1f || abs(flingVy) > 1f) {
                            flingActive = true
                        }
                    }
                }
                velocityTracker?.recycle(); velocityTracker = null
                isDragging = false
                tapMoved = false
                postFlingUpdate()
            }
        }

        gestureDetector.onTouchEvent(event)
        scaleDetector.onTouchEvent(event)
        return true
    }

    private fun handleDrag(x: Float, y: Float) {
        glSurfaceView.queueEvent {
            val dx = x - lastTouchX
            val dy = y - lastTouchY
            if (isTwoD) {
                val scale = renderer.cameraDistance * 2f / height.toFloat()
                val cosY = cos(renderer.cameraYaw.toDouble()).toFloat()
                val sinY = sin(renderer.cameraYaw.toDouble()).toFloat()
                renderer.cameraTargetX -= (dx * scale * cosY + dy * scale * sinY)
                renderer.cameraTargetZ -= (-dx * scale * sinY + dy * scale * cosY)
            } else {
                renderer.cameraYaw -= dx * 0.005f
                renderer.cameraPitch = (renderer.cameraPitch - dy * 0.005f)
                    .coerceIn(-PI.toFloat() / 3f, PI.toFloat() / 3f)
            }
            glSurfaceView.requestRender()
        }
        lastTouchX = x; lastTouchY = y
        onCameraChanged?.invoke()
    }

    private fun handleTap(x: Float, y: Float) {
        val world = canvasToWorld(x, y) ?: return

        // 检查是否点击了区域（使用 MapAreaUtils）
        // 仅当外部注册了区域点击回调时才消费该次点击；否则继续派发地图点击，
        // 保证宿主能收到 onMapClicked（如区域管理页「点选已有区域」）
        val areaClick = onAreaClicked
        if (areaClick != null) {
            for (area in _areas) {
                if (com.subei.ros2grindmaster.widget.sbMapCommon.utils.MapAreaUtils
                        .pointInPolygon(world.first.toDouble(), world.second.toDouble(), area.points)) {
                    areaClick.invoke(area.name)
                    return
                }
            }
        }

        if (pickMode) {
            overlayView.showPickCrosshair = true
            overlayView.invalidate()
            Handler(Looper.getMainLooper()).postDelayed({
                overlayView.showPickCrosshair = false
                overlayView.invalidate()
            }, 500)
        }

        onMapClicked?.invoke(world.first, world.second)
    }

    private val flingFrameHandler = Handler(Looper.getMainLooper())

    private val flingRunnable = object : Runnable {
        override fun run() {
            if (!flingActive) return
            tickFling()
            if (flingActive) flingFrameHandler.postDelayed(this, 16L)
        }
    }

    /** 投递惯性旋转帧循环（每次 ACTION_UP 后启动，fling 结束自动停止） */
    private fun postFlingUpdate() {
        if (!flingActive) return
        flingFrameHandler.removeCallbacks(flingRunnable)
        flingFrameHandler.postDelayed(flingRunnable, 16L)
    }

    fun tickFling() {
        if (!flingActive || isTwoD) return
        glSurfaceView.queueEvent {
            renderer.cameraYaw -= flingVx
            renderer.cameraPitch = (renderer.cameraPitch - flingVy)
                .coerceIn(-PI.toFloat() / 3f, PI.toFloat() / 3f)
            flingVx *= 0.92f; flingVy *= 0.92f
            if (abs(flingVx) < 0.3f && abs(flingVy) < 0.3f) flingActive = false
            glSurfaceView.requestRender()
        }
    }

    // ═══════════════════════════════════════════
    // 动画帧 (外部调用，如 Choreographer)
    // ═══════════════════════════════════════════
    private var lastInvalidateMs = 0L

    fun invalidateThrottled() {
        val now = System.currentTimeMillis()
        if (now - lastInvalidateMs < 33L) return
        lastInvalidateMs = now
        glSurfaceView.requestRender()
    }

    fun tickAnimation() {
        tickCameraAnimation()
        tickFling()
        if (!followMode) return
        followOnRobot()
        onFrame?.invoke()
    }

    private fun tickCameraAnimation() {
        if (!animating) return
        val elapsed = System.currentTimeMillis() - animStartTime
        if (elapsed >= animDuration) {
            animating = false
            glSurfaceView.queueEvent {
                renderer.cameraDistance = animTargetDistance
                renderer.cameraPitch = animTargetPitch
                renderer.cameraYaw = animTargetYaw
                renderer.cameraTargetX = animTargetTargetX
                renderer.cameraTargetZ = animTargetTargetZ
                glSurfaceView.requestRender()
            }
            return
        }
        val t = elapsed.toFloat() / animDuration.toFloat()
        val ease = t * t * (3f - 2f * t)
        glSurfaceView.queueEvent {
            renderer.cameraDistance = animStartDistance + (animTargetDistance - animStartDistance) * ease
            renderer.cameraPitch = animStartPitch + (animTargetPitch - animStartPitch) * ease
            renderer.cameraYaw = animStartYaw + (animTargetYaw - animStartYaw) * ease
            renderer.cameraTargetX = animStartTargetX + (animTargetTargetX - animStartTargetX) * ease
            renderer.cameraTargetZ = animStartTargetZ + (animTargetTargetZ - animStartTargetZ) * ease
            glSurfaceView.requestRender()
        }
    }

    fun requestMapRender() {
        glSurfaceView.requestRender()
    }

    /** 将操作投递到 GL 线程执行（用于跨线程安全地修改 renderer 字段） */
    fun queueEvent(action: () -> Unit) {
        glSurfaceView.queueEvent(action)
    }
}
