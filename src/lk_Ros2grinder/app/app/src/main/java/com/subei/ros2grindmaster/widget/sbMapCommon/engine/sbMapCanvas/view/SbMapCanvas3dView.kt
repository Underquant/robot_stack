package com.subei.ros2grindmaster.widget.sbMapCommon.engine.sbMapCanvas.view

import android.content.Context
import android.graphics.*
import android.os.Looper
import android.util.AttributeSet
import android.view.GestureDetector
import android.view.MotionEvent
import android.view.View
import com.subei.ros2grindmaster.widget.sbMapCommon.core.Camera3D
import com.subei.ros2grindmaster.widget.sbMapCommon.core.Mat4
import com.subei.ros2grindmaster.widget.sbMapCommon.core.Vec3
import com.subei.ros2grindmaster.widget.sbMapCommon.engine.sbMapCanvas.render.SbMapCanvas3dRenderer
import com.subei.ros2grindmaster.widget.sbMapCommon.render.MapRenderSource
import com.subei.ros2grindmaster.widget.sbMapCommon.ui.SbMapLoading
import com.subei.ros2grindmaster.widget.sbMapCommon.utils.PendingCellQueue
import com.subei.ros2grindmaster.widget.manager.mapThemeColors
import com.subei.ros2grindmaster.widget.sbMapCommon.model.*
import com.subei.ros2grindmaster.data.model.RobotState
import com.subei.sbtools.common.LogUtils
import java.util.*
import kotlin.math.*

/**
 * 3D 地图视图 — 纯 Canvas 软件渲染，不依赖任何 3D 引擎
 *
 * 与 [SbMapView] API 完全兼容，可无痛替换。
 *
 * 坐标系: X=东, Y=上(高度), Z=北(地图Y轴)
 * 相机: 轨道相机（绕目标旋转）
 * 触摸: 单指旋转视角 / 双指缩放+俯仰+平移
 */
class SbMapCanvas3dView @JvmOverloads constructor(
    context: Context, attrs: AttributeSet? = null, defStyleAttr: Int = 0
) : View(context, attrs, defStyleAttr), MapRenderSource {

    // 圆角裁剪半径（dp -> px 在设置时转换），0 表示不裁剪
    var cornerRadius: Float = 0f

    // 圆角裁剪复用对象，避免 onDraw 中频繁创建
    private val roundedClipPath = Path()
    private val roundedClipRect = RectF()

    // ──────────── 配置 ────────────
    companion object {
        private const val MAX_DIST = 80f
        private const val MIN_DIST = 0.8f
        /** 2D 模式固定俯仰角（接近正上方但略微倾斜以保持方向感） */
        const val TWO_D_PITCH = PI.toFloat() / 2f - 0.02f
        /** 2D 模式整体左转 90°（逆时针）的偏航偏移：按需求"地图默认左转90度就对了"加入 */
        const val TWO_D_LEFT_ROT = PI.toFloat() / 2f
        private const val MIN_RENDER_INTERVAL = 33L
        /** 渲染远平面（必须与 SbMapCanvas3dRenderer.FAR_CLIP * 2 保持一致） */
        const val RENDER_FAR = 160f
        /** 已知区包围盒相对上次适应至少扩展该比例（任一方向）才重新适应相机。
         * 建图中地图逐步长大，若每笔增量都重新适应会导致相机频繁瞬移、整地重建，画面跳动闪烁；
         * 仅显著扩展（仍在当前视野内的小扩展）时保持相机静止。 */
        private const val BOX_RESET_MIN_GROW = 0.25f
    }

    /**
     * 根据当前视角计算动态最小距离
     * 斜视模式下需要更大的最小距离来确保可视区完整
     * @param minVisibleRatio 最小可见比例（0-1），默认为0.2表示至少看到20%的地图
     */
    private fun effectiveMinDist(minVisibleRatio: Double = 0.2): Float {
        if (!tr.valid || mapW <= 0 || mapH <= 0) return MIN_DIST
        
        val sinPitch = maxOf(kotlin.math.sin(camera.pitch.toDouble()), 0.1)
        val mapSizeX = mapW * tr.resolution
        val mapSizeZ = mapH * tr.resolution
        
        // 斜视模式下有效高度被压缩，需要补偿
        val effAreaH = mapSizeZ / sinPitch
        
        val tanHalfFov = SbMapCanvas3dRenderer.TAN_HALF_FOV.toDouble()
        // 计算能看到指定比例地图所需的最小距离
        val minDistForFit = maxOf(effAreaH, mapSizeX) / (2.0 * tanHalfFov) * minVisibleRatio
        
        // 限制最大最小距离：2D模式不超过8倍原始最小距离，3D模式不超过15倍
        val maxMinDist = if (isTwoD) MIN_DIST * 8f else MIN_DIST * 15f
        
        val computed = maxOf(MIN_DIST, minDistForFit.toFloat()).coerceAtMost(maxMinDist)
        
        // 平滑过渡：避免最小距离突然跳变导致渲染不稳定
        val smoothed = if (lastEffectiveMinDist > 0f) {
            lastEffectiveMinDist * 0.7f + computed * 0.3f
        } else {
            computed
        }
        lastEffectiveMinDist = smoothed
        return smoothed
    }
    
    /** 上次计算的有效最小距离，用于平滑过渡 */
    private var lastEffectiveMinDist = 0f

    private var lastRenderTime = 0L
    private var frameTick = 0

    // ──────────── 地图数据 ────────────
    @PublishedApi internal var rawBytes: ByteArray? = null
    @PublishedApi internal var mapW = 0
    @PublishedApi internal var mapH = 0
    @PublishedApi internal var exploredAreaM2: Double = 0.0
    private var lastDataStr = ""

    // 已知 cell（非 unknown）包围盒缓存 + 计数：
    // - applyMapDiff 每笔增量直接扩展包围盒 & 累加面积（O(N)，N=增量条数，通常数百）
    // - resetZoom / computeFitCamera 不再 O(w*h) 全量扫描，直接用缓存包围盒（O(1)）
    // - 全量替换（setMapData/applyFullDiff/invalidateMapBase/clearMap）时重置缓存
    private var knownBox: KnownBox? = null
    /** 已知区域包围盒自上次适应后是否扩展过（applyMapDiff/applySeedDiff 置 true，consume 清零）。
     * 外部只有在此标志为 true 时才重新适应相机，区域内格子值更新不动相机，避免画面跳动闪烁 */
    private var knownBoxExpanded = false
    /** 上次 resetZoom 适应时的已知区包围盒宽/高（单位 cell），用于判断扩展是否显著，
     * 避免每笔增量都重新适应相机（建图中地图逐步长大，小幅扩展仍在当前视野内） */
    private var lastFitBoxW = 0f
    private var lastFitBoxH = 0f
    /** 平滑适应（resetZoom 分帧逼近）状态：Runnable + 目标相机参数。
     * 由 postDelayed 驱动，不置 camAnimator（避免 isInteracting 长时间 true 导致每帧全量重建） */
    private var fitStepper: Runnable? = null
    private var fitGoalX = 0f
    private var fitGoalZ = 0f
    private var fitGoalDist = 0f

    /**
     * 自上次地面缓存重建后经增量更新（applyMapDiff/applyDiff）发生变化的 cell 索引（row*mapW+col）。
     * 渲染器在相机静止、未全量重建时将这批 cell 直接烘焙进地面缓存位图，
     * 替代每笔 WS 增量（建图时约 1Hz）触发整图 quad 重算 —— 消除建图过程中地图闪烁卡顿。
     * 全量替换（setMapData/applyFullDiff/applySeedDiff/invalidateMapBase/clearMap）时清空。
     * 队列内部按位图去重且不装箱，见 [PendingCellQueue]。
     */
    @PublishedApi internal val pendingCellUpdates = PendingCellQueue()

    private data class KnownBox(
        var minCol: Int, var maxCol: Int,
        var minRow: Int, var maxRow: Int,
        var count: Long,
    ) {
        val valid: Boolean get() = maxCol >= 0
        fun reset(w: Int, h: Int) {
            minCol = w; maxCol = -1; minRow = h; maxRow = -1; count = 0L
        }
    }

    // ──────────── 地图加载状态 ────────────
    /** 异步加载令牌，防止旧的加载结果覆盖新加载 */
    private var mapLoadToken = 0
    /** 加载完成回调（可选，供外部弹 Toast 等） */
    var onMapLoadComplete: (() -> Unit)? = null
    /** 加载中 / 加载完成 提示（独立组件，2D/3D 共用） */
    private val mapLoading = SbMapLoading()

    // ──────────── 变换状态 ────────────
    @PublishedApi internal val tr = SbViewTransform()
    @PublishedApi internal var zoom = 1f
    override var theme = mapThemeColors()
        set(value) {
            field = value; themeGen++
            invalidateCellColorCache()
            renderer.refreshPaintsFromTheme()
            mapLoading.refreshPaintsFromTheme(value)
            invalidate()
        }

    /** 主题版本号：主题变更时递增，供各缓存层判断是否需要重新生成 */
    @PublishedApi internal var themeGen = 0
        private set
    val mapTransform: SbViewTransform get() = tr

    /**
     * 从 App 全局主题刷新地图配色。
     * 应在 Activity/Fragment 的 onCreate/onViewCreated 中调用一次，
     * 并在 ThemeManager.addChangeListener 中再次调用。
     */
    fun applyAppTheme() {
        theme = mapThemeColors()
    }

    // ──────────── 3D 相机 ────────────
    @PublishedApi internal var camera = Camera3D()

    // ──────────── 模式 ────────────
    var mode: SbMapMode = SbMapMode.NAVIGATION

    // ──────────── 触摸状态 ────────────
    private enum class TouchAction { NONE, ORBIT, PINCH_ZOOM, PAN }
    private var touchAction = TouchAction.NONE
    private var lastX = 0f
    private var lastY = 0f
    private var pinchStartDist = 0f
    private var pinchStartDistVal = 0f
    private var pinchCenterX = 0f
    private var pinchCenterY = 0f
    private var pinchStartPitch = 0f
    private var pinchPanStartTX = 0f   // 双指平移起点（相机 targetX）
    private var pinchPanStartTZ = 0f   // 双指平移起点（相机 targetZ）
    private var pinchPanCenterX = 0f   // 双指中心起始 X
    private var pinchPanCenterY = 0f   // 双指中心起始 Y
    private var inGesture = false
    // 自定义单击检测（比 GestureDetector 更宽松，避免轻微移动被误判为拖拽而不加点）
    private var tapDownX = 0f
    private var tapDownY = 0f
    private var tapDownTime = 0L
    private var tapMoved = false
    private var suppressNextTap = false
    private val tapSlopSq = 60f * 60f
    // 单指平移触发阈值：小于该位移视为点击抖动，不平移地图、也不取消点击（保证点选加点可靠）
    private val PAN_SLOP = 10f
    private val PAN_SLOP_SQ = PAN_SLOP * PAN_SLOP

    private val gestureDetector by lazy {
        GestureDetector(context, object : GestureDetector.SimpleOnGestureListener() {
            override fun onDoubleTap(e: MotionEvent): Boolean {
                if (pickMode) return false
                // 双击缩放；抑制紧随其后的自定义单击，避免误加点
                suppressNextTap = true
                this@SbMapCanvas3dView.postDelayed({ suppressNextTap = false }, 350L)
                // 2D 下缩小步长，避免视觉跳跃过大
                val factor = if (camera.distance > 12f) dblTapZoomOut else dblTapZoomIn
                val nextDist = camera.distance * factor
                animateCamera(
                    distance = nextDist.coerceIn(effectiveMinDist(), MAX_DIST),
                    pitch = effectivePitch, durationMs = 350L
                )
                return true
            }
        })
    }

    // ── 平滑相机动画 ──
    private var camAnimator: android.animation.ValueAnimator? = null

    /** 渲染器用于交互帧降级的标志：触摸手势中或相机动画中（静止时为 false，可走高质量/缓存路径） */
    val isInteracting: Boolean get() = inGesture || camAnimator != null

    /** 摇杆手动驾驶中：渲染器用更大的 camera target 阈值，避免每帧重建 ground cache 导致闪屏 */
    var isDriving = false

    /** 简化渲染模式（建图测试用）：跳过 ground cache / 增量烘焙 / 节流，每帧全量直接画到 canvas */
    var simpleRenderMode = false

    private fun animateCamera(
        distance: Float = camera.distance,
        targetX: Float = camera.targetX,
        targetZ: Float = camera.targetZ,
        pitch: Float = camera.pitch,
        yaw: Float = camera.yaw,
        durationMs: Long = 400L
    ) {
        camAnimator?.cancel()
        val fromDist = camera.distance; val fromTX = camera.targetX; val fromTZ = camera.targetZ
        val fromPitch = camera.pitch; val fromYaw = camera.yaw

        // 短路径 yaw 插值（Kotlin % 保留被除数符号，负增量需先归一化到 [0,2π)，
        // 否则如 5.5→0 会沿 -5.5 绕远路旋转而非走 +0.78 的短路径）
        val twoPi = 2f * PI.toFloat()
        var deltaYaw = (yaw - fromYaw + PI.toFloat()) % twoPi
        if (deltaYaw < 0f) deltaYaw += twoPi
        deltaYaw -= PI.toFloat()

        val anim = android.animation.ValueAnimator.ofFloat(0f, 1f).apply {
            this.duration = durationMs
            interpolator = android.view.animation.DecelerateInterpolator(1.5f)
            addUpdateListener { a ->
                val t = a.animatedFraction
                camera.distance = fromDist + (distance - fromDist) * t
                camera.targetX = fromTX + (targetX - fromTX) * t
                camera.targetZ = fromTZ + (targetZ - fromTZ) * t
                camera.pitch = fromPitch + (pitch - fromPitch) * t
                camera.yaw = fromYaw + deltaYaw * t
                invalidate()
            }
            addListener(object : android.animation.Animator.AnimatorListener {
                override fun onAnimationStart(animation: android.animation.Animator) {}
                override fun onAnimationEnd(animation: android.animation.Animator) {
                    // 动画结束后恢复正常静止态：清除标志，使地面缓存用高质量 subDiv
                    // 与 2.2x 裁剪重算一次（否则 isInteracting 永久为 true，地面永远低精度/窄裁剪）
                    camAnimator = null
                    renderer.invalidateGround()
                    invalidate()  // 必须触发重绘，否则 groundDirty 不会生效
                }
                override fun onAnimationCancel(animation: android.animation.Animator) {
                    camAnimator = null
                    renderer.invalidateGround()
                    invalidate()
                }
                override fun onAnimationRepeat(animation: android.animation.Animator) {}
            })
            start()
        }
        camAnimator = anim
    }

    // ──────────── 回调 ────────────
    var onMapClicked: ((wx: Double, wy: Double) -> Unit)? = null

    // ──────────── 机器人 ────────────
    override var robotX = 0.0
    override var robotY = 0.0
    override var robotAngle = 0.0
    override var showRobot = true
    /**
     * 是否驱动机器人动效连续重绘（建图页开启）。
     *
     * 呼吸辉光由 frameTick 驱动，只在有 invalidate 时才前进；建图中 WS 增量约 2Hz，
     * 不额外泵帧的话光环会一顿一顿。开启后以 ~30fps 自驱动，地面层仍复用缓存，开销很小。
     */
    var animateRobot = false
    /** Activity 同步：机器人坐标是否已收到真实定位（非默认 0 初始值），用于适应包围盒与机器人渲染判空 */
    var hasRealRobotPos = false
    override val robotTrail = mutableListOf<Pair<Double, Double>>()

    /** 地图区域背景透明：onDraw 不再绘制主题底色，露出宿主卡片背景 */
    var transparentBackground = false

    // ──────────── 导航 ────────────
    override var navGoalX: Double? = null
    override var navGoalY: Double? = null
    override var navOriginX: Double? = null
    override var navOriginY: Double? = null

    private val _navPath = mutableListOf<Pair<Double, Double>>()
    override val navPath: List<Pair<Double, Double>>
        get() = if (_navPath.isNotEmpty()) _navPath else buildFallbackNavPath()
    override val showNavGoal: Boolean get() = navGoalX != null && navGoalY != null
    override val showNavPath: Boolean get() = navPath.isNotEmpty()
    override val showNavOrigin: Boolean get() = navOriginX != null && navOriginY != null

    /**
     * 设置导航路径（世界坐标点序列）；元素可为 null 表示段边界（障碍处断开），
     * 传空列表等效于清除
     */
    fun setNavPath(points: List<Pair<Double, Double>>) {
        _navPath.clear(); _navPath.addAll(points); invalidate()
    }
    fun clearNavPath() { _navPath.clear(); invalidate() }

    private fun buildFallbackNavPath(): List<Pair<Double, Double>> {
        return if (navOriginX != null && navOriginY != null && navGoalX != null && navGoalY != null) {
            listOf(navOriginX!! to navOriginY!!, navGoalX!! to navGoalY!!)
        } else emptyList()
    }

    // ──────────── 预设视角 ────────────
    /** 预设视角枚举 */
    enum class CameraPreset(
        val shortLabel: String,  // 工具条按钮用的名称（两字），避免文字过长
        val pitch: Float,      // 俯仰角
        val yaw: Float,        // 水平旋转
        val distance: Float    // 距离（<=0 表示保持当前距离）
    ) {
        TOP_DOWN("俯视", PI.toFloat() / 2f - 0.02f, -PI.toFloat() / 4f, 0f),
        ISOMETRIC("斜视", PI.toFloat() / 4f, -PI.toFloat() / 4f, 0f),
        FRONT("前视", 0.65f, -PI.toFloat() / 2f, 0f),
        BACK("后视", 0.65f, PI.toFloat() / 2f, 0f),
        LEFT("左视", 0.65f, 0f, 0f),
        RIGHT("右视", 0.65f, PI.toFloat(), 0f),
        OVERVIEW("全景", PI.toFloat() / 3f, -PI.toFloat() / 4f, 30f);

        companion object {
            val VALUES = values()
        }
    }

    /** 当前激活的预设视角，null 表示自由视角 */
    var currentPreset: CameraPreset? = null
        private set

    /** 切换到指定预设视角（平滑动画） */
    fun switchToPreset(preset: CameraPreset) {
        currentPreset = preset
        current2DDirection = null
        val dist = if (preset.distance > 0f) preset.distance else camera.distance
        val (tx, tz) = resolvePresetTarget()
        animateCamera(
            distance = dist,
            targetX = tx, targetZ = tz,
            pitch = preset.pitch, yaw = preset.yaw,
            durationMs = 500L
        )
    }

    // ── 2D 方向预设（仅在 2D 模式使用）──
    /** 2D 四方向 */
    enum class TwoDDirection(val shortLabel: String, val yaw: Float) {
        NORTH("正北", -PI.toFloat() / 2f),
        EAST("正东", 0f),
        SOUTH("正南", PI.toFloat() / 2f),
        WEST("正西", PI.toFloat());

        companion object { val VALUES = values() }
    }

    /** 当前 2D 方向（默认正北） */
    var current2DDirection: TwoDDirection? = TwoDDirection.NORTH
        private set

    /** 循环切换视角：2D 切 4 方向 / 3D 切 7 预设 */
    fun cyclePreset() {
        if (isTwoD) {
            val list = TwoDDirection.VALUES
            val idx = if (current2DDirection != null) {
                (list.indexOf(current2DDirection) + 1) % list.size
            } else 0
            val dir = list[idx]
            current2DDirection = dir; currentPreset = null
            animateCamera(pitch = TWO_D_PITCH, yaw = dir.yaw, durationMs = 350L)
        } else {
            val list = CameraPreset.VALUES
            val idx = if (currentPreset != null) {
                (list.indexOf(currentPreset) + 1) % list.size
            } else 0
            switchToPreset(list[idx])
        }
    }

    /** 循环切换视角（反向）：2D 切 4 方向 / 3D 切 7 预设（与 GL 引擎 presetPrev 行为一致） */
    fun cyclePresetBack() {
        if (isTwoD) {
            val list = TwoDDirection.VALUES
            val idx = if (current2DDirection != null) {
                (list.indexOf(current2DDirection) - 1 + list.size) % list.size
            } else list.size - 1
            val dir = list[idx]
            current2DDirection = dir; currentPreset = null
            animateCamera(pitch = TWO_D_PITCH, yaw = dir.yaw, durationMs = 350L)
        } else {
            val list = CameraPreset.VALUES
            val idx = if (currentPreset != null) {
                (list.indexOf(currentPreset) - 1 + list.size) % list.size
            } else list.size - 1
            switchToPreset(list[idx])
        }
    }

    /** 获取当前视角名称（2D 为 北/东/南/西，3D 为 俯视/斜视/…；自由视角返回 null） */
    fun presetLabel(): String? = if (isTwoD) current2DDirection?.shortLabel else currentPreset?.shortLabel

    /** 目标点：如果开启了跟随模式则跟踪机器人，否则保持当前相机中心 */
    private fun resolvePresetTarget(): Pair<Float, Float> {
        return if (followMode && tr.valid) {
            robotX.toFloat() to robotY.toFloat()
        } else {
            camera.targetX to camera.targetZ
        }
    }

    // ──────────── 视角锁定 ────────────
    /** 视角锁定：锁定后触摸手势不改变相机（仍可点选地图） */
    var viewLocked = false

    /** 视角锁定状态变化回调 */
    var onViewLockChanged: ((Boolean) -> Unit)? = null

    /** 切换视角锁定 */
    fun toggleViewLock() {
        viewLocked = !viewLocked
        onViewLockChanged?.invoke(viewLocked)
        invalidate()
    }

    // ──────────── 2D/3D 切换 ────────────
    /** 是否处于 2D 俯视模式（默认 2D） */
    var isTwoD = true
        private set

    /** 当前模式的俯仰角（2D 固定俯角，3D 用当前值） */
    private val effectivePitch: Float get() = if (isTwoD) TWO_D_PITCH else camera.pitch
    /** 当前模式的偏航角 */
    private val effectiveYaw: Float get() = if (isTwoD) (current2DDirection?.yaw ?: TwoDDirection.NORTH.yaw) else camera.yaw
    /** 2D 缩放阻尼系数 */
    private val zoomDamp: Float get() = if (isTwoD) 0.4f else 0.7f
    /** 2D 双击缩放因子（放大/缩小） */
    private val dblTapZoomOut: Float get() = if (isTwoD) 0.65f else 0.6f
    private val dblTapZoomIn: Float get() = if (isTwoD) 1.55f else 1.6f

    /** 维度切换回调 */
    var onDimensionChanged: ((Boolean) -> Unit)? = null

    /** 3D 模式时的相机状态暂存（进入 2D 前保存） */
    private var saved3DDist = 18f
    private var saved3DPitch = PI.toFloat() / 4.5f
    private var saved3DYaw = -PI.toFloat() / 4f
    private var saved3DTargetX = 0f
    private var saved3DTargetZ = 0f

    /** 切换 2D/3D 模式 */
    fun toggle2D3D() {
        renderer.invalidateGround()
        if (isTwoD) {
            switchTo3D()
        } else {
            switchTo2D()
        }
    }

    /** 切换到 2D 模式 */
    fun switchTo2D() {
        if (isTwoD) return
        // 保存当前 3D 状态
        saved3DDist = camera.distance
        saved3DPitch = camera.pitch
        saved3DYaw = camera.yaw
        saved3DTargetX = camera.targetX
        saved3DTargetZ = camera.targetZ

        isTwoD = true
        currentPreset = null
        current2DDirection = TwoDDirection.NORTH
        onDimensionChanged?.invoke(true)

        animateCamera(
            distance = saved3DDist.coerceIn(effectiveMinDist(), MAX_DIST),
            targetX = saved3DTargetX, targetZ = saved3DTargetZ,
            pitch = TWO_D_PITCH, yaw = TwoDDirection.NORTH.yaw,
            durationMs = 400L
        )
    }

    /** 切换回 3D 模式（默认斜视视角，让用户立刻感知到立体透视） */
    fun switchTo3D() {
        if (!isTwoD) return
        isTwoD = false
        current2DDirection = null
        onDimensionChanged?.invoke(false)

        val preset = CameraPreset.ISOMETRIC
        currentPreset = preset
        
        // 2D切换到3D斜视模式时，需要重新计算适合斜视视角的相机距离
        // 斜视视角下沿视线深度的可见范围被压缩，需要更大的距离
        val (tx, tz) = resolvePresetTarget()
        var dist = if (preset.distance > 0f) preset.distance else saved3DDist.coerceIn(effectiveMinDist(), MAX_DIST)
        
        // 如果有可行走区域数据，重新计算适合斜视视角的距离
        if (tr.valid) {
            val tanHalfFov = SbMapCanvas3dRenderer.TAN_HALF_FOV.toDouble()
            val sinPitch = maxOf(kotlin.math.sin(preset.pitch.toDouble()), 0.25)
            // 使用当前地图尺寸估算需要的距离
            val mapSizeX = tr.mapW * tr.resolution
            val mapSizeZ = tr.mapH * tr.resolution
            val effAreaH = mapSizeZ / sinPitch
            val computedDist = maxOf(effAreaH, mapSizeX) / (2.0 * tanHalfFov) * 1.1
            dist = computedDist.toFloat().coerceIn(effectiveMinDist(), MAX_DIST)
        }
        
        animateCamera(
            distance = dist,
            targetX = tx, targetZ = tz,
            pitch = preset.pitch, yaw = preset.yaw,
            durationMs = 400L
        )
    }

    // ──────────── 跟随模式 ────────────
    /** 是否开启跟随模式 — 以机器人位置为中心 */
    var followMode = false

    /** 跟随模式状态变化回调 */
    var onFollowModeChanged: ((Boolean) -> Unit)? = null

    /** 在不改变距离的情况下跟随机器人位置 */
    fun followOnRobot() {
        if (!tr.valid) return
        camera.targetX = robotX.toFloat()
        camera.targetZ = robotY.toFloat()
    }

    /** 切换跟随模式 */
    fun toggleFollowMode() {
        followMode = !followMode
        onFollowModeChanged?.invoke(followMode)
        if (followMode) followOnRobot()
        invalidate()
    }

    /** 一键切换到跟随 + 指定视角 */
    fun followWithPreset(preset: CameraPreset) {
        followMode = true
        onFollowModeChanged?.invoke(true)
        switchToPreset(preset)
    }

    // ──────────── SLAM 选点 ────────────
    /** 选点模式：显示十字准星叠加层，工具栏自动隐藏 */
    var pickMode: Boolean = false
        set(value) {
            if (field == value) return
            field = value
            invalidate()
        }
    /**
     * 区域绘制模式：单指专用于「点按加点」（不平移地图、不取消点击），
     * 双指仍负责缩放/平移。进入时锁定 2D 俯视，保证点按稳定、坐标反算准确。
     */
    var areaDrawingMode: Boolean = false
        set(value) {
            if (field == value) return
            field = value
            if (value && !isTwoD) {
                // 进入绘制：锁定 2D 俯视，避免 3D 轨道导致点按加点不可靠
                isTwoD = true
                currentPreset = null
                animateCamera(
                    pitch = TWO_D_PITCH,
                    yaw = current2DDirection?.yaw ?: TwoDDirection.NORTH.yaw,
                    durationMs = 300L
                )
            }
            invalidate()
        }

    // ──────────── 标注点/区域 ────────────
    override val markers = mutableListOf<SbMapMarker>()
    override val areas = mutableListOf<SbMapArea>()

    fun addMarker(marker: SbMapMarker) { markers.add(marker) }
    fun addArea(area: SbMapArea) { areas.add(area) }
    fun clearAreas() { areas.clear() }

    // ──────────────────────────────────
    // 公开 API（与 SbMapView 兼容）
    // ──────────────────────────────────

    /**
     * 设置全量地图数据（异步解析，显示加载中进度，完成后提示）。
     *
     * @param fitCamera 提交数据后是否按包围盒重新适应相机（重置视角/缩放）。
     *   建图过程中 WS 全量帧触发的底图刷新只改变栅格范围，必须传 false 保持用户当前
     *   视角 —— 否则每次扩界都重适应一次，画面看起来一顿一顿地"跳"。
     *   首次加载、手动刷新、切换到已保存地图时传 true。
     */
    fun setMapData(data: SbGridMapData, fitCamera: Boolean = true) {
        if (!data.available || data.width <= 0 || data.height <= 0) {
            rawBytes = null; invalidate(); return
        }
        // 去重指纹用整串内容（长度 + String.hashCode，后者在 String 内部缓存），
        // 原先只取 Base64 前 80 字符：同一张大地图局部重绘后前缀不变，会被误判为未变化而跳过更新。
        val ds = "${data.width}x${data.height}|${data.originX}|${data.originY}|${data.resolution}|" +
                "${data.data.length}|${data.data.hashCode()}"
        if (ds == lastDataStr && tr.valid) return
        // 必须在主线程进入，避免子线程直接操作视图
        if (Looper.myLooper() != Looper.getMainLooper()) {
            post { setMapData(data, fitCamera) }
            return
        }

        val token = ++mapLoadToken
        val w = data.width; val h = data.height
        val ox = data.originX; val oy = data.originY; val res = data.resolution
        val raw = data.data

        // 进入加载态
        mapLoading.begin()
        invalidate()

        Thread {
            try {
                // 大地图 Base64 解码本身需要数十毫秒以上，先给一个起始进度，
                // 避免加载条长时间停在 begin() 的初始值
                reportProgress(token, 5)
                val bytes = Base64.getDecoder().decode(raw)
                if (bytes.size < w * h) { postLoadError(token); return@Thread }
                reportProgress(token, 10)

                // 单次遍历：统计可行走 cell 数 + 可行走区域包围盒
                // （同时用于「已探索面积」与「拟合相机居中」，省去重复全量扫描）
                //
                // 按行遍历：内层只用行基址 + 列偏移，避免原先逐 cell 的 `i % w` / `i / w`
                // ——大地图（2000×2000 = 400 万格）上两次整除是主要开销之一。
                // 已知判定直接用有符号字节 `!= -1`（无符号 255 即 -1），省掉 `and 0xFF`。
                var knownCells = 0L
                var minCol = w; var maxCol = -1
                var minRow = h; var maxRow = -1
                val total = w.toLong() * h
                var base = 0
                for (row in 0 until h) {
                    var rowKnown = false
                    val rowEnd = base + w
                    var i = base
                    while (i < rowEnd) {
                        if (bytes[i].toInt() != -1) {
                            knownCells++
                            val col = i - base
                            if (col < minCol) minCol = col
                            if (col > maxCol) maxCol = col
                            rowKnown = true
                        }
                        i++
                    }
                    if (rowKnown) {
                        if (row < minRow) minRow = row
                        if (row > maxRow) maxRow = row
                    }
                    if ((base and 0x3FFFF) < w) {
                        reportProgress(token, 10 + (base.toLong() * 50 / total).toInt())
                    }
                    base = rowEnd
                }
                val explored = knownCells * res * res
                // 提交主线程时一并传递包围盒结果，避免主线程再次 O(w*h) 扫描
                val cachedBox = KnownBox(minCol, maxCol, minRow, maxRow, knownCells)
                LogUtils.d("SbMapCanvas3dView", "setMapData: ${w}x${h}, bytes=${bytes.size}, knownCells=$knownCells, explored=${"%.1f".format(explored)} m²")
                if (knownCells == 0L) {
                    LogUtils.w("SbMapCanvas3dView", "setMapData: 栅格数据全为未知(-1)，可行走区不会显示")
                }
                reportProgress(token, 60)

                // 计算拟合相机参数（仅读取传入的 bytes，不触碰主线程字段）
                // 与“适应”一致：2D 用俯视正北，3D 保留当前俯仰角与朝向。
                // fitCamera=false（建图实时刷新底图）时不计算、不应用，保持当前视角不动。
                val fit = if (fitCamera) {
                    computeFitFromBounds(minCol, maxCol, minRow, maxRow, w, h, ox, oy, res, effectivePitch, effectiveYaw)
                } else null

                // 切回主线程提交结果
                post {
                    if (token != mapLoadToken) return@post
                    rawBytes = bytes; mapW = w; mapH = h
                    exploredAreaM2 = explored
                    knownBox = cachedBox
                    tr.originX = ox; tr.originY = oy; tr.resolution = res
                    tr.mapW = w; tr.mapH = h; tr.valid = true
                    if (fit != null) {
                        camera.targetX = fit.targetX; camera.targetZ = fit.targetZ
                        camera.distance = fit.distance; camera.pitch = fit.pitch; camera.yaw = fit.yaw
                    }
                    lastDataStr = ds
                    pendingCellUpdates.clear()  // 全量数据已含最新值
                    renderer.invalidateGround()
                    mapLoading.complete()
                    onMapLoadComplete?.invoke()
                    invalidate()
                    // 1.5s 后清除“完成”提示
                    postDelayed({ mapLoading.clear(); invalidate() }, 1500L)
                }
            } catch (e: Exception) {
                postLoadError(token)
            }
        }.start()
    }

    /** 上报加载进度（主线程节流刷新） */
    private fun reportProgress(token: Int, p: Int) {
        if (!mapLoading.shouldReport(p)) return
        post {
            if (token != mapLoadToken) return@post
            mapLoading.setProgress(p)
            invalidate()
        }
    }

    /** 加载失败：退出加载态 */
    private fun postLoadError(token: Int) {
        post {
            if (token != mapLoadToken) return@post
            mapLoading.fail()
            invalidate()
        }
    }

    /** 增量更新 */
    fun applyMapDiff(changed: List<List<Int>>, ox: Double? = null, oy: Double? = null) {
        val bytes = rawBytes ?: return
        val w = mapW
        if (w <= 0) return

        // 简化渲染模式：保持第一帧 origin 不变，增量帧只更新 cell 内容，避免 origin 漂移导致地图跳位闪屏
        val box = knownBox
        var addedCells = 0L
        for ((idx, value) in changed) {
            if (idx !in bytes.indices) continue
            val oldV = bytes[idx].toInt() and 0xFF
            val oldKnown = oldV != 0xFF
            bytes[idx] = value.toByte()
            pendingCellUpdates.add(idx)
            val newV = value and 0xFF
            val newKnown = newV != 0xFF
            if (newKnown) {
                if (!oldKnown) addedCells++
                if (box != null) {
                    val col = idx % w
                    val row = idx / w
                    if (col < box.minCol) { box.minCol = col; knownBoxExpanded = true }
                    if (col > box.maxCol) { box.maxCol = col; knownBoxExpanded = true }
                    if (row < box.minRow) { box.minRow = row; knownBoxExpanded = true }
                    if (row > box.maxRow) { box.maxRow = row; knownBoxExpanded = true }
                }
            }
        }
        if (box != null && addedCells > 0) {
            box.count += addedCells
            exploredAreaM2 = box.count * tr.resolution * tr.resolution
        }
        lastDataStr = ""
        invalidateThrottled()
    }

    /** 作废当前底图：清空 rawBytes 与坐标系，等待下一次全量替换/增量重建 */
    fun invalidateMapBase() {
        rawBytes = null
        tr.valid = false
        exploredAreaM2 = 0.0
        lastDataStr = ""
        knownBox = null
        knownBoxExpanded = false
        pendingCellUpdates.clear()
        renderer.invalidateGround()
        invalidate()
    }

    /**
     * 全量地图替换。
     *
     * 适用场景：传入**已经填充好完整真实地图 bytes**的情况（如建图中 full 信号触发 HTTP 拉取完整地图后调用，
     * 或导航页加载已保存命名地图）。内部按行做一次单遍扫描统计 knownBox，保证包围盒 100% 正确；
     * 后续适应、尺寸卡片都直接走 O(1) 缓存路径。
     *
     * 统计是 O(w*h) 全图扫描（整图 2000×2000 = 400 万格），跑在后台线程、结果回主线程提交
     * （与 [setMapData] 同一套 token 机制）。因此**依赖新 knownBox 的取景必须写进 [onApplied]**，
     * 不能在调用后紧跟 resetZoom/recenterOnRobot —— 那时包围盒还是上一份地图的。
     *
     * 不适用场景：调用方先创建全 unknown 空白 ByteArray + 只填了 changed 小量增量后再调本函数（建图首次增量）。
     * 这种场景下统计出的 knownBox 会是"小量 cell 圆点"的极小包围盒，导致适应画面圆点化——应改用 [applySeedDiff]。
     */
    fun applyFullDiff(
        bytes: ByteArray, w: Int, h: Int, ox: Double, oy: Double, res: Double,
        onApplied: (() -> Unit)? = null
    ) {
        if (w <= 0 || h <= 0) return
        val token = ++mapLoadToken  // 取消任何未完成的异步加载（含 setMapData），防止旧数据覆盖
        val len = minOf(bytes.size, w * h)
        Thread {
            // 单次按行遍历：统计已知 cell 数 + 可行走/障碍区包围盒。
            // 行基址推进，内层不再逐 cell 做 `idx % w` / `idx / w`（大地图上的主要开销）；
            // 已知判定用有符号字节 `!= -1`（无符号 255 即 -1）。
            var knownCells = 0L
            var minCol = w; var maxCol = -1
            var minRow = h; var maxRow = -1
            var base = 0
            var row = 0
            while (base < len) {
                val rowEnd = minOf(base + w, len)
                var rowKnown = false
                var i = base
                while (i < rowEnd) {
                    if (bytes[i].toInt() != -1) {
                        knownCells++
                        val col = i - base
                        if (col < minCol) minCol = col
                        if (col > maxCol) maxCol = col
                        rowKnown = true
                    }
                    i++
                }
                if (rowKnown) {
                    if (row < minRow) minRow = row
                    if (row > maxRow) maxRow = row
                }
                base = rowEnd
                row++
            }
            val box = if (maxCol >= 0) KnownBox(minCol, maxCol, minRow, maxRow, knownCells) else null
            val explored = knownCells * res * res
            post {
                if (token != mapLoadToken) return@post
                rawBytes = bytes
                mapW = w
                mapH = h
                tr.originX = ox
                tr.originY = oy
                tr.resolution = res
                tr.mapW = w
                tr.mapH = h
                tr.valid = true
                lastDataStr = ""
                exploredAreaM2 = explored
                knownBox = box
                knownBoxExpanded = false  // 全量替换：是否适应由外部按布局是否变化决定
                pendingCellUpdates.clear()  // 全量数据已含最新值，清空待烘焙的增量
                renderer.invalidateGround()
                invalidate()
                onApplied?.invoke()
            }
        }.apply { name = "SbMapFullDiffScan"; isDaemon = true }.start()
    }

    /**
     * 建图首增量专用：先创建全 unknown 空白底图，再写入小量 changed 增量，
     * 并**基于 changed 中已变为 known 的 cell（而不是扫全图）直接统计 knownBox**。
     *
     * 建图早期的 1~30 秒 changed 只有数百条 cell 索引，这里直接 O(|changed|) 扫完统计包围盒，
     * 避免把空白 unknown 底图喂给 applyFullDiff 造成"圆点化"错误包围盒；
     * 也避免 applyFullDiff 扫几十万 unknown cell 浪费 CPU（4 路循环也要跑 ~百万次比较）。
     *
     * exploredAreaM2 与左上角尺寸卡片"面积 m²"字段严格一致。
     */
    fun applySeedDiff(changed: List<List<Int>>, w: Int, h: Int, ox: Double, oy: Double, res: Double) {
        val size = w * h
        if (size <= 0) return
        val bytes = ByteArray(size) { -1 }
        var knownCells = 0L
        var minCol = w; var maxCol = -1
        var minRow = h; var maxRow = -1
        for ((idx, value) in changed) {
            if (idx !in bytes.indices) continue
            val newV = value and 0xFF
            val newKnown = newV != 0xFF
            bytes[idx] = value.toByte()
            if (newKnown) {
                knownCells++
                val col = idx % w
                val row = idx / w
                if (col < minCol) minCol = col
                if (col > maxCol) maxCol = col
                if (row < minRow) minRow = row
                if (row > maxRow) maxRow = row
            }
        }
        ++mapLoadToken
        rawBytes = bytes
        mapW = w; mapH = h
        tr.originX = ox; tr.originY = oy; tr.resolution = res
        tr.mapW = w; tr.mapH = h; tr.valid = true
        lastDataStr = ""
        exploredAreaM2 = knownCells * res * res
        knownBox = if (maxCol >= 0) KnownBox(minCol, maxCol, minRow, maxRow, knownCells) else null
        knownBoxExpanded = true  // 首帧种子：需要适应一次建立初始视野
        pendingCellUpdates.clear()
        renderer.invalidateGround()
        invalidate()
    }

    /** 判断传入的地图布局（尺寸/原点/分辨率）与当前底图是否一致。
     * 一致时全量替换只更新数据、不重置相机，避免建图全量刷新瞬间画面跳动闪烁 */
    fun isSameLayout(w: Int, h: Int, ox: Double, oy: Double, res: Double): Boolean =
        tr.valid && tr.mapW == w && tr.mapH == h &&
            abs(tr.originX - ox) < 1e-6 && abs(tr.originY - oy) < 1e-6 && abs(tr.resolution - res) < 1e-9

    /**
     * 消费「已知区域包围盒扩展」标志：自上次调用后包围盒是否扩展过。
     * 只有扩展达到显著程度（相对上次 resetZoom 适应的包围盒，任一方向增长 ≥ [BOX_RESET_MIN_GROW]）
     * 才返回 true 并清零标志，外部据此决定是否重新适应相机；
     * 区域内格子值更新、以及仍处于当前视野内的小幅扩展均返回 false，不动相机，避免画面跳动闪烁。
     */
    fun consumeKnownBoxExpanded(): Boolean {
        val v = knownBoxExpanded
        knownBoxExpanded = false
        if (!v) return false
        val box = knownBox ?: return false
        // 相对上次适应基准：任一方向扩展超过阈值才算"显著"，需要重新适应视口显示新区域
        if (lastFitBoxW > 0f) {
            val w = (box.maxCol - box.minCol + 1).toFloat()
            val h = (box.maxRow - box.minRow + 1).toFloat()
            if (w < lastFitBoxW * (1f + BOX_RESET_MIN_GROW) &&
                h < lastFitBoxH * (1f + BOX_RESET_MIN_GROW)
            ) {
                return false
            }
        }
        return true
    }

    fun applyDiff(diff: SbMapDiff) {
        if (diff.full) {
            // 全量替换：从 changed 构造完整字节数组
            val size = diff.w * diff.h
            if (size <= 0 || diff.cellCount == 0) {
                rawBytes = null; lastDataStr = ""; tr.valid = false
                renderer.invalidateGround(); invalidate(); return
            }
            val bytes = ByteArray(size) { -1 }
            diff.forEachCell { idx, value ->
                if (idx in bytes.indices) bytes[idx] = value.toByte()
            }
            applyFullDiff(bytes, diff.w, diff.h, diff.ox, diff.oy, diff.res)
            return
        }
        val bytes = rawBytes ?: return
        val box = knownBox
        var addedCells = 0L
        diff.forEachCell { idx, value ->
            if (idx !in bytes.indices) return@forEachCell
            val oldV = bytes[idx].toInt() and 0xFF
            val oldKnown = oldV != 0xFF
            bytes[idx] = value.toByte()
            pendingCellUpdates.add(idx)
            val newV = value and 0xFF
            val newKnown = newV != 0xFF
            if (newKnown) {
                if (!oldKnown) addedCells++
                if (box != null) {
                    val col = idx % mapW
                    val row = idx / mapW
                    if (col < box.minCol) box.minCol = col
                    if (col > box.maxCol) box.maxCol = col
                    if (row < box.minRow) box.minRow = row
                    if (row > box.maxRow) box.maxRow = row
                }
            }
        }
        if (box != null && addedCells > 0) {
            box.count += addedCells
            exploredAreaM2 = box.count * tr.resolution * tr.resolution
        }
        lastDataStr = ""
        // 增量更新：变化的 cell 由渲染器逐格烘焙进地面缓存，不再整图重建（避免闪烁卡顿）
        invalidateThrottled()
    }

    fun clearMap() {
        rawBytes = null; lastDataStr = ""
        exploredAreaM2 = 0.0
        knownBox = null
        knownBoxExpanded = false
        pendingCellUpdates.clear()
        tr.valid = false
        // 取消进行中的异步加载
        mapLoadToken++; mapLoading.clear()
        renderer.invalidateGround()
        invalidate()
    }

    /** 以机器人为中心（平滑动画） */
    fun recenterOnRobot() {
        if (!tr.valid) return
        if (isTwoD) {
            currentPreset = null
            current2DDirection = TwoDDirection.NORTH
            animateCamera(
                targetX = robotX.toFloat(), targetZ = robotY.toFloat(),
                pitch = TWO_D_PITCH, yaw = TwoDDirection.NORTH.yaw, durationMs = 500L
            )
        } else {
            currentPreset = null
            current2DDirection = null
            animateCamera(
                targetX = robotX.toFloat(), targetZ = robotY.toFloat(),
                distance = 10f, pitch = 0.9f,
                durationMs = 500L
            )
        }
    }

    fun canvasToWorld(screenX: Float, screenY: Float): Pair<Double, Double>? {
        if (width <= 0 || height <= 0) return null

        // 2D 俯视模式快速路径：直接线性映射，避免射线求交在 pitch≈PI/2 时的浮点精度损失
        if (isTwoD && tr.valid) {
            val fovY = SbMapCanvas3dRenderer.FOV
            val tanHalfFov = SbMapCanvas3dRenderer.TAN_HALF_FOV
            val aspect = width.toFloat() / height.coerceAtLeast(1).toFloat()
            // NDC: [-1, 1]，Y 翻转（屏幕 Y↓ → NDC Y↑）
            val ndcX = (screenX / width) * 2f - 1f
            val ndcY = 1f - (screenY / height) * 2f
            // 相机距离地面 ≈ distance，每个 NDC 单位对应的水平距离（米）
            val worldScaleV = camera.distance * tanHalfFov       // 垂直方向
            val worldScaleH = worldScaleV * aspect                // 水平方向
            // 屏幕轴向与 build2DViewMatrix 保持一致（避免 2D 下渲染与取点镜像）:
            //   屏幕右 = (-sin(yaw), 0, -cos(yaw))
            //   屏幕上 = (cos(yaw), 0, -sin(yaw))
            // yaw 需叠加与 build2DViewMatrix 相同的"左转 90°"偏移
            val yaw2 = camera.yaw + TWO_D_LEFT_ROT
            val cosYaw = cos(yaw2); val sinYaw = sin(yaw2)
            val srX = -sinYaw; val srZ = -cosYaw
            val suX = cosYaw;  val suZ = -sinYaw
            val worldX = camera.targetX + ndcX * worldScaleH * srX + ndcY * worldScaleV * suX
            val worldZ = camera.targetZ + ndcX * worldScaleH * srZ + ndcY * worldScaleV * suZ
            return Pair(worldX.toDouble(), worldZ.toDouble())
        }

        val w = width.toFloat(); val h = height.toFloat()
        val ndcX = (screenX / w) * 2f - 1f
        val ndcY = 1f - (screenY / h) * 2f
        val aspect = w / h.coerceAtLeast(1f)
        val invProj = invertPerspective(SbMapCanvas3dRenderer.FOV, aspect, 0.1f, RENDER_FAR)
        val invView = invertView()
        val nearH = transformH(invProj, ndcX, ndcY, -1f, 1f)
        val farH = transformH(invProj, ndcX, ndcY, 1f, 1f)
        val nWorld = transformH(invView, nearH[0], nearH[1], nearH[2], nearH[3])
        val fWorld = transformH(invView, farH[0], farH[1], farH[2], farH[3])
        val pNear = Vec3(nWorld[0] / nWorld[3], nWorld[1] / nWorld[3], nWorld[2] / nWorld[3])
        val pFar = Vec3(fWorld[0] / fWorld[3], fWorld[1] / fWorld[3], fWorld[2] / fWorld[3])
        val dir = (pFar - pNear).normalize()
        if (abs(dir.y) < 1e-6f) return null
        val t = -pNear.y / dir.y
        if (t < 0f) return null
        val hit = pNear + dir * t
        return Pair(hit.x.toDouble(), hit.z.toDouble())
    }

    /** 矩阵乘以齐次向量 (x,y,z,w)，返回 4 分量（不除 w），供反投影使用 */
    private fun transformH(m: Mat4, x: Float, y: Float, z: Float, w: Float): FloatArray {
        val d = m.data()
        return floatArrayOf(
            d[0] * x + d[4] * y + d[8] * z + d[12] * w,
            d[1] * x + d[5] * y + d[9] * z + d[13] * w,
            d[2] * x + d[6] * y + d[10] * z + d[14] * w,
            d[3] * x + d[7] * y + d[11] * z + d[15] * w
        )
    }

    fun calcCrosshairWorld(): Pair<Double, Double>? {
        if (!tr.valid) return null
        // 2D 俯视模式：十字准星 = 相机目标点（屏幕中心映射到地面 Y=0 平面）
        return Pair(camera.targetX.toDouble(), camera.targetZ.toDouble())
    }

    /** 将相机目标限制在地图范围内，防止平移超出边界导致背景闪烁 */
    private fun clampTargetToMap() {
        if (!tr.valid || mapW <= 0 || mapH <= 0) return
        val halfW = mapW * tr.resolution / 2.0
        val halfH = mapH * tr.resolution / 2.0
        val cx = tr.originX + halfW
        val cz = tr.originY + halfH
        camera.targetX = camera.targetX.coerceIn(
            (cx - halfW * 0.95).toFloat(),
            (cx + halfW * 0.95).toFloat()
        )
        camera.targetZ = camera.targetZ.coerceIn(
            (cz - halfH * 0.95).toFloat(),
            (cz + halfH * 0.95).toFloat()
        )
    }

    // ── 20 级等百分比缩放：级别 0=最近(MIN_DIST)，级别 19=最远(MAX_DIST) ──
    private val ZOOM_LEVELS = 20
    private val ZOOM_RATIO = (MAX_DIST / MIN_DIST).pow(1f / (ZOOM_LEVELS - 1))

    private fun distanceToLevel(dist: Float): Int =
        (ln(dist / MIN_DIST) / ln(ZOOM_RATIO) + 0.5f).toInt().coerceIn(0, ZOOM_LEVELS - 1)

    private fun levelToDistance(level: Int): Float =
        (MIN_DIST * ZOOM_RATIO.pow(level.toFloat())).coerceIn(MIN_DIST, MAX_DIST)

    fun zoomIn() {
        val curLevel = distanceToLevel(camera.distance)
        if (curLevel <= 0) return
        val nextDist = levelToDistance(curLevel - 1)
        val (_, newTX, newTZ) = computeZoomDist(nextDist)
        animateCamera(distance = nextDist, targetX = newTX, targetZ = newTZ, durationMs = 250L)
    }
    fun zoomOut() {
        val curLevel = distanceToLevel(camera.distance)
        if (curLevel >= ZOOM_LEVELS - 1) return
        val nextDist = levelToDistance(curLevel + 1)
        val (_, newTX, newTZ) = computeZoomDist(nextDist)
        animateCamera(distance = nextDist, targetX = newTX, targetZ = newTZ, durationMs = 250L)
    }

    /**
     * 按绝对距离缩放（保持屏幕中心点对应的世界坐标不变）。
     */
    private fun computeZoomDist(nextDist: Float): Triple<Float, Float, Float> {
        val w = width.toFloat(); val h = height.toFloat()
        val curDist = camera.distance
        val preCenter = canvasToWorld(w / 2f, h / 2f)
        var newTX = camera.targetX
        var newTZ = camera.targetZ
        if (preCenter != null) {
            val savedDist = camera.distance
            camera.distance = nextDist
            val postCenter = canvasToWorld(w / 2f, h / 2f)
            camera.distance = savedDist
            if (postCenter != null) {
                newTX += (preCenter.first - postCenter.first).toFloat()
                newTZ += (preCenter.second - postCenter.second).toFloat()
            }
        }
        return Triple(nextDist, newTX, newTZ)
    }


    fun resetZoom() {
        if (!tr.valid || mapW <= 0 || mapH <= 0) return
        val fit = computeFitCamera(rawBytes, mapW, mapH, tr.originX, tr.originY, tr.resolution) ?: return
        val goalDist = fit.distance.coerceIn(effectiveMinDist(), MAX_DIST)
        // 记录本次适应基准，供 consumeKnownBoxExpanded 判断后续扩展是否显著
        knownBox?.let {
            lastFitBoxW = (it.maxCol - it.minCol + 1).toFloat()
            lastFitBoxH = (it.maxRow - it.minRow + 1).toFloat()
        }
        // 相机变化小（首次建初始视野或微调）：直接到位，避免不必要的多帧重建卡顿
        val distJump = abs(goalDist - camera.distance) / maxOf(1f, camera.distance)
        val targetJump = hypot(
            (fit.targetX - camera.targetX).toDouble(),
            (fit.targetZ - camera.targetZ).toDouble()
        ).toFloat()
        if (lastFitBoxW <= 0f || (distJump <= 0.1f && targetJump <= 0.1f * goalDist)) {
            applyCameraFit(fit, goalDist)
            return
        }
        // 变化显著：分帧逼近，避免相机瞬移导致画面跳动闪烁。
        // 不用 animateCamera —— camAnimator 会置 isInteracting 使每帧全量重建，更卡顿
        fitStepper?.let { removeCallbacks(it) }
        fitGoalX = fit.targetX; fitGoalZ = fit.targetZ; fitGoalDist = goalDist
        val step = object : Runnable {
            override fun run() {
                camera.distance += (fitGoalDist - camera.distance) * 0.4f
                camera.targetX += (fitGoalX - camera.targetX) * 0.4f
                camera.targetZ += (fitGoalZ - camera.targetZ) * 0.4f
                val dDone = abs(fitGoalDist - camera.distance) < 0.02f * maxOf(1f, fitGoalDist)
                val tDone = abs(fitGoalX - camera.targetX) < 0.05f && abs(fitGoalZ - camera.targetZ) < 0.05f
                if (dDone && tDone) {
                    // 收敛到精确目标
                    camera.distance = fitGoalDist
                    camera.targetX = fitGoalX
                    camera.targetZ = fitGoalZ
                    fitStepper = null
                } else {
                    postDelayed(this, 16L)
                }
                renderer.invalidateGround()
                invalidate()
            }
        }
        fitStepper = step
        postDelayed(step, 16L)
    }

    /** 直接应用适应相机（不做平滑逼近） */
    private fun applyCameraFit(fit: FitCamera, goalDist: Float) {
        camera.distance = goalDist
        camera.targetX = fit.targetX
        camera.targetZ = fit.targetZ
        camera.pitch = fit.pitch
        camera.yaw = fit.yaw
        currentPreset = null
        renderer.invalidateGround()
        invalidate()
    }

    /** 取消进行中的平滑适应（手动驾驶开始时调用，避免驾驶中相机仍被自动逼近） */
    fun cancelSmoothFit() {
        fitStepper?.let {
            removeCallbacks(it)
            fitStepper = null
        }
    }

    fun resetView() {
        resetZoom()
        invalidate()
    }
    fun resetAll() {
        clearMap(); showRobot = false; robotX = 0.0; robotY = 0.0; robotAngle = 0.0
        robotTrail.clear(); markers.clear(); areas.clear()
        navGoalX = null; navGoalY = null; navOriginX = null; navOriginY = null
    }

    // ──────────── 内部渲染 ────────────
    /**
     * 构建 2D 俯视模式的视图矩阵。
     *
     * 不用 [Mat4.lookAt] 的原因：2D 模式下 pitch=TWO_D_PITCH≈90°，lookAt 的
     * side/up 由 f×up 的浮点结果决定（gimbal lock），导致渲染方向错误（如"北在右"）。
     * 这里显式构造：屏幕右 = (-sin(yaw), 0, -cos(yaw))，屏幕上 = (cos(yaw), 0, -sin(yaw))，
     * 相机位于目标正上方 distance 米。
     * - NORTH(-PI/2)：上=北(+Z)，右=东(+X)（标准地图方向，与 PGM 一致）
     * - EAST(0)：上=东，右=南
     * - SOUTH(PI/2)：上=南，右=西
     * - WEST(PI)：上=西，右=北
     * 与 [canvasToWorld] 2D 快速路径 / [worldToScreen] 的轴向保持一致。
     */
    @PublishedApi internal fun build2DViewMatrix(cam: Camera3D): Mat4 {
        // 渲染统一使用"左转 90°"后的偏航，与 canvasToWorld / 触摸平移保持轴向一致
        val yaw2 = cam.yaw + TWO_D_LEFT_ROT
        val cosY = cos(yaw2); val sinY = sin(yaw2)
        // 屏幕右 / 屏幕上（水平方向向量，y 分量为 0）
        val srX = -sinY; val srZ = -cosY
        val suX = cosY;  val suZ = -sinY
        val eyeX = cam.targetX; val eyeY = cam.distance; val eyeZ = cam.targetZ
        val m = Mat4()
        val d = m.data()
        d[0] = srX;  d[1] = suX; d[2] = 0f; d[3] = 0f
        d[4] = 0f;   d[5] = 0f;  d[6] = 1f; d[7] = 0f
        d[8] = srZ;  d[9] = suZ; d[10] = 0f; d[11] = 0f
        d[12] = -(srX * eyeX + srZ * eyeZ)
        d[13] = -(suX * eyeX + suZ * eyeZ)
        d[14] = -eyeY
        d[15] = 1f
        return m
    }

    @PublishedApi internal fun worldToScreen(wx: Double, wy: Double): Pair<Float, Float>? {
        if (!tr.valid) return null
        val wf = width.toFloat(); val hf = height.toFloat()
        val aspect = wf / hf.coerceAtLeast(1f)
        val proj = Mat4.perspective(SbMapCanvas3dRenderer.FOV, aspect, 0.1f, RENDER_FAR)
        val view = if (isTwoD) build2DViewMatrix(camera) else camera.viewMatrix()
        val mvp = proj * view
        val p = mvp.project(Vec3(wx.toFloat(), 0.05f, wy.toFloat()))
        if (p.z < -1f || p.z > 1f) return null
        val sx = (p.x * 0.5f + 0.5f) * wf
        val sy = (0.5f - p.y * 0.5f) * hf
        return Pair(sx, sy)
    }

    private val renderer = SbMapCanvas3dRenderer(this)

    override fun onDraw(canvas: Canvas) {
        // 帧率控制由 invalidateThrottled()（33ms 限频）在入口把关，
        // 这里不能 return 跳帧：invalidate() 已触发重绘，若本帧不绘制，
        // 硬件加速下该 View 显示列表为空，会露出父容器背景造成闪屏。
        val now = System.currentTimeMillis()
        frameTick++
        lastRenderTime = now

        val saveCount = canvas.save()
        if (cornerRadius > 0f) {
            roundedClipRect.set(0f, 0f, width.toFloat(), height.toFloat())
            roundedClipPath.reset()
            roundedClipPath.addRoundRect(roundedClipRect, cornerRadius, cornerRadius, Path.Direction.CW)
            canvas.clipPath(roundedClipPath)
        }
        super.onDraw(canvas)
        // 同步相机 yaw 到全局状态，供摇杆视角补偿使用
        RobotState.cameraViewYawRad = camera.yaw
        // 地图铺不满屏幕（区域外空白）时，用未探索区 unknown 色兜底（与 Canvas 2D 策略一致），
        // 外部空白与地图内 unknown 同色，避免割裂感；透明背景模式下不绘制底色，直接露出宿主卡片背景
        if (!transparentBackground) canvas.drawColor(theme.unknown)
        // 传入单调递增帧计数（非帧间隔 dt）：渲染器内部用它驱动虚线动画与呼吸辉光，
        // 传 dt（≈33ms 常量）会导致导航虚线不滚动、机器人辉光乱跳
        renderer.render(canvas, width.toFloat(), height.toFloat(), frameTick.toLong())
        // 机器人呼吸动效自驱动：建图页只显示机器人时才泵帧（地面层走缓存，仅重绘叠加层）
        if (animateRobot && showRobot && windowVisibility == View.VISIBLE) {
            postInvalidateDelayed(MIN_RENDER_INTERVAL)
        }
        // 地图加载中 / 加载完成 提示（2D/3D 共用）
        mapLoading.draw(canvas, width.toFloat(), height.toFloat(), frameTick)
        canvas.restoreToCount(saveCount)
        // 每帧渲染完成后回调（供 HUD 罗盘等同步刷新）
        onFrame?.invoke()
    }

    /** 每帧渲染完成回调（容器注册，用于同步罗盘等叠加层） */
    var onFrame: (() -> Unit)? = null


    /**
     * 由可行走区域包围盒计算「拟合相机」参数（以包围盒中心为注视点，最大化显示在屏幕内）。
     * 包围盒无效（minCol>maxCol，即全为 unknown）时回退到全图居中。
     */
    private fun computeFitFromBounds(
        minCol: Int, maxCol: Int, minRow: Int, maxRow: Int,
        w: Int, h: Int, ox: Double, oy: Double, res: Double,
        pitch: Float, yaw: Float
    ): FitCamera {
        val tanHalfFov = SbMapCanvas3dRenderer.TAN_HALF_FOV.toDouble()
        if (maxCol >= 0) {
            val areaW = (maxCol - minCol + 1) * res
            val areaH = (maxRow - minRow + 1) * res
            // 世界坐标中心：col→X，row→Z（row 大 = 南 = Z 小）
            val centerX = ox + (minCol + maxCol + 1) / 2.0 * res
            val centerZ = oy + (2 * h - 1 - minRow - maxRow) / 2.0 * res
            // 3D 倾斜视角下，沿视线深度的地面可见范围被压缩，需按 sin(pitch) 补偿距离；
            // 2D 俯视（pitch≈90°）时 sin≈1，无补偿，与原逻辑一致。
            val sinPitch = maxOf(kotlin.math.sin(pitch.toDouble()), 0.25)
            val effAreaH = areaH / sinPitch
            val distH = effAreaH / (2.0 * tanHalfFov)
            // 默认横屏 aspect≈1.8，安全取 aspect=1.4 保证不裁切
            val distW = areaW / (2.0 * tanHalfFov * 1.4)
            val bestDist = maxOf(distH, distW) * 1.35
            return FitCamera(
                targetX = centerX.toFloat(),
                targetZ = centerZ.toFloat(),
                distance = bestDist.toFloat().coerceIn(0.8f, 80f),
                pitch = pitch,
                yaw = yaw
            )
        }
        // 兜底：无可行走区域时全图居中
        val mapSizeX = w * res
        val mapSizeZ = h * res
        return FitCamera(
            targetX = (ox + mapSizeX / 2f).toFloat(),
            targetZ = (oy + mapSizeZ / 2f).toFloat(),
            distance = maxOf(mapSizeX.toFloat(), mapSizeZ.toFloat()) * 1.2f,
            pitch = pitch,
            yaw = yaw
        )
    }

    /**
     * 计算与"加载地图默认视图"一致的拟合相机参数（扫描可行走区域包围盒）。
     * 2D 俯视 + 正北，以可行走区域（非 unknown cell）为中心，最大化显示在屏幕内。
     *
     * 性能：优先使用 [knownBox] 缓存（applyMapDiff/setMapData 后 O(1)）；
     * 缓存不可用时回退 O(w*h) 全量扫描。
     */
    private fun computeFitCamera(bytes: ByteArray?, w: Int, h: Int, ox: Double, oy: Double, res: Double): FitCamera? {
        var minCol: Int; var maxCol: Int; var minRow: Int; var maxRow: Int
        var knownCells = 0L
        val cached = knownBox
        if (cached != null && cached.valid) {
            minCol = cached.minCol; maxCol = cached.maxCol
            minRow = cached.minRow; maxRow = cached.maxRow
        } else {
            minCol = w; maxCol = -1; minRow = h; maxRow = -1
            if (bytes != null && bytes.size >= w * h) {
                for (row in 0 until h) {
                    val ro = row * w
                    for (col in 0 until w) {
                        val bv = bytes[ro + col].toInt() and 0xFF
                        val cell = if (bv > 127) bv - 256 else bv
                        if (cell != -1) {  // 非 unknown = 可行走 + 障碍
                            knownCells++
                            if (col < minCol) minCol = col
                            if (col > maxCol) maxCol = col
                            if (row < minRow) minRow = row
                            if (row > maxRow) maxRow = row
                        }
                    }
                }
            }
            // 回退全扫得到结果后缓存 knownBox，下次适应直接走 O(1) 路径；
            // 同时更新 exploredAreaM2（尺寸卡片面积显示用）
            if (maxCol >= 0 && knownBox == null) {
                knownBox = KnownBox(minCol, maxCol, minRow, maxRow, knownCells)
                exploredAreaM2 = knownCells * res * res
            }
        }
        // 机器人位置纳入适应包围盒：只要机器人栅格坐标合法且坐标非 0（排除刚启动全 0 值）就纳入，
        // 不依赖 showRobot 开关 —— 建图对齐窗口期 showRobot=false，但机器人真实坐标已存在，
        // 若此时仅按已知 cell 包围盒 fit，会导致画面圆点化、机器人在适配范围外（即使之后 showRobot 才显示）。
        val hasRobotPos = hasRealRobotPos || (robotX != 0.0 || robotY != 0.0)
        if (hasRobotPos) {
            val rc = ((robotX - ox) / res).toInt()
            val rr = h - 1 - ((robotY - oy) / res).toInt()
            if (rc in 0 until w && rr in 0 until h) {
                if (rc < minCol) minCol = rc
                if (rc > maxCol) maxCol = rc
                if (rr < minRow) minRow = rr
                if (rr > maxRow) maxRow = rr
            }
        }
        // 底图无任何内容（全 unknown，如全量刷新窗口期的空白底图）且机器人也不在地图内：
        // 返回 null 让调用方保持当前相机，避免拉远显示整张空白大图（表现为"适应不生效/画面跳远"）
        if (maxCol < 0) return null
        // 适应时保持当前视角角度：2D 用当前 2D 方向（默认正北，可切换到其它方向），3D 用当前相机角度
        return computeFitFromBounds(minCol, maxCol, minRow, maxRow, w, h, ox, oy, res, effectivePitch, effectiveYaw)
    }

    private data class FitCamera(
        val targetX: Float,
        val targetZ: Float,
        val distance: Float,
        val pitch: Float,
        val yaw: Float
    )

    // ── cell→color 预计算缓存（256种值，避免重复 Color.red/green/blue 拆解）──
    private val cellColorCache = IntArray(256) { -1 }

    @PublishedApi internal fun cellToColor(cell: Int): Int {
        val idx = cell + 128  // cell ∈ [-1, 127], 映射到 [127, 255]
        if (idx in 0..255) {
            val cached = cellColorCache[idx]
            if (cached != -1) return cached
        }
        // 严格三值化：只有 cell==100 才是障碍色，其它（-1=未知、0=空闲、1-99=中间值）统一底色。
        // 避免降采样产生的中间值渲染为障碍渐变色出现细碎小障碍/噪点。
        val color = when {
            cell == 100 -> theme.occupiedHot
            else -> theme.unknown
        }
        if (idx in 0..255) cellColorCache[idx] = color
        return color
    }

    private fun invalidateCellColorCache() {
        cellColorCache.fill(-1)
    }

    /** 轻量统计已知 cell（非 unknown）数量，计算已探索面积 */
    private fun computeExploredArea(bytes: ByteArray, w: Int, h: Int, res: Double): Double {
        var known = 0L
        // unknown = byte -1 (0xFF == 255 unsigned), free/occupied ≠ unknown
        val len = minOf(bytes.size, w * h)
        var i = 0
        while (i + 3 < len) {
            if ((bytes[i].toInt() and 0xFF) != 255) known++
            if ((bytes[i + 1].toInt() and 0xFF) != 255) known++
            if ((bytes[i + 2].toInt() and 0xFF) != 255) known++
            if ((bytes[i + 3].toInt() and 0xFF) != 255) known++
            i += 4
        }
        while (i < len) {
            if ((bytes[i].toInt() and 0xFF) != 255) known++
            i++
        }
        return known * res * res
    }

    /** 节流待补帧：窗口内最后一次数据不能丢，否则建图最后一笔增量会一直不显示 */
    private var throttledInvalidatePending = false
    private val throttledInvalidate = Runnable {
        throttledInvalidatePending = false
        lastRenderTime = System.currentTimeMillis()
        invalidate()
    }

    fun invalidateThrottled() {
        // 统一节流：遥控时 WS 高频推送，不节流会导致 invalidate 风暴 → 渲染来不及 → 闪屏。
        // 采用「首帧立即 + 窗口末尾补一帧」：窗口内被压掉的最后一笔增量一定会补上，
        // 不会出现数据已更新、画面却停在上一帧的情况。
        val wait = MIN_RENDER_INTERVAL - (System.currentTimeMillis() - lastRenderTime)
        if (wait <= 0L) {
            if (throttledInvalidatePending) {
                removeCallbacks(throttledInvalidate)
                throttledInvalidatePending = false
            }
            lastRenderTime = System.currentTimeMillis()
            invalidate()
        } else if (!throttledInvalidatePending) {
            throttledInvalidatePending = true
            postDelayed(throttledInvalidate, wait)
        }
    }

    // ──────────── 射线-地面求交辅助 ────────────
    private fun invertPerspective(fovYDeg: Float, aspect: Float, near: Float, far: Float): Mat4 {
        val f = 1f / tan(Math.toRadians(fovYDeg.toDouble()).toFloat() / 2f)
        val m = Mat4()
        val d = m.data()
        // 与 Mat4.perspective 严格互逆（标准 OpenGL 透视逆矩阵）
        d[0] = aspect / f; d[5] = 1f / f; d[10] = 0f; d[11] = (near - far) / (2f * far * near)
        d[14] = -1f; d[15] = (far + near) / (2f * far * near)
        return m
    }

    private fun invertView(): Mat4 {
        val eye = camera.eye(); val target = camera.target(); val up = Vec3.UP
        val f = (target - eye).normalize()
        val s = f.cross(up).normalize(); val u = s.cross(f)
        val m = Mat4()
        val d = m.data()
        d[0]=s.x; d[1]=u.x; d[2]=-f.x; d[3]=0f
        d[4]=s.y; d[5]=u.y; d[6]=-f.y; d[7]=0f
        d[8]=s.z; d[9]=u.z; d[10]=-f.z; d[11]=0f
        d[12]=eye.x; d[13]=eye.y; d[14]=eye.z; d[15]=1f
        return m
    }

    // ──────────── 触摸事件（3D 轨道控制） ────────────
    override fun onTouchEvent(event: MotionEvent): Boolean {
        // 区域绘制模式：单指专用于「点按加点」，跳过手势检测（避免双击被识别为缩放而抑制加点）
        if (!areaDrawingMode) gestureDetector.onTouchEvent(event)

        if (pickMode) {
            // 选点模式：双指缩放 + 单指平移（锁定 2D 俯视 + 正北）
            when (event.actionMasked) {
                MotionEvent.ACTION_DOWN -> {
                    // 未点按钮 → 开始平移
                    camAnimator?.cancel()
                    camera.yaw = -PI.toFloat() / 2f
                    camera.pitch = TWO_D_PITCH
                    touchAction = TouchAction.PAN
                    lastX = event.x; lastY = event.y
                    tapDownX = event.x; tapDownY = event.y
                    tapDownTime = System.currentTimeMillis(); tapMoved = false
                    return true
                }
                MotionEvent.ACTION_POINTER_DOWN -> {
                    if (event.pointerCount >= 2) {
                        val dx = event.getX(0) - event.getX(1)
                        val dy = event.getY(0) - event.getY(1)
                        pinchStartDist = sqrt(dx * dx + dy * dy)
                        pinchStartDistVal = camera.distance
                        pinchCenterX = (event.getX(0) + event.getX(1)) / 2f
                        pinchCenterY = (event.getY(0) + event.getY(1)) / 2f
                        touchAction = TouchAction.PINCH_ZOOM
                    }
                    return true
                }
                MotionEvent.ACTION_MOVE -> {
                    if (touchAction == TouchAction.PINCH_ZOOM && event.pointerCount >= 2) {
                        val dx = event.getX(0) - event.getX(1)
                        val dy = event.getY(0) - event.getY(1)
                        val newDist = sqrt(dx * dx + dy * dy)
                        val rawScale = pinchStartDist / newDist.coerceAtLeast(1f)
                        // 2D 下阻尼缩放：防止手指微动导致地图大幅缩放
                        val scale = 1f + (rawScale - 1f) * zoomDamp
                        camera.distance = (pinchStartDistVal * scale).coerceIn(effectiveMinDist(), MAX_DIST)
                        // 保持 2D 俯视 + 正北
                        camera.pitch = TWO_D_PITCH
                        camera.yaw = -PI.toFloat() / 2f
                        renderer.invalidateGround()
                        invalidate()
                    }
                    if (touchAction == TouchAction.PAN) {
                        val dx = event.x - lastX; val dy = event.y - lastY
                        val panSpeed = camera.distance * 0.0012f
                        val yaw2 = camera.yaw + TWO_D_LEFT_ROT
                        val sinY = sin(yaw2); val cosY = cos(yaw2)
                        // pickMode 锁定 2D 俯视正北：屏幕轴向与 build2DViewMatrix 一致
                        camera.targetX += panSpeed * (dx * sinY + dy * cosY)
                        camera.targetZ += panSpeed * (dx * cosY - dy * sinY)
                        lastX = event.x; lastY = event.y
                        clampTargetToMap()
                        invalidate()
                    }
                    return true
                }
                MotionEvent.ACTION_UP, MotionEvent.ACTION_CANCEL -> {
                    touchAction = TouchAction.NONE
                    if (!tapMoved && !suppressNextTap
                        && System.currentTimeMillis() - tapDownTime <= 800L) {
                        val world = canvasToWorld(event.x, event.y)
                        if (world != null) onMapClicked?.invoke(world.first, world.second)
                    }
                    renderer.invalidateGround()
                    invalidate()
                    return true
                }
            }
            return true
        }

        when (event.actionMasked) {
            MotionEvent.ACTION_DOWN -> {
                com.subei.sbtools.common.LogUtils.d("SbMapCanvas3dView", "ACTION_DOWN: x=${event.x}, y=${event.y}, pickMode=$pickMode")
                if (viewLocked) return true
                camAnimator?.cancel(); camAnimator = null
                if (followMode) {
                    followMode = false; onFollowModeChanged?.invoke(false)
                }
                if (!isTwoD) currentPreset = null
                // 区域绘制模式：单指专用于「点按加点」，不进入平移手势
                touchAction = if (areaDrawingMode) TouchAction.NONE else TouchAction.PAN
                lastX = event.x; lastY = event.y; inGesture = false
                if (!pickMode) {
                    tapDownX = event.x; tapDownY = event.y
                    tapDownTime = System.currentTimeMillis(); tapMoved = false
                }
                return true
            }
            MotionEvent.ACTION_POINTER_DOWN -> {
                if (viewLocked) return true
                // 取消正在运行的相机动画
                camAnimator?.cancel(); camAnimator = null
                if (event.pointerCount >= 2) {
                    val dx = event.getX(0) - event.getX(1)
                    val dy = event.getY(0) - event.getY(1)
                    pinchStartDist = sqrt(dx * dx + dy * dy)
                    pinchStartDistVal = camera.distance
                    pinchStartPitch = camera.pitch
                    pinchCenterX = (event.getX(0) + event.getX(1)) / 2f
                    pinchCenterY = (event.getY(0) + event.getY(1)) / 2f
                    // 双指平移起点
                    pinchPanStartTX = camera.targetX
                    pinchPanStartTZ = camera.targetZ
                    pinchPanCenterX = pinchCenterX
                    pinchPanCenterY = pinchCenterY
                    touchAction = TouchAction.PINCH_ZOOM
                    inGesture = true
                }
                return true
            }
            MotionEvent.ACTION_MOVE -> {
                if (inGesture && touchAction == TouchAction.PINCH_ZOOM && event.pointerCount >= 2) {
                    val dx = event.getX(0) - event.getX(1)
                    val dy = event.getY(0) - event.getY(1)
                    val newDist = sqrt(dx * dx + dy * dy)
                    val rawScale = pinchStartDist / newDist.coerceAtLeast(1f)
                    // 2D 下阻尼缩放：防止手指微动导致地图大幅缩放
                    val scale = 1f + (rawScale - 1f) * zoomDamp
                    camera.distance = (pinchStartDistVal * scale).coerceIn(effectiveMinDist(), MAX_DIST)
                    // ── 双指平行拖拽 → 平移（所有模式）──
                    val curCX = (event.getX(0) + event.getX(1)) / 2f
                    val curCY = (event.getY(0) + event.getY(1)) / 2f
                    val panDx = curCX - pinchPanCenterX
                    val panDy = curCY - pinchPanCenterY
                    val panSpeed = camera.distance * 0.0012f
                    val sinY = sin(camera.yaw); val cosY = cos(camera.yaw)
                    if (isTwoD) {
                        // 2D 屏幕轴向与 build2DViewMatrix 一致（含左转90°偏移）：右=(-sinY,0,-cosY)，上=(cosY,0,-sinY)
                        val yaw2 = camera.yaw + TWO_D_LEFT_ROT
                        val sinY2 = sin(yaw2); val cosY2 = cos(yaw2)
                        camera.targetX = pinchPanStartTX + panSpeed * (panDx * sinY2 + panDy * cosY2)
                        camera.targetZ = pinchPanStartTZ + panSpeed * (panDx * cosY2 - panDy * sinY2)
                    } else {
                        camera.targetX = pinchPanStartTX - panSpeed * (panDx * cosY + panDy * sinY)
                        camera.targetZ = pinchPanStartTZ + panSpeed * (panDx * sinY - panDy * cosY)
                    }
                    // 限制平移不超出地图
                    clampTargetToMap()
                    renderer.invalidateGround()
                    invalidate(); return true
                }
                // 单指拖拽 → 平移（所有模式）
                if (touchAction == TouchAction.PAN) {
                    val dx = event.x - lastX; val dy = event.y - lastY
                    lastX = event.x; lastY = event.y
                    val mx = event.x - tapDownX; val my = event.y - tapDownY
                    val movedSq = mx * mx + my * my
                    // 位移未超阈值：视为点击抖动，不平移、不取消点击（点击地图加点更可靠）
                    if (movedSq > PAN_SLOP_SQ) {
                        inGesture = true
                        if (!pickMode && !tapMoved && movedSq > tapSlopSq) tapMoved = true
                        val panSpeed = camera.distance * 0.0012f
                        val sinY = sin(camera.yaw); val cosY = cos(camera.yaw)
                        if (isTwoD) {
                            // 2D 屏幕轴向与 build2DViewMatrix 一致（含左转90°偏移）：右=(-sinY,0,-cosY)，上=(cosY,0,-sinY)
                            val yaw2 = camera.yaw + TWO_D_LEFT_ROT
                            val sinY2 = sin(yaw2); val cosY2 = cos(yaw2)
                            camera.targetX += panSpeed * (dx * sinY2 + dy * cosY2)
                            camera.targetZ += panSpeed * (dx * cosY2 - dy * sinY2)
                        } else {
                            camera.targetX -= panSpeed * (dx * cosY + dy * sinY)
                            camera.targetZ += panSpeed * (dx * sinY - dy * cosY)
                        }
                        clampTargetToMap()
                        invalidate()
                    }
                    return true
                }
                return false
            }
            MotionEvent.ACTION_UP, MotionEvent.ACTION_CANCEL -> {
                val dt = System.currentTimeMillis() - tapDownTime
                com.subei.sbtools.common.LogUtils.d("SbMapCanvas3dView", "ACTION_UP/CANCEL: x=${event.x}, y=${event.y}, pickMode=$pickMode, tapMoved=$tapMoved, suppressNextTap=$suppressNextTap, dt=${dt}ms, touchAction=$touchAction")
                if (!tapMoved && !suppressNextTap
                    && dt <= 800L && touchAction != TouchAction.PINCH_ZOOM) {
                    val world = canvasToWorld(event.x, event.y)
                    if (world != null) {
                        com.subei.sbtools.common.LogUtils.d("SbMapCanvas3dView", "onMapClicked: screen(${event.x}, ${event.y}) -> world(${world.first}, ${world.second}) isTwoD=$isTwoD yaw=${camera.yaw}")
                        onMapClicked?.invoke(world.first, world.second)
                    } else {
                        com.subei.sbtools.common.LogUtils.d("SbMapCanvas3dView", "onMapClicked: canvasToWorld returned null for screen(${event.x}, ${event.y})")
                    }
                } else {
                    com.subei.sbtools.common.LogUtils.d("SbMapCanvas3dView", "ACTION_UP skipped: pickMode=$pickMode, tapMoved=$tapMoved, suppressNextTap=$suppressNextTap, dt=${dt}ms")
                }
                touchAction = TouchAction.NONE; inGesture = false
                renderer.invalidateGround() // 缩放/手势结束后强制重算地面，否则会复用半透明叠加缓存导致画面不全
                invalidate()
                return true
            }
        }
        return false
    }
}
