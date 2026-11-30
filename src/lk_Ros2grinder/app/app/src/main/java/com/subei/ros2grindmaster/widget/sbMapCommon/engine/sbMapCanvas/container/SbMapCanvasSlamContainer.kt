package com.subei.ros2grindmaster.widget.sbMapCommon.engine.sbMapCanvas.container

import android.content.Context
import android.graphics.Color
import android.util.AttributeSet
import android.view.Gravity
import android.view.LayoutInflater
import android.view.View
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.widget.sbMapCommon.container.SbMapContainerBase
import com.subei.ros2grindmaster.widget.sbMapCommon.core.Camera3D
import com.subei.ros2grindmaster.widget.sbMapCommon.engine.sbMapCanvas.render.SbMapCanvas3dRenderer
import com.subei.ros2grindmaster.widget.sbMapCommon.engine.sbMapCanvas.view.SbMapCanvas3dView
import com.subei.ros2grindmaster.widget.manager.mapThemeColors
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbGridMapData
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapMode
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbThemeColors
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbViewTransform
import com.subei.ros2grindmaster.widget.sbMapCommon.ui.SbCompassView
import com.subei.ros2grindmaster.widget.util.dp
import com.subei.ros2grindmaster.widget.util.luminance

/**
 * SbMapCanvasSlamContainer — 建图专用地图容器。
 *
 * 命名格式与 SbMapCanvas2dContainer / SbMapCanvas3dContainer 一致：SbMapCanvas + <用途> + Container。
 *
 * 与导航/标点页面使用的 SbMapHostContainer 完全隔离：
 * - 直接包装 [SbMapCanvas3dView]，不经过 SbMapHostContainer / SbMapState 状态重放；
 * - 不实现 ISbMapEngine，不参与引擎切换/状态缓存；
 * - **不暴露标点 / 区域 / 导航相关 API**（建图与导航标点完全无关）；
 * - 不订阅 RobotManager.mapDimensions（建图尺寸由栅格实时计算）。
 *
 * 继承 [SbMapContainerBase] 复用「底部工具条转发 + 左上角尺寸卡片」样板；
 * 建图差异集中在：罗盘 HUD / 工具条永久隐藏、建图主题修正（浅色主题障碍物加深）、
 * 栅格实时尺寸缓存（建图中 tr 短暂无效时保持显示）。
 *
 * UI 分层：地图 → 尺寸标签 → 罗盘 HUD → 底部工具条。
 *
 * **XML 用法**：
 * ```
 * <com.subei.ros2grindmaster.widget.sbMapCommon.engine.sbMapCanvas.container.SbMapCanvasSlamContainer
 *     android:id="@+id/mapView"
 *     android:layout_width="match_parent"
 *     android:layout_height="match_parent" />
 * ```
 */
class SbMapCanvasSlamContainer @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null,
    defStyleAttr: Int = 0
) : SbMapContainerBase(context, attrs, defStyleAttr) {

    // ── 内部地图 View（复用 SbMapCanvas3dView 渲染引擎，不复制代码） ──
    @PublishedApi internal val innerMapView: SbMapCanvas3dView = SbMapCanvas3dView(context, attrs, defStyleAttr)

    // HUD：仅罗盘，布局于右上角（建图专用容器永久隐藏）
    private val hudRoot: View = LayoutInflater.from(context)
        .inflate(R.layout.sb_map_3d_hud, this, false)
    private val compassView: SbCompassView = hudRoot.findViewById(R.id.compass_view)

    // ═══════════════════════════════════════════
    // SbMapToolbarDelegate.Host 回调
    // ═══════════════════════════════════════════

    override fun isFollowActive(): Boolean = innerMapView.followMode
    override fun toolbarIsTwoD(): Boolean = innerMapView.isTwoD
    override fun presetLabel(): String? = innerMapView.presetLabel()
    override fun toolbarIsViewLocked(): Boolean = innerMapView.viewLocked

    override fun defaultZoomIn() { innerMapView.zoomIn() }
    override fun defaultZoomOut() { innerMapView.zoomOut() }

    override fun defaultToggleFollow() {
        if (innerMapView.followMode) {
            innerMapView.toggleFollowMode()
            innerMapView.resetView()
        } else {
            innerMapView.toggleFollowMode()
        }
        toolbar.refreshToggleStates()
    }

    override fun defaultToggle2D3D() { innerMapView.toggle2D3D() }
    override fun defaultCyclePreset() { innerMapView.cyclePreset() }
    override fun defaultToggleLock() { innerMapView.toggleViewLock() }

    // 尺寸缓存：建图中 tr 短暂无效时保持显示
    private var lastDimW = 0.0
    private var lastDimH = 0.0
    private var lastDimArea = 0.0
    private var hasDimCache = false

    // ═══════════════════════════════════════════
    // 建图状态
    // ═══════════════════════════════════════════

    /**
     * 是否处于建图（SLAM 探索）中。
     *
     * 未探索区颜色(unknown)与地图底色(bg)始终跟随 App 主题（mapUnknown / mapBg），
     * 建图/非建图均不硬编码覆盖，保证 4 套主题（暖灰/深蓝 × 深/浅）配色一致。
     *
     * 注意：建图专用容器不显示罗盘 HUD 和底部工具条，因此 isMapping 不再控制它们的可见性。
     */
    override var isMapping: Boolean = false
        set(v) {
            field = v
            applyMappingTheme()
            updateMapDim()
        }

    /** 应用主题到地图渲染——unknown 未探索区与 bg 地图底色直接取主题 mapUnknown / mapBg，
     *  不再建图时硬编码中灰覆盖。 */
    private fun applyMappingTheme() {
        val base = _explicitTheme ?: mapThemeColors()
        // 建图专用修正：浅色主题下障碍物与可行走区同为白色系（mapOccupied 为纯白、mapFree 为近白），
        // 实时建图时障碍墙会被 free 同色淹没而"看不见"（保存的 PGM 图里障碍为黑所以结束建图才看到）。
        // 仅在建图容器内按主题深浅调整障碍物颜色（深色主题保持白色高亮），不影响导航等其他地图页面。
        val themed = if (_explicitTheme == null && isLightTheme(base)) {
            base.copy(
                occupied = Color.rgb(24, 28, 36),
                occupiedHot = Color.rgb(24, 28, 36),
                occupiedCool = Color.rgb(135, 143, 155)
            )
        } else {
            base
        }
        // 写 theme setter：触发 themeGen++、清空 cellColorCache、刷新地面 quad 缓存
        innerMapView.theme = themed
        val t = innerMapView.theme
        innerMapView.setBackgroundColor(t.bg)
        toolbar.applyTheme(t)
        toolbar.refreshToggleStates()
        applyInfoTheme()
    }

    /** 判断主题是否为浅色（以 free 可行走区亮度为准） */
    private fun isLightTheme(t: SbThemeColors): Boolean = t.free.luminance / 255f >= 0.5f

    var isDriving: Boolean
        get() = innerMapView.isDriving
        set(v) { innerMapView.isDriving = v }

    var simpleRenderMode: Boolean
        get() = innerMapView.simpleRenderMode
        set(v) { innerMapView.simpleRenderMode = v }

    // ═══════════════════════════════════════════
    // init
    // ═══════════════════════════════════════════

    init {
        // 1. 底层地图
        addView(innerMapView, LayoutParams(LayoutParams.MATCH_PARENT, LayoutParams.MATCH_PARENT))
        // 建图专用：视口底色改为透明并跟随主题 bg（Canvas 引擎默认用 theme.unknown 填充整个视口，
        // 这里改透明底，由 applyAppTheme/applyMappingTheme 动态设置 innerMapView 背景为 theme.bg）
        innerMapView.transparentBackground = true

        // 2. 地图尺寸标签（左上角）
        val dimLp = LayoutParams(LayoutParams.WRAP_CONTENT, LayoutParams.WRAP_CONTENT).apply {
            gravity = Gravity.TOP or Gravity.START
            setMargins(dp(14), dp(16), 0, 0)
        }
        addView(dimRoot, dimLp)

        // 3. HUD：罗盘（右上角）— 建图专用容器不显示罗盘，永久隐藏
        val hudLp = LayoutParams(LayoutParams.WRAP_CONTENT, LayoutParams.WRAP_CONTENT).apply {
            gravity = Gravity.TOP or Gravity.END
            setMargins(0, (SbCompassView.COMPASS_CY - SbCompassView.COMPASS_RADIUS).toInt(), 18, 0)
        }
        addView(hudRoot, hudLp)
        hudRoot.visibility = View.GONE
        innerMapView.onFrame = {
            updateScaleBar()
        }

        // 4. 工具条（右侧纵向悬浮条）— 建图专用容器不显示工具条，永久隐藏
        val tbLp = LayoutParams(LayoutParams.WRAP_CONTENT, LayoutParams.WRAP_CONTENT).apply {
            gravity = Gravity.END or Gravity.CENTER_VERTICAL
            rightMargin = dp(12)
            topMargin = dp(12); bottomMargin = dp(12)
        }
        addView(toolbar.root, tbLp)
        toolbar.isVisible = false
    }

    // ═══════════════════════════════════════════
    // 生命周期
    // ═══════════════════════════════════════════

    fun onResume() { /* Canvas 引擎无 GL context，无需处理 */ }
    fun onPause() { /* Canvas 引擎无 GL context，无需处理 */ }
    fun onDestroy() { /* 无协程作用域需要取消 */ }

    // ═══════════════════════════════════════════
    // 主题
    // ═══════════════════════════════════════════

    private var _explicitTheme: SbThemeColors? = null

    var themeColors: SbThemeColors?
        get() = _explicitTheme
        set(value) {
            _explicitTheme = value
            applyAppTheme()
        }

    // ═══════════════════════════════════════════
    // 代理属性 — 建图需要的 API
    // ═══════════════════════════════════════════

    var mode: SbMapMode
        get() = innerMapView.mode
        set(v) {
            innerMapView.mode = v
            toolbar.updateVisibilityForMode(v)
        }

    override var cornerRadius: Float
        get() = innerMapView.cornerRadius
        set(v) { innerMapView.cornerRadius = v }

    var showRobot: Boolean
        get() = innerMapView.showRobot
        set(v) { innerMapView.showRobot = v }

    /** 机器人呼吸动效（建图页开启，持续泵帧；地面层走缓存，仅重绘叠加层） */
    var animateRobot: Boolean
        get() = innerMapView.animateRobot
        set(v) { innerMapView.animateRobot = v }

    var hasRealRobotPos: Boolean
        get() = innerMapView.hasRealRobotPos
        set(v) { innerMapView.hasRealRobotPos = v }

    var followMode: Boolean
        get() = innerMapView.followMode
        set(v) {
            if (v != innerMapView.followMode) innerMapView.toggleFollowMode()
            toolbar.refreshToggleStates()
        }

    var pickMode: Boolean
        get() = innerMapView.pickMode
        set(v) { innerMapView.pickMode = v }

    val isTwoD: Boolean get() = innerMapView.isTwoD
    val viewLocked: Boolean get() = innerMapView.viewLocked

    var robotX: Double
        get() = innerMapView.robotX
        set(v) { innerMapView.robotX = v }

    var robotY: Double
        get() = innerMapView.robotY
        set(v) { innerMapView.robotY = v }

    var robotAngle: Double
        get() = innerMapView.robotAngle
        set(v) { innerMapView.robotAngle = v }

    val robotTrail: MutableList<Pair<Double, Double>> get() = innerMapView.robotTrail

    val rawBytes: ByteArray?
        get() = innerMapView.rawBytes

    var onMapLoadComplete: (() -> Unit)?
        get() = innerMapView.onMapLoadComplete
        set(v) {
            val external = v
            innerMapView.onMapLoadComplete = {
                post { updateMapDim() }
                external?.invoke()
            }
        }

    // ═══════════════════════════════════════════
    // 代理方法 — 建图需要的 API
    // ═══════════════════════════════════════════

    fun applyAppTheme() {
        if (_explicitTheme != null) {
            innerMapView.theme = _explicitTheme!!
        } else {
            innerMapView.applyAppTheme()
        }
        // bg 作为视口底色（浅色=白 / 深色=深），随统一地图配色走
        val t = innerMapView.theme
        innerMapView.setBackgroundColor(t.bg)
        toolbar.applyTheme(t)
        toolbar.refreshToggleStates()
        applyInfoTheme()
    }

    fun clearMap() = innerMapView.clearMap()

    /**
     * 设置全量地图数据。
     *
     * @param fitCamera 是否按新地图包围盒重适应相机。建图过程中 WS 全量帧刷新底图时
     *   应传 false，保持用户当前视角不"跳"；首次加载/手动刷新传 true。
     */
    fun setMapData(grid: SbGridMapData, fitCamera: Boolean = true) {
        innerMapView.setMapData(grid, fitCamera)
        post { updateMapDim() }
    }

    fun addTrailPoint(x: Double, y: Double) {
        val last = innerMapView.robotTrail.lastOrNull()
        if (last != null) {
            val dx = x - last.first
            val dy = y - last.second
            if (dx * dx + dy * dy < MAPPING_TRAIL_MIN_STEP_M * MAPPING_TRAIL_MIN_STEP_M) return
        }
        innerMapView.robotTrail.add(Pair(x, y))
        while (innerMapView.robotTrail.size > MAPPING_TRAIL_MAX_POINTS) {
            innerMapView.robotTrail.removeAt(0)
        }
        innerMapView.invalidate()
    }

    fun clearTrail() {
        innerMapView.robotTrail.clear()
        innerMapView.invalidate()
    }

    val trailSize: Int get() = innerMapView.robotTrail.size

    private companion object {
        const val MAPPING_TRAIL_MIN_STEP_M = 0.05
        const val MAPPING_TRAIL_MAX_POINTS = 5000
    }

    fun recenterOnRobot() = innerMapView.recenterOnRobot()
    fun followOnRobot() = innerMapView.followOnRobot()
    fun resetZoom() = innerMapView.resetZoom()
    fun switchTo2D() = innerMapView.switchTo2D()
    fun cancelSmoothFit() = innerMapView.cancelSmoothFit()

    fun clearMarkers() { innerMapView.markers.clear(); innerMapView.invalidate() }
    fun clearAreas() { innerMapView.clearAreas() }
    fun clearNav() { innerMapView.clearNavPath() }

    /**
     * 全量替换底图。[onApplied] 在包围盒/尺寸提交后回调，**依赖新包围盒的取景
     * （resetZoom / recenterOnRobot）必须放进回调** —— 全图统计跑在后台线程，
     * 调用后紧跟取景会拿到上一份地图的包围盒。
     */
    fun applyFullDiff(
        bytes: ByteArray, w: Int, h: Int, ox: Double, oy: Double, res: Double,
        onApplied: (() -> Unit)? = null
    ) {
        innerMapView.applyFullDiff(bytes, w, h, ox, oy, res) {
            updateMapDim()
            onApplied?.invoke()
        }
    }

    fun applySeedDiff(changed: List<List<Int>>, w: Int, h: Int, ox: Double, oy: Double, res: Double) {
        innerMapView.applySeedDiff(changed, w, h, ox, oy, res)
        post { updateMapDim() }
    }

    /** 应用地图增量/全量（full 或布局变化时按 changed 重建底图） */
    fun applyDiff(diff: com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapDiff) {
        innerMapView.applyDiff(diff)
        post { updateMapDim() }
    }

    fun applyMapDiff(changed: List<List<Int>>, ox: Double? = null, oy: Double? = null) =
        innerMapView.applyMapDiff(changed, ox, oy)

    fun consumeKnownBoxExpanded(): Boolean =
        innerMapView.consumeKnownBoxExpanded()

    fun isSameLayout(w: Int, h: Int, ox: Double, oy: Double, res: Double): Boolean =
        innerMapView.isSameLayout(w, h, ox, oy, res)

    fun invalidateMapBase() = innerMapView.invalidateMapBase()

    fun invalidateThrottled() { innerMapView.invalidateThrottled() }

    override fun invalidate() {
        super.invalidate()
        innerMapView.invalidate()
        updateScaleBar()
    }

    internal val camera: Camera3D get() = innerMapView.camera
    override val mapTransform: SbViewTransform get() = innerMapView.mapTransform

    // 对外便捷方法
    fun updatePresetLabel(name: String) = toolbar.updatePresetLabel(name)
    fun setFollowActive(active: Boolean) = toolbar.setFollowActive(active)
    fun set3DModeActive(active: Boolean) = toolbar.set3DModeActive(active)

    // ═══════════════════════════════════════════
    // 尺寸 / 比例尺
    // ═══════════════════════════════════════════

    private val TAN_HALF_FOV = SbMapCanvas3dRenderer.TAN_HALF_FOV

    private fun updateScaleBar() {
        val w = innerMapView.width
        if (w <= 0) return
        val mpp = (camera.distance * TAN_HALF_FOV * 2f) / w
        val barPx = dp(32f)
        updateScaleLabel(barPx * mpp)
    }

    /** 更新左上角地图尺寸显示（建图中按栅格实时计算，tr 短暂无效时用缓存保持显示） */
    override protected fun updateMapDim() {
        val tr = mapTransform

        if (!isMapping && !tr.valid) {
            dimRoot.alpha = 0f
            return
        }

        if (!tr.valid || tr.mapW <= 0 || tr.mapH <= 0) {
            if (isMapping && hasDimCache) {
                setDimText(lastDimW, lastDimH, lastDimArea)
            } else {
                dimRoot.alpha = 0f
            }
            return
        }
        val wM = tr.mapW * tr.resolution
        val hM = tr.mapH * tr.resolution
        val area = wM * hM
        lastDimW = wM; lastDimH = hM; lastDimArea = area; hasDimCache = true
        setDimText(wM, hM, area)
    }

    /** XML 化的 HUD 跟随主题着色（尺寸卡片由基类 applyDimTheme 上色） */
    private fun applyInfoTheme() {
        applyDimTheme(innerMapView.theme)
        compassView.applyTheme(innerMapView.theme)
    }
}
