package com.subei.ros2grindmaster.widget.sbMapCommon.container

import android.content.Context
import android.util.AttributeSet
import android.view.View
import android.widget.FrameLayout
import com.subei.ros2grindmaster.widget.sbMapCommon.api.ISbMapEngine
import com.subei.ros2grindmaster.widget.sbMapCommon.api.SbMapOverlayHost
import com.subei.ros2grindmaster.widget.sbMapCommon.api.SbRectDrawHandler
import com.subei.ros2grindmaster.widget.sbMapCommon.api.SbVertexDragHandler
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbGridMapData
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapArea
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapEngineType
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapMarker
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapMode
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapState
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbNavExecRange
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbOsmTileSource
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbSegmentLabel
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbThemeColors
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbViewTransform

/**
 * SbMapHostContainer — 统一地图入口组件。
 *
 * 对外暴露**一套**与引擎实现无关的 API，内部固定实例化
 * [SbMapOsmContainer]（OSM 底图 + 透明 GL 覆盖层）。
 *
 * **XML 用法**：
 * ```
 * <com.subei.ros2grindmaster.widget.sbMapCommon.container.SbMapHostContainer
 *     android:id="@+id/navMapView"
 *     android:layout_width="match_parent"
 *     android:layout_height="match_parent" />
 * ```
 *
 * **生命周期**：宿主页面必须显式调用 [onResume] / [onPause] / [onDestroy]
 * （PRO 引擎的 OSM 底图依赖显式生命周期驱动）。
 *
 * **架构说明**：Host 层仅依赖 [ISbMapEngine] 统一接口 + [SbMapState] 状态重放，
 * 不再对具体引擎做 `is` 类型检查或 `applyToEngine(gl={}, pro={}, d3={})` 三重
 * lambda 分发。所有公开 setter 遵循「先写 state 再转发」模式：
 * ```kotlin
 * var followMode: Boolean
 *     get() = state.followMode
 *     set(v) { state.followMode = v; currentEngine?.followMode = v }
 * ```
 */
class SbMapHostContainer @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null,
    defStyleAttr: Int = 0
) : FrameLayout(context, attrs, defStyleAttr), SbMapOverlayHost {

    companion object {
        /**
         * 兜底开关：true 时禁止创建任何地图引擎
         * （GL 渲染线程 / OSM 瓦片线程 / Choreographer 逐帧同步全部不启动）。
         * 正常情况保持 false，由懒加载 + 按需销毁机制控制引擎生命周期。
         */
        @Volatile
        var engineDisabled = false
    }

    // ═══════════════════════════════════════════
    // 引擎实例
    // ═══════════════════════════════════════════

    /** 当前引擎（统一 ISbMapEngine 接口类型，非具体类） */
    private var currentEngine: ISbMapEngine? = null

    /** Host 是否处于 resumed 状态（用于创建引擎时恢复生命周期） */
    private var hostResumed: Boolean = false

    /** 懒加载标记：是否已被要求显示地图（onResume / setMapVisible(true) 置 true） */
    private var engineRequested: Boolean = false

    // ═══════════════════════════════════════════
    // 状态缓存（引擎重建时的重放源，source of truth）
    // ═══════════════════════════════════════════

    /** 地图引擎全部可重放状态（替代原 33 个手动缓存字段） */
    private val state = SbMapState()

    /**
     * 懒加载入口：容器需要显示地图时才创建引擎（GL 线程/OSM 瓦片/Choreographer 才启动）。
     * 主界面预创建 fragment 时若立即创建 OSM/GL 引擎，即使随后被 hide，
     * 生命周期仍是 RESUMED，onResume 会重新唤醒引擎，导致隐藏的地图引擎
     * 持续占用主线程（GL 渲染 + Choreographer 60fps 同步）引发点击超时 ANR。
     */
    private fun ensureEngine() {
        if (engineDisabled) return
        engineRequested = true
        if (currentEngine == null) {
            engineDestroyed = false
            createEngine()
        }
    }

    private fun createEngine() {
        val engine = SbMapEngineType.create(context)
        currentEngine = engine
        addView(engine.view, LayoutParams(LayoutParams.MATCH_PARENT, LayoutParams.MATCH_PARENT))

        // 重放全部状态（含回调绑定，由 SbMapState.replayTo 一次性完成）
        state.replayTo(engine)

        // 回调同步（Host 层回调可能在 replayTo 之后被外部覆盖，因此这里再次绑定一次）
        syncCallbacksToEngine(engine)

        // 恢复生命周期（PRO 的 OSM MapView 依赖 onResume 才能加载瓦片/响应手势）
        if (engine.caps.needsLifecycle && hostResumed) {
            engine.onResume()
        }

        invalidate()
    }

    /**
     * 把 Host 层外部覆盖的回调再次同步到新引擎。
     * （state.replayTo 负责同步 state 中保存的回调值，但 Host 层回调字段有自己
     * 的独立 setter — 当外部在引擎创建前设置回调时，state 里的值就是最新的，
     * 因此此方法主要是防御性兜底，防止未来新增回调时漏同步。）
     */
    private fun syncCallbacksToEngine(engine: ISbMapEngine) {
        _onMapClicked?.let { engine.onMapClicked = it }
        _onMapLoadComplete?.let { engine.onMapLoadComplete = it }
        _onZoomInClick?.let { engine.onZoomInClick = it }
        _onZoomOutClick?.let { engine.onZoomOutClick = it }
        _onRecenterClick?.let { engine.onRecenterClick = it }
        _onResetViewClick?.let { engine.onResetViewClick = it }
        _onFollowClick?.let { engine.onFollowClick = it }
        _on3DModeClick?.let { engine.on3DModeClick = it }
        _onPresetClick?.let { engine.onPresetClick = it }
    }

    // ═══════════════════════════════════════════
    // 地图数据
    // ═══════════════════════════════════════════

    /** state 中是否已有底图（含全量 diff）：页面重建引擎前判断是否还需要补写底图 */
    val hasMapData: Boolean get() = state.mapData != null || state.fullDiff != null

    fun setMapData(data: SbGridMapData) {
        // 整幅底图替换：此前累积的增量（相对旧底图）全部作废
        state.clearPendingMapDiff()
        state.mapData = data
        currentEngine?.setMapData(data)
    }

    fun applyFullDiff(data: ByteArray, w: Int, h: Int, ox: Double, oy: Double, res: Double) {
        // 全量包同样是整幅底图替换，旧增量作废
        state.clearPendingMapDiff()
        state.fullDiff = SbMapState.FullDiffParams(data, w, h, ox, oy, res)
        currentEngine?.applyFullDiff(data, w, h, ox, oy, res)
    }

    /**
     * 建图首增量种子差分：创建空白底图 + 写入 changed。
     * 与 [applyFullDiff] / [applyMapDiff] 一起构成建图数据流完整路径。
     */
    fun applySeedDiff(changed: List<List<Int>>, w: Int, h: Int, ox: Double, oy: Double, res: Double) {
        state.clearPendingMapDiff()
        currentEngine?.applySeedDiff(changed, w, h, ox, oy, res)
    }

    fun applyMapDiff(changed: List<List<Int>>, ox: Double? = null, oy: Double? = null) {
        // 先累积再转发：隐藏时引擎已销毁，只能靠 state 累积，切回重建时由 replayTo 补放；
        // 引擎在线时累积也保留一份，避免"刚写入引擎就被 setMapVisible(false) 销毁"而丢帧。
        state.accumulateMapDiff(changed)
        currentEngine?.applyMapDiff(changed, ox, oy)
    }

    /** 隐藏期间增量累积是否溢出（溢出时调用方应重新拉取整图） */
    fun consumePendingDiffOverflow(): Boolean = state.consumePendingDiffOverflow()

    /** 消费已知区域扩展标志（仅建图引擎有效，详见 [ISbMapEngine.consumeKnownBoxExpanded]） */
    fun consumeKnownBoxExpanded(): Boolean =
        currentEngine?.consumeKnownBoxExpanded() ?: false

    /** 判断地图布局是否一致（仅建图引擎有效，详见 [ISbMapEngine.isSameLayout]） */
    fun isSameLayout(w: Int, h: Int, ox: Double, oy: Double, res: Double): Boolean =
        currentEngine?.isSameLayout(w, h, ox, oy, res) ?: false

    /** 作废当前底图（全量替换窗口期防止增量写入旧布局错位） */
    fun invalidateMapBase() {
        currentEngine?.invalidateMapBase()
    }

    fun clearMap() {
        state.clearPendingMapDiff()
        state.mapData = null
        state.fullDiff = null
        state.markers.clear()
        state.areas.clear()
        state.trail.clear()
        state.navPath = null
        currentEngine?.clearMap()
    }

    // ═══════════════════════════════════════════
    // 标记 / 区域
    // ═══════════════════════════════════════════

    /**
     * 添加或更新标注点：id 非空且已存在时原地替换，避免拖动过程中列表出现
     * 「少一个 → 补回来」的中间态（渲染层同理，见 SbMapView.addMarker）。
     */
    override fun addMarker(marker: SbMapMarker) {
        if (marker.id.isNotEmpty()) {
            val index = state.markers.indexOfFirst { it.id == marker.id }
            if (index >= 0) {
                state.markers[index] = marker
                currentEngine?.addMarker(marker)
                return
            }
        }
        state.markers += marker
        currentEngine?.addMarker(marker)
    }

    override fun removeMarker(id: String) {
        state.markers.removeAll { it.id == id }
        currentEngine?.removeMarker(id)
    }

    override fun clearMarkers() {
        state.markers.clear()
        currentEngine?.clearMarkers()
    }

    fun setMarkers(markers: List<SbMapMarker>) {
        state.markers.clear()
        state.markers += markers
        currentEngine?.let { e ->
            e.clearMarkers()
            markers.forEach { e.addMarker(it) }
        }
    }

    override fun addArea(area: SbMapArea) {
        state.areas += area
        currentEngine?.addArea(area)
    }

    fun removeArea(name: String) {
        state.areas.removeAll { it.name == name }
        // 引擎无统一删除接口：清空后重建缓存列表（所有引擎一致）
        currentEngine?.let { e ->
            e.clearAreas()
            state.areas.forEach { e.addArea(it) }
        }
    }

    override fun clearAreas() {
        state.areas.clear()
        currentEngine?.clearAreas()
    }

    fun setAreas(areas: List<SbMapArea>) {
        state.areas.clear()
        state.areas += areas
        currentEngine?.let { e ->
            e.clearAreas()
            areas.forEach { e.addArea(it) }
            e.view.invalidate()
        }
    }

    override val markers: List<SbMapMarker> get() = state.markers
    val areas: List<SbMapArea> get() = state.areas

    /**
     * 切换地图绘制模式（区域绘制时禁用 pan/zoom 手势）。
     * 转发到当前引擎的统一接口。
     */
    override fun setDrawingMode(active: Boolean) {
        currentEngine?.setDrawingMode(active)
    }

    /** 世界坐标 → 屏幕像素（转发当前引擎；引擎不支持投影时返回 null） */
    override fun worldToScreen(worldX: Double, worldY: Double): Pair<Float, Float>? =
        currentEngine?.worldToScreen(worldX, worldY)

    /** 区域顶点拖动：转发当前引擎（引擎不支持时返回 false，调用方退化为点选后移动） */
    override fun setVertexDragHandler(handler: SbVertexDragHandler?): Boolean =
        currentEngine?.setVertexDragHandler(handler) ?: false

    /** 矩形框选：转发当前引擎（引擎不支持时返回 false，调用方退化为逐点绘制） */
    override fun setRectDrawHandler(handler: SbRectDrawHandler?): Boolean =
        currentEngine?.setRectDrawHandler(handler) ?: false

    override fun dpToPx(dp: Float): Float = dp * resources.displayMetrics.density

    // ═══════════════════════════════════════════
    // 机器人
    // ═══════════════════════════════════════════

    var robotX: Double
        get() = state.robotX
        set(value) { state.robotX = value; currentEngine?.robotX = value }

    var robotY: Double
        get() = state.robotY
        set(value) { state.robotY = value; currentEngine?.robotY = value }

    var robotAngle: Double
        get() = state.robotAngle
        set(value) { state.robotAngle = value; currentEngine?.robotAngle = value }

    var showRobot: Boolean
        get() = state.showRobot
        set(value) { state.showRobot = value; currentEngine?.showRobot = value }

    /** 地图区域背景透明：去掉引擎底色（清屏/瓦片加载前背景），露出宿主卡片背景 */
    var transparentBackground: Boolean
        get() = state.transparentBackground
        set(value) {
            state.transparentBackground = value
            currentEngine?.transparentBackground = value
        }

    var hasRealRobotPos: Boolean
        get() = state.hasRealRobotPos
        set(value) { state.hasRealRobotPos = value; currentEngine?.hasRealRobotPos = value }

    fun addTrailPoint(x: Double, y: Double) {
        state.trail += Pair(x, y)
        currentEngine?.addTrailPoint(x, y)
    }

    fun clearTrail() {
        state.trail.clear()
        currentEngine?.clearTrail()
    }

    /** 当前轨迹点数（debug 用；优先读引擎真实长度，兜底用状态镜像） */
    val trailSize: Int get() = currentEngine?.trailSize ?: state.trail.size

    var followMode: Boolean
        get() = state.followMode
        set(value) { state.followMode = value; currentEngine?.followMode = value }

    fun recenterOnRobot() {
        currentEngine?.recenterOnRobot()
    }

    fun followOnRobot() {
        currentEngine?.followOnRobot()
    }

    // ═══════════════════════════════════════════
    // 导航
    // ═══════════════════════════════════════════

    var navGoalX: Double?
        get() = state.navGoalX
        set(value) { state.navGoalX = value; currentEngine?.navGoalX = value }

    var navGoalY: Double?
        get() = state.navGoalY
        set(value) { state.navGoalY = value; currentEngine?.navGoalY = value }

    /** 导航原点 X（栅格世界坐标）；赋值后自动显示原点标记 */
    var navOriginX: Double?
        get() = state.navOriginX
        set(value) {
            state.navOriginX = value
            updateNavOriginVisibility()
            syncNavOriginToEngine()
        }

    /** 导航原点 Y（栅格世界坐标）；赋值后自动显示原点标记 */
    var navOriginY: Double?
        get() = state.navOriginY
        set(value) {
            state.navOriginY = value
            updateNavOriginVisibility()
            syncNavOriginToEngine()
        }

    /** 是否显示导航原点标记；与 [navOriginX]/[navOriginY] 联动,任一非空即自动显示 */
    var showNavOrigin: Boolean
        get() = state.showNavOrigin
        set(value) {
            state.showNavOrigin = value
            syncNavOriginToEngine()
        }

    private fun updateNavOriginVisibility() {
        state.showNavOrigin = state.navOriginX != null || state.navOriginY != null
    }

    private fun syncNavOriginToEngine() {
        currentEngine?.navOriginX = state.navOriginX
        currentEngine?.navOriginY = state.navOriginY
        currentEngine?.showNavOrigin = state.showNavOrigin
        currentEngine?.invalidateThrottled()
    }

    /** 设置导航目标（属性等价写法 [navGoalX]/[navGoalY]） */
    fun setNavGoal(x: Double, y: Double) {
        navGoalX = x
        navGoalY = y
    }

    /** 设置导航路径点序列；元素可为 null 表示段边界（障碍处断开）；不支持的引擎（接口默认 no-op）自动忽略 */
    fun setNavPath(path: List<Pair<Double, Double>>) {
        state.navPath = path
        currentEngine?.setNavPath(path)
    }

    /**
     * 设置本次作业的路径着色区间：区间外画灰；区间内 [SbNavExecRange.doneTo] 之前画完成色、
     * 之后画强调色；null = 整条都用强调色（整条路径作业/续打）。
     * 先写 state 再转发当前引擎，切换引擎后由 [SbMapState.replayTo] 恢复。
     */
    fun setNavSegExec(range: SbNavExecRange?) {
        state.navSegExec = range
        currentEngine?.setNavSegExec(range)
    }

    /**
     * 设置段号标签（世界坐标中点 + 0-based 段号），在每段中点绘制段号；空列表清除。
     * 先写 state 再转发当前引擎，切换引擎后由 [SbMapState.replayTo] 恢复。
     */
    fun setSegmentLabels(labels: List<SbSegmentLabel>) {
        state.segmentLabels = labels
        currentEngine?.setSegmentLabels(labels)
    }

    /** 清除导航目标/原点/路径；不支持的引擎自动忽略 */
    fun clearNav() {
        state.navGoalX = null
        state.navGoalY = null
        state.navPath = null
        // 段范围配色一并清空，避免清路径后残留上一轮/上一区域的"执行段"配色
        state.navSegExec = null
        // 段号标签属于路径，一并清掉
        state.segmentLabels = null
        state.navOriginX = null
        state.navOriginY = null
        state.showNavOrigin = false
        currentEngine?.clearNav()
        currentEngine?.setNavSegExec(null)
        currentEngine?.setSegmentLabels(emptyList())
        syncNavOriginToEngine()
    }

    // ═══════════════════════════════════════════
    // 交互模式 / UI
    // ═══════════════════════════════════════════

    var mode: SbMapMode
        get() = state.mode
        set(value) { state.mode = value; currentEngine?.mode = value }

    var showZoomToolbar: Boolean
        get() = state.showToolbar
        set(value) { state.showToolbar = value; currentEngine?.showZoomToolbar = value }

    var isMapping: Boolean
        get() = state.isMapping
        set(value) { state.isMapping = value; currentEngine?.isMapping = value }

    /** 摇杆手动驾驶中：转发到当前引擎，渲染器用更大的 camera target 阈值避免闪屏 */
    var isDriving: Boolean
        get() = currentEngine?.isDriving ?: false
        set(value) { currentEngine?.isDriving = value }

    /** 简化渲染模式（建图测试用）：转发到当前引擎 */
    var simpleRenderMode: Boolean
        get() = currentEngine?.simpleRenderMode ?: false
        set(value) { currentEngine?.simpleRenderMode = value }

    var cornerRadius: Float
        get() = state.cornerRadius
        set(value) { state.cornerRadius = value; currentEngine?.cornerRadius = value }

    /** 选点模式（显示十字准星） */
    var pickMode: Boolean
        get() = state.pickMode
        set(value) { state.pickMode = value; currentEngine?.pickMode = value }

    fun applyAppTheme() {
        state.themeApplied = true
        currentEngine?.applyAppTheme()
    }

    var themeColors: SbThemeColors?
        get() = state.explicitTheme
        set(value) {
            state.explicitTheme = value
            if (value != null) currentEngine?.themeColors = value
        }

    /** 地图尺寸/面积（传入外部已知值，避免按栅格计算） */
    fun setMapDimensions(widthM: Double, heightM: Double, areaM2: Double) {
        state.dims = Triple(widthM, heightM, areaM2)
        currentEngine?.setMapDimensions(widthM, heightM, areaM2)
    }

    fun resetZoom() {
        currentEngine?.resetZoom()
    }

    /** 取消进行中的平滑适应（resetZoom 分帧逼近），手动驾驶开始时调用 */
    fun cancelSmoothFit() {
        currentEngine?.cancelSmoothFit()
    }

    fun switchTo2D() {
        currentEngine?.switchTo2D()
    }

    fun setCameraTarget(x: Float, z: Float) {
        currentEngine?.setCameraTarget(x, z)
    }

    /** 十字准星指向的世界坐标（无地图数据时返回 null） */
    fun calcCrosshairWorld(): Pair<Double, Double>? =
        currentEngine?.calcCrosshairWorld()

    fun invalidateThrottled() {
        currentEngine?.invalidateThrottled()
    }

    val mapTransform: SbViewTransform
        get() = currentEngine?.mapTransform ?: SbViewTransform()

    val rawBytes: ByteArray?
        get() = currentEngine?.rawBytes

    val isTwoD: Boolean
        get() = currentEngine?.isTwoD ?: true

    val viewLocked: Boolean
        get() = currentEngine?.viewLocked ?: false

    override fun invalidate() {
        super.invalidate()
        currentEngine?.view?.invalidate()
    }

    // ═══════════════════════════════════════════
    // 回调
    // ═══════════════════════════════════════════

    // 回调字段独立存储（Host 层 setter 会先写入 state，再同步到当前引擎）。
    // 这样做的好处：① 切换引擎时通过 state.replayTo 自动恢复；② 外部 getter 能读到最新值。

    private var _onMapClicked: ((Double, Double) -> Unit)? = null
    /** 地图点击回调（统一 Double 精度；各引擎内部按需要做类型转换） */
    var onMapClicked: ((Double, Double) -> Unit)?
        get() = _onMapClicked
        set(value) {
            _onMapClicked = value
            currentEngine?.onMapClicked = value
        }

    private var _onMapLoadComplete: (() -> Unit)? = null
    var onMapLoadComplete: (() -> Unit)?
        get() = _onMapLoadComplete
        set(value) {
            _onMapLoadComplete = value
            currentEngine?.onMapLoadComplete = value
        }

    private var _onZoomInClick: (() -> Unit)? = null
    var onZoomInClick: (() -> Unit)?
        get() = _onZoomInClick
        set(value) {
            _onZoomInClick = value
            currentEngine?.onZoomInClick = value
        }

    private var _onZoomOutClick: (() -> Unit)? = null
    var onZoomOutClick: (() -> Unit)?
        get() = _onZoomOutClick
        set(value) {
            _onZoomOutClick = value
            currentEngine?.onZoomOutClick = value
        }

    private var _onRecenterClick: (() -> Unit)? = null
    var onRecenterClick: (() -> Unit)?
        get() = _onRecenterClick
        set(value) {
            _onRecenterClick = value
            currentEngine?.onRecenterClick = value
        }

    private var _onFollowClick: (() -> Unit)? = null
    var onFollowClick: (() -> Unit)?
        get() = _onFollowClick
        set(value) {
            _onFollowClick = value
            currentEngine?.onFollowClick = value
        }

    private var _onResetViewClick: (() -> Unit)? = null
    var onResetViewClick: (() -> Unit)?
        get() = _onResetViewClick
        set(value) {
            _onResetViewClick = value
            currentEngine?.onResetViewClick = value
        }

    private var _on3DModeClick: (() -> Unit)? = null
    var on3DModeClick: (() -> Unit)?
        get() = _on3DModeClick
        set(value) {
            _on3DModeClick = value
            currentEngine?.on3DModeClick = value
        }

    private var _onPresetClick: (() -> Unit)? = null
    /** 方位/预设切换（点击标签循环切换到下一个）；无此能力的引擎自动忽略 */
    var onPresetClick: (() -> Unit)?
        get() = _onPresetClick
        set(value) {
            _onPresetClick = value
            currentEngine?.onPresetClick = value
        }

    // ═══════════════════════════════════════════
    // PRO / OSM 特有（非 PRO 引擎下走接口默认空实现 = no-op）
    // ═══════════════════════════════════════════

    var tileSource: SbOsmTileSource?
        get() = state.tileSource
        set(value) {
            state.tileSource = value
            if (value != null) currentEngine?.tileSource = value
        }

    var showGridTexture: Boolean
        get() = state.showGridTexture
        set(value) {
            state.showGridTexture = value
            currentEngine?.showGridTexture = value
        }

    /** 设置栅格地图原点经纬度（对齐 OSM 底图）；其他引擎 no-op */
    fun setMapGpsOrigin(lat: Double, lng: Double) {
        state.gpsOrigin = Pair(lat, lng)
        state.gpsOriginSet = true
        currentEngine?.setMapGpsOrigin(lat, lng)
    }

    /** 自适应缩放到整图（PRO=含所有标注；其他引擎 no-op） */
    fun zoomToFit() {
        currentEngine?.zoomToFit()
    }

    /** PRO 引擎的相机/瓦片控制句柄（非 PRO 时为 null） */
    val proView: com.subei.ros2grindmaster.widget.sbMapCommon.engine.sbMapOsm.view.SbMapOsmView?
        get() = (currentEngine as? com.subei.ros2grindmaster.widget.sbMapCommon.engine.sbMapOsm.container.SbMapOsmContainer)?.proView

    val osmMapView: org.osmdroid.views.MapView?
        get() = (currentEngine as? com.subei.ros2grindmaster.widget.sbMapCommon.engine.sbMapOsm.container.SbMapOsmContainer)?.osmMapView

    val glMapView: com.subei.ros2grindmaster.widget.sbMapCommon.view.SbMapView?
        get() = (currentEngine as? com.subei.ros2grindmaster.widget.sbMapCommon.engine.sbMapOsm.container.SbMapOsmContainer)?.glMapView

    // ═══════════════════════════════════════════
    // 生命周期（宿主页面必须显式调用；PRO 的 OSM 底图依赖）
    // ═══════════════════════════════════════════

    fun onResume() {
        hostResumed = true
        // 懒加载：首次显示时才创建引擎（避免隐藏 fragment 常驻引擎占满主线程）
        ensureEngine()
        currentEngine?.takeIf { it.caps.needsLifecycle }?.onResume()
    }

    fun onPause() {
        hostResumed = false
        currentEngine?.takeIf { it.caps.needsLifecycle }?.onPause()
    }

    fun onDestroy() {
        destroyCurrentEngine()
    }

    /** 销毁当前引擎并标记已销毁，防止 onDetachedFromWindow 重复销毁 */
    private var engineDestroyed = false
    private fun destroyCurrentEngine() {
        if (engineDestroyed) return
        engineDestroyed = true
        currentEngine?.let { e ->
            if (e.caps.needsLifecycle) e.onDestroy()
            runCatching { removeView(e.view) }
        }
        currentEngine = null
    }

    /**
     * 控制地图的可见性（Fragment Tab 切换时调用）。
     *
     * 透明 GL Surface（setZOrderMediaOverlay）会浮在窗口顶层，
     * 即使 Fragment 被 hide 仍持续渲染。此方法暂停/恢复 GL 渲染
     * 并切换 SurfaceView 的 visibility，确保切换 Tab 后地图不再可见。
     */
    fun setMapVisible(visible: Boolean) {
        if (visible) {
            visibility = VISIBLE
            onResume()                    // ensureEngine 创建引擎
        } else {
            // 销毁前快照视图状态（中心/缩放/旋转/锁定），重建后由 replayTo 恢复，
            // 避免切 Tab 再回来时视角重置为默认（"操作有点怪"）。
            // 仅在已有地图数据时保存，防止无数据页面的默认视图污染后续恢复。
            // captureViewState() 返回 null（尚未完成自动适应）时清空 savedView，
            // 保证切回后 setMapData 重新 fitToWalkableArea 自动适应。
            if (state.mapData != null || state.fullDiff != null) {
                state.savedView = currentEngine?.captureViewState()
            }
            onPause()
            visibility = INVISIBLE
            // Tab 切走：彻底销毁引擎，释放 GL 渲染线程 / OSM 瓦片线程 / Choreographer，
            // 与"关闭地图"等效，避免隐藏引擎持续占用主线程导致点击超时(ANR)
            destroyCurrentEngine()
        }
    }

    override fun onDetachedFromWindow() {
        super.onDetachedFromWindow()
        destroyCurrentEngine()
    }
}
