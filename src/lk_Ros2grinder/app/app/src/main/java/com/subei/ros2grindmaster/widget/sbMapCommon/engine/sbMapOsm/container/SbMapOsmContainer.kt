package com.subei.ros2grindmaster.widget.sbMapCommon.engine.sbMapOsm.container

import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.util.AttributeSet
import android.view.Gravity
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.manager.mapThemeColors
import com.subei.ros2grindmaster.widget.sbMapCommon.api.ISbMapEngine
import com.subei.ros2grindmaster.widget.sbMapCommon.api.SbMapEngineCaps
import com.subei.ros2grindmaster.widget.sbMapCommon.api.SbMapOverlayHost
import com.subei.ros2grindmaster.widget.sbMapCommon.api.SbRectDrawHandler
import com.subei.ros2grindmaster.widget.sbMapCommon.api.SbVertexDragHandler
import com.subei.ros2grindmaster.widget.sbMapCommon.container.SbMapContainerBase
import com.subei.ros2grindmaster.widget.util.dp
import com.subei.ros2grindmaster.widget.util.visibleIf
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbGridMapData
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapArea
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapDiff
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapMarker
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapMode
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbNavExecRange
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbOsmTileSource
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbSegmentLabel
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbThemeColors
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapViewState
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbViewTransform
import com.subei.ros2grindmaster.widget.sbMapCommon.engine.sbMapOsm.view.SbMapOsmView
import com.subei.ros2grindmaster.widget.sbMapCommon.ui.SbCompassView
import com.subei.ros2grindmaster.widget.sbMapCommon.ui.SbMapCrosshairView
import org.osmdroid.views.MapView
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.cancel
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext

/**
 * SbMapOsmContainer — 带悬浮工具栏的双层地图容器（PRO 引擎实现 ISbMapEngine 统一接口）
 *
 * 继承 [com.subei.ros2grindmaster.widget.sbMapCommon.container.SbMapContainerBase]
 * 复用「底部工具栏转发 + 左上角尺寸卡片」样板；本类只保留 OSM 专属逻辑
 * （OSM 底图 + GL 叠加、GPS 锚点对齐、视图状态捕获/恢复等）。
 *
 * 布局结构（悬浮叠加，对齐 SbMapGlContainer / SbMapCanvas3dContainer）：
 * ┌─────────────────────────────┐
 * │                             │
 * │  SbMapOsmView (MATCH_PARENT)│  ← OSM 底图 + 透明 OGL 叠加
 * │                             │
 * │  ┌─────────────────────┐    │
 * │  │ 底部悬浮工具栏       │    │  ← gravity=BOTTOM（SbMapToolbarDelegate 统一）
 * │  └─────────────────────┘    │
 * └─────────────────────────────┘
 */
class SbMapOsmContainer @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null,
) : SbMapContainerBase(context, attrs),
    ISbMapEngine,
    SbMapOverlayHost {

    // ── ISbMapEngine.caps ──────────────────────
    override val caps: SbMapEngineCaps =
        SbMapEngineCaps(supportsGPS = true, needsLifecycle = true)

    /** 双层地图视图 */
    val proView: SbMapOsmView = SbMapOsmView(context)

    /** OSM MapView 快捷访问 */
    val osmMapView: MapView get() = proView.osmMapView

    /** 透明 OGL 叠加层快捷访问 */
    val glMapView: com.subei.ros2grindmaster.widget.sbMapCommon.view.SbMapView get() = proView.glMapView

    /** IO 线程作用域（Base64 解码等耗时操作） */
    private val ioScope = CoroutineScope(SupervisorJob() + Dispatchers.IO)

    /** UI 作用域（RobotManager Flow 收集等主线程操作） */
    private val viewScope = CoroutineScope(SupervisorJob() + Dispatchers.Main.immediate)

    /** 尺寸卡片仅在栅格纹理已上传（本视图确实有地图）时才显示长宽/面积 */
    override val hasMapGrid: Boolean
        get() = glMapView.mapW > 0 && glMapView.mapH > 0

    // ═══════════════════════════════════════════
    // 十字准星（选点模式，对齐 SbMapGlContainer / SbMapCanvas3dContainer）
    // ═══════════════════════════════════════════

    private val crosshair = SbMapCrosshairView(context).apply { visibility = GONE }

    // ═══════════════════════════════════════════
    // 左上角尺寸信息卡片 + 右上角罗盘（对齐 SbMapGlContainer）
    // ═══════════════════════════════════════════

    /** 罗盘视图（右上角，OSM 为纯 2D 俯视，yaw 固定 0 不旋转） */
    val compassView: SbCompassView = SbCompassView(context)

    // ── ISbMapEngine.themeColors 接口：可空版本，内部非空主题缓存 ──
    private var _explicitTheme: SbThemeColors? = null
    private var _internalTheme: SbThemeColors = mapThemeColors()
    override var themeColors: SbThemeColors?
        get() = _explicitTheme
        set(value) {
            _explicitTheme = value
            // null（引擎切换重放默认值）时回退到统一地图配色（free=unknown=bg），
            // 保证地图区域/OSM 背景始终跟随当前主题而非固定深色
            val theme = value ?: mapThemeColors()
            _internalTheme = theme
            toolbar.applyTheme(theme)
            // 栅格层强制不透明（alpha=1f），让单色栅格完全盖住 OSM 底图，
            // 避免半透明混色导致条纹/脏色——实现"单色底+障碍"统一视觉
            applyTextureOpaqueForTheme()
            // 同步到 GL 渲染层（SbMapView.theme setter 会重建栅格纹理 + requestRender）
            glMapView.theme = theme
            // OSM 底图背景色：与栅格底色一致，栅格未覆盖区域也显示单色
            proView.setOsmBackgroundColor(theme.bg)
            // HUD 上色（罗盘 + 尺寸卡片）
            applyInfoTheme()
        }

    /**
     * 透明模式下是否显示栅格地图纹理。
     * 设为 true 可在 OSM 底图上叠加半透明栅格地图。
     */
    override var showGridTexture: Boolean
        get() = proView.showGridTexture
        set(value) { proView.showGridTexture = value }

    /**
     * 地图区域背景透明：瓦片加载前/空白处不绘制底色，露出宿主卡片背景。
     * 深色皮肤压暗遮罩同时失效；OSM 瓦片正常加载时仍显示底图。
     * 注意：不触碰 GL 层的 transparentBackground（PRO 引擎内部始终为透明叠加模式）。
     */
    override var transparentBackground: Boolean = false
        set(value) {
            field = value
            proView.transparentBackground = value
            // 透明叠加关闭时强制 GL 不透明清屏（清屏色 = 主题 bg），
            // 无论深浅主题都不再依赖 Surface 透明合成（部分设备透明失败会整块发黑）
            glMapView.renderer.forceOpaqueInTransparent = !value
            proView.setOsmBackgroundColor(if (value) android.graphics.Color.TRANSPARENT else glMapView.theme.bg)
            glMapView.requestMapRender()
        }

    /** OSM 瓦片图源（默认标准地图 MAPNIK）；接口允许 null，PRO 始终非空 */
    override var tileSource: SbOsmTileSource?
        get() = proView.tileSource
        set(value) { if (value != null) proView.tileSource = value }

    /** OSM 最小缩放级别（适应可行走区后自动设置） */
    val osmMinZoom: Double get() = proView.osmMinZoom

    /** OSM 最大缩放级别（默认 minZoom + 14） */
    val osmMaxZoom: Double get() = proView.osmMaxZoom

    // ═══════════════════════════════════════════
    // SbMapToolbarDelegate.Host 状态查询回调
    // ═══════════════════════════════════════════

    override fun isFollowActive(): Boolean = followActive
    // PRO 引擎为纯 2D，无需 2D/3D 区分
    override fun toolbarIsTwoD(): Boolean = true
    // 正北按钮固定显示“正北”，点击复位旋转角
    override fun presetLabel(): String? = "正北"
    // 锁定状态（转发 OSM 视图，与 GL 引擎行为一致）
    override fun toolbarIsViewLocked(): Boolean = proView.viewLocked

    // ═══════════════════════════════════════════
    // SbMapToolbarDelegate.Host 默认行为回调
    // ═══════════════════════════════════════════

    override fun defaultZoomIn() {
        proView.zoomInStep()
    }

    override fun defaultZoomOut() {
        proView.zoomOutStep()
    }

    override fun defaultToggleFollow() {
        followActive = !followActive
        if (followActive) {
            proView.followRobot(animate = false)
        } else {
            proView.zoomToFit()
        }
        toolbar.refreshToggleStates()
    }

    /** 正北：复位 OSM 底图旋转角为 0°，并同步 GL 层 */
    override fun defaultCyclePreset() {
        proView.resetOrientationNorth()
        toolbar.refreshToggleStates()
    }

    /** 锁定/解锁视角：冻结地图手势（转发 OSM 视图，与 GL 引擎一致） */
    override fun defaultToggleLock() {
        proView.viewLocked = !proView.viewLocked
        toolbar.refreshToggleStates()
    }

    // ═══════════════════════════════════════════
    // 跟随状态（独立字段，Host 查询 isFollowActive 使用）
    // ═══════════════════════════════════════════

    private var followActive: Boolean = false

    // OSM 无 2D/3D/预设切换，设为 null（其余回调由基类 SbMapContainerBase 转发）
    override var on3DModeClick: (() -> Unit)? = null
    override var onPresetClick: (() -> Unit)? = null

    // ═══════════════════════════════════════════
    // 交互模式（ISbMapEngine override）
    // ═══════════════════════════════════════════

    override var mode: SbMapMode = SbMapMode.FREE
        set(value) {
            field = value
            toolbar.updateVisibilityForMode(value)
        }

    override var isDriving: Boolean = false

    override var simpleRenderMode: Boolean = false

    override var hasRealRobotPos: Boolean = false

    init {
        // 先应用一次当前主题，保证 toolbar 初始化时颜色已设置
        toolbar.applyTheme(SbThemeColors.fromThemeColors(ThemeManager.currentColors))

        // 1. 底层地图（全屏铺满，工具栏悬浮在其上方）
        addView(
            proView,
            LayoutParams(LayoutParams.MATCH_PARENT, LayoutParams.MATCH_PARENT)
        )

        // 2. 十字准星（选点模式居中覆盖，不消费触摸）
        addView(
            crosshair,
            LayoutParams(LayoutParams.MATCH_PARENT, LayoutParams.MATCH_PARENT)
        )

        // 3. 尺寸信息卡片（左上角，对齐 SbMapGlContainer）
        val dimLp = LayoutParams(LayoutParams.WRAP_CONTENT, LayoutParams.WRAP_CONTENT).apply {
            gravity = Gravity.TOP or Gravity.START
            setMargins(dp(14), dp(16), 0, 0)
        }
        addView(dimRoot, dimLp)

        // 4. 罗盘（右上角，PRO 为纯 2D 俯视，yaw 固定 0° 不旋转）
        val compassLp = LayoutParams(dp(64), dp(64)).apply {
            gravity = Gravity.TOP or Gravity.END
            topMargin = dp(12)
            rightMargin = dp(12)
        }
        addView(compassView, compassLp)

        // 5. 右侧纵向悬浮工具栏（原底部居中横条）。
        //    纵向贴右侧：放大/缩小排在最上方，拇指最容易够到；垂直居中不与右上角罗盘
        //    （compassLp 贴顶）打架，也不像底条那样压住地图下缘的内容。
        val barLp = LayoutParams(LayoutParams.WRAP_CONTENT, LayoutParams.WRAP_CONTENT).apply {
            gravity = Gravity.END or Gravity.CENTER_VERTICAL
            rightMargin = dp(12)
            topMargin = dp(12); bottomMargin = dp(12)
        }
        addView(toolbar.root, barLp)

        // PRO 为纯 2D 导航图，隐藏 2D/3D 按钮；正北/锁定与 GL 引擎保持一致
        toolbar.btnPerspective.visibility = GONE

        // OSM 模式默认启用栅格纹理叠加（叠加显示在 OSM 底图上）
        showGridTexture = true
        // 深色皮肤：GL 层强制不透明（清屏用主题背景色 + 栅格全不透明），
        // 覆盖 OSM 底图避免透明合成闪烁，且地图配色完全跟随主题；
        // 浅色皮肤：半透明叠加让 OSM 底图清晰可见
        applyTextureOpaqueForTheme()

        // 默认隐藏工具栏
        toolbar.isVisible = false

        // 订阅 RobotManager 尺寸变化（对齐 SbMapGlContainer）
        viewScope.launch {
            RobotManager.mapDimensions.collect { dims ->
                if (dims != null) {
                    setMapDimensions(dims.widthM, dims.heightM, dims.areaM2)
                } else {
                    // 地图列表没有可用的 width_m/height_m（如只剩缺元数据的平铺条目）：
                    // 清零外部尺寸，回退到栅格几何计算，避免尺寸卡片沿用上一张地图的数值
                    setMapDimensions(0.0, 0.0, 0.0)
                }
            }
        }

        // HUD 首次上色
        applyInfoTheme()

        setupOsmViewSync()
    }

    // ═══════════════════════════════════════════
    // OSM 视图变化 → 更新缩放标签
    // ═══════════════════════════════════════════

    private fun setupOsmViewSync() {
        proView.onOsmViewChanged = {
            // 节流 HUD 更新：缩放/拖动动画中每帧触发会闪烁文字，
            // 用 post 合并到同一 UI 帧
            scheduleHudUpdate()
        }
        // 用户手动拖动/缩放地图时自动退出跟随模式
        proView.onUserDrag = {
            if (followActive) {
                followActive = false
                toolbar.refreshToggleStates()
            }
        }
        // 初始刷新
        post {
            updateZoomLabel()
            updateScaleBar()
            updateMapDim()
        }
    }

    /** HUD 更新节流标记（避免动画中每帧更新文字闪烁） */
    private var hudUpdatePending = false

    /** 节流更新比例尺 + 尺寸卡片（合并到下一帧） */
    private fun scheduleHudUpdate() {
        if (hudUpdatePending) return
        hudUpdatePending = true
        post {
            hudUpdatePending = false
            updateScaleBar()
            updateMapDim()
        }
    }

    private fun updateZoomLabel() {
        // XML 工具条无 zoomLevelLabel，保留方法供 onOsmViewChanged 调用但不更新 UI
    }

    // ═══════════════════════════════════════════
    // HUD：尺寸卡片 + 比例尺（尺寸卡片逻辑由基类 SbMapContainerBase 提供）
    // ═══════════════════════════════════════════

    private fun updateScaleBar() {
        // OSM 瓦片地图的比例尺：基于 OSM zoom 级别计算米/像素
        // OSM tileSize=256px，1 tile at zoom Z = 360°/2^Z latitude ≈ 40075016.686 m / 2^Z
        val zoom = proView.osmZoom
        val tileSizePx = 256.0
        val metersPerTileEquator = 40_075_016.686 / Math.pow(2.0, zoom)
        val mpp = metersPerTileEquator / tileSizePx
        val barPx = dp(32f)
        updateScaleLabel((barPx * mpp).toFloat())
    }

    private fun applyInfoTheme() {
        val t = _internalTheme
        applyDimTheme(t)
        compassView.applyTheme(t)
        crosshair.applyTheme(t)
        // OSM 底图瓦片加载前的背景色跟随主题
        proView.setOsmBackgroundColor(t.bg)
        // 深色皮肤下压暗 OSM 底图瓦片
        proView.updateDarkTint()
    }

    // ═══════════════════════════════════════════
    // 跟随模式
    // ═══════════════════════════════════════════

    /**
     * 跟随模式开关。
     * 启用后，调用 [updateRobot] 会自动将地图居中到机器人位置。
     * 用户手动拖动地图时不会自动关闭跟随（由调用者决定）。
     */
    override var followMode: Boolean
        get() = followActive
        set(value) {
            followActive = value
            toolbar.refreshToggleStates()
            if (value) proView.followRobot(animate = false)
        }

    // ═══════════════════════════════════════════
    // 地图数据
    // ═══════════════════════════════════════════

    /**
     * 上一次 Base64 解码的源串与结果。
     *
     * [setMapData] 会被重复调用（WS 定时重推、页面切换后状态重放），每次都解码数 MB 的
     * Base64 是纯冗余开销。源串是同一个 String 实例时直接复用字节数组；同时让下游
     * [SbMapOsmView] 能通过数组身份判定「数据未变」，跳过整幅纹理烘焙与上传。
     */
    private var lastDecodedSource: String? = null
    private var lastDecodedBytes: ByteArray? = null

    /**
     * 底图代次：连续 setMapData 时，迟到的旧解码结果直接丢弃，
     * 避免快速切图/重放时旧图覆盖新图。
     */
    private var mapLoadGeneration = 0

    /**
     * 底图是否正在异步解码/上传。
     * 期间到达的增量 diff 先排队，底图就绪后再按序补放 —— 否则增量会写进旧底图，
     * 或在地图还没加载时被渲染器直接丢弃。
     */
    private var mapBaseLoading = false
    private val pendingDiffsUntilBase = ArrayDeque<SbMapDiff>()

    /** 从 [SbGridMapData] 设置栅格地图纹理；数据携带 GPS 锚点时自动对齐 OSM 底图 */
    override fun setMapData(data: SbGridMapData) {
        if (data.available) {
            // GPS 锚点（可选）须先于纹理数据设置
            val anchorLat = data.originLat
            val anchorLng = data.originLng
            if (anchorLat != null && anchorLng != null) {
                proView.setMapGpsOrigin(anchorLat, anchorLng)
            }
            val source = data.data
            val generation = ++mapLoadGeneration
            mapBaseLoading = true
            // 新底图到达：排队中的增量相对旧底图，作废
            pendingDiffsUntilBase.clear()
            // Base64 解码可能涉及数 MB 数据，移到 IO 线程避免主线程卡顿
            ioScope.launch {
                val cached = lastDecodedBytes
                val bytes = if (cached != null && source === lastDecodedSource) {
                    cached
                } else {
                    runCatching {
                        android.util.Base64.decode(source, android.util.Base64.DEFAULT).also {
                            lastDecodedSource = source
                            lastDecodedBytes = it
                        }
                    }.getOrNull()
                }
                withContext(Dispatchers.Main) {
                    // 更快的一次 setMapData 已接管：丢弃本次迟到的解码结果
                    if (generation != mapLoadGeneration) return@withContext
                    if (bytes == null) {
                        pendingDiffsUntilBase.clear()
                        mapBaseLoading = false
                        return@withContext
                    }
                    proView.setMapData(
                        bytes, data.width, data.height,
                        data.originX.toFloat(), data.originY.toFloat(), data.resolution.toFloat()
                    )
                    // 栅格到位后才显示左上角长宽/面积
                    updateMapDim()
                    // 底图就绪后再补放等待中的增量，保证写入的是新底图
                    mapBaseLoading = false
                    while (pendingDiffsUntilBase.isNotEmpty()) {
                        proView.applyMapDiff(pendingDiffsUntilBase.removeFirst())
                    }
                }
            }
        }
    }

    /** 设置栅格地图原点对应的 GPS 经纬度（OSM 底图对齐锚点） */
    override fun setMapGpsOrigin(lat: Double, lng: Double) {
        proView.setMapGpsOrigin(lat, lng)
    }

    /** 全量差分更新（3 参，OSM 层忽略 ox/oy/res） */
    fun applyFullDiff(data: ByteArray, w: Int, h: Int) {
        // 全量包已是完整底图：作废仍在解码的旧 setMapData 与排队增量
        mapLoadGeneration++
        mapBaseLoading = false
        pendingDiffsUntilBase.clear()
        proView.applyFullDiff(data, w, h)
        updateMapDim()
    }

    /** 全量差分更新（6 参标准签名，ox/oy/res 由纹理内部处理忽略） */
    override fun applyFullDiff(data: ByteArray, w: Int, h: Int, ox: Double, oy: Double, res: Double) {
        applyFullDiff(data, w, h)
    }

    /** 增量差分更新 */
    override fun applyMapDiff(changed: List<List<Int>>, ox: Double?, oy: Double?) {
        val diff = SbMapDiff(changed = changed, ox = ox ?: 0.0, oy = oy ?: 0.0)
        // 底图还在异步加载：先排队，避免增量写进旧图或写入未初始化的纹理
        if (mapBaseLoading) {
            pendingDiffsUntilBase.addLast(diff)
            return
        }
        proView.applyMapDiff(diff)
    }

    /** 增量差分更新（批量数组，隐藏页补放路径） */
    override fun applyMapDiff(indices: IntArray, values: IntArray, ox: Double?, oy: Double?) {
        val diff = SbMapDiff(indices = indices, values = values, ox = ox ?: 0.0, oy = oy ?: 0.0)
        if (mapBaseLoading) {
            pendingDiffsUntilBase.addLast(diff)
            return
        }
        proView.applyMapDiff(diff)
    }

    /** 清除地图纹理 */
    override fun clearMap() {
        // 释放解码缓存（大地图一份数 MB），避免清图后仍长期驻留
        lastDecodedSource = null
        lastDecodedBytes = null
        mapLoadGeneration++
        mapBaseLoading = false
        pendingDiffsUntilBase.clear()
        proView.clearMap()
        // 无地图：收起左上角长宽/面积
        updateMapDim()
    }

    // ═══════════════════════════════════════════
    // 标记
    // ═══════════════════════════════════════════

    override val markers: List<SbMapMarker> get() = proView.glMapView.markers
    override fun addMarker(marker: SbMapMarker) { proView.addMarker(marker) }
    override fun removeMarker(id: String) { proView.removeMarker(id) }
    override fun clearMarkers() { proView.clearMarkers() }
    fun setMarkers(markers: List<SbMapMarker>) { proView.setMarkers(markers) }

    // ═══════════════════════════════════════════
    // 区域
    // ═══════════════════════════════════════════

    override fun addArea(area: SbMapArea) { proView.addArea(area) }
    fun removeArea(name: String) { proView.removeArea(name) }
    override fun clearAreas() { proView.clearAreas() }
    fun setAreas(areas: List<SbMapArea>) { proView.setAreas(areas) }

    // ═══════════════════════════════════════════
    // 机器人位置与轨迹
    // ═══════════════════════════════════════════

    /**
     * 更新机器人位置。
     * 若 [followMode] 为 true，同时将地图居中到机器人。
     * 重复调用会自动更新位置和渲染。
     */
    fun updateRobot(x: Double, y: Double, angle: Double) {
        proView.updateRobot(x, y, angle)
        if (followActive) {
            proView.followRobot(animate = false)
        }
    }

    /** 添加轨迹点 */
    override fun addTrailPoint(x: Double, y: Double) {
        proView.addTrailPoint(x, y)
    }

    /** 清除全部轨迹 */
    override fun clearTrail() {
        proView.clearTrail()
    }

    // ═══════════════════════════════════════════
    // 导航
    // ═══════════════════════════════════════════

    /** 设置导航目标点 */
    fun setNavGoal(x: Double, y: Double) {
        proView.setNavGoal(x, y)
    }

    /** 设置导航路径 */
    override fun setNavPath(path: List<Pair<Double, Double>>) {
        proView.setNavPath(path)
    }

    /** 设置本次作业的路径着色区间（区间内分完成/待执行两色、区间外灰色；null = 整条强调色） */
    override fun setNavSegExec(range: SbNavExecRange?) {
        proView.setNavSegExec(range)
    }

    /** 设置段号标签（每段中点绘制段号）；空列表清除 */
    override fun setSegmentLabels(labels: List<SbSegmentLabel>) {
        proView.setSegmentLabels(labels)
    }

    /** 清除导航信息 */
    override fun clearNav() {
        proView.clearNav()
        navOriginX = null
        navOriginY = null
        showNavOrigin = false
    }

    /** 导航目标点 X（栅格坐标；属性式写入，自动同步 GL 渲染） */
    override var navGoalX: Double?
        get() = glMapView.navGoalX
        set(value) {
            glMapView.navGoalX = value
            glMapView.showNavGoal = value != null || glMapView.navGoalY != null
            proView.syncAndRender()
        }

    /** 导航目标点 Y（栅格坐标；属性式写入，自动同步 GL 渲染） */
    override var navGoalY: Double?
        get() = glMapView.navGoalY
        set(value) {
            glMapView.navGoalY = value
            glMapView.showNavGoal = value != null || glMapView.navGoalX != null
            proView.syncAndRender()
        }

    /** 导航原点 X（栅格坐标；属性式写入，自动同步 GL 渲染） */
    override var navOriginX: Double?
        get() = glMapView.navOriginX
        set(value) {
            glMapView.navOriginX = value
            glMapView.showNavOrigin = value != null || glMapView.navOriginY != null
            proView.syncAndRender()
        }

    /** 导航原点 Y（栅格坐标；属性式写入，自动同步 GL 渲染） */
    override var navOriginY: Double?
        get() = glMapView.navOriginY
        set(value) {
            glMapView.navOriginY = value
            glMapView.showNavOrigin = value != null || glMapView.navOriginX != null
            proView.syncAndRender()
        }

    /** 导航原点标记显隐 */
    override var showNavOrigin: Boolean
        get() = glMapView.showNavOrigin
        set(value) {
            glMapView.showNavOrigin = value
            proView.syncAndRender()
        }

    /** 机器人位置 X（栅格坐标；属性式写入，自动同步 GL 渲染） */
    override var robotX: Double
        get() = glMapView.robotX
        set(value) {
            glMapView.robotX = value
            proView.syncAndRender()
        }

    /** 机器人位置 Y（栅格坐标；属性式写入，自动同步 GL 渲染） */
    override var robotY: Double
        get() = glMapView.robotY
        set(value) {
            glMapView.robotY = value
            proView.syncAndRender()
        }

    /** 机器人朝向角（弧度；属性式写入，自动同步 GL 渲染） */
    override var robotAngle: Double
        get() = glMapView.robotAngle
        set(value) {
            glMapView.robotAngle = value
            proView.syncAndRender()
        }

    /**
     * 栅格纹理强制不透明（alpha=1f），让单色栅格完全盖住 OSM 底图，
     * 避免半透明混色导致条纹/脏色——实现"单色底+障碍"统一视觉。
     */
    private fun applyTextureOpaqueForTheme() {
        proView.glMapView.renderer.forceOpaqueInTransparent = true
        proView.glMapView.renderer.transparentTextureAlpha = 1f
    }

    /** 应用全局主题（从 ThemeManager 读取并同步 GL + 工具栏） */
    override fun applyAppTheme() {
        glMapView.applyAppTheme()
        val t = glMapView.theme
        _explicitTheme = t
        _internalTheme = t
        toolbar.applyTheme(t)
        toolbar.refreshToggleStates()
        // 栅格层透明度策略跟随主题（深色强制不透明防闪烁，浅色半透明叠加）
        applyTextureOpaqueForTheme()
        // OSM 底图背景色与深色遮罩跟随主题（透明背景模式下不绘制底色）
        proView.setOsmBackgroundColor(if (transparentBackground) android.graphics.Color.TRANSPARENT else t.bg)
        proView.updateDarkTint()
    }

    /** 立即居中到机器人（对齐 SbMapGlContainer.recenterOnRobot） */
    override fun recenterOnRobot() {
        proView.followRobot(animate = false)
    }

    /** 跟随模式下保持机器人居中（对齐 SbMapGlContainer.followOnRobot） */
    override fun followOnRobot() {
        if (followMode) proView.followRobot(animate = false)
    }

    // ═══════════════════════════════════════════
    // 选点 / 相机 / 视图状态（对齐 SbMapGlContainer，转发到 GL 层）
    // ═══════════════════════════════════════════

    /** 选点模式（显示十字准星，对齐 SbMapGlContainer.pickMode） */
    override var pickMode: Boolean
        get() = glMapView.pickMode
        set(value) {
            glMapView.pickMode = value
            crosshair.visibleIf(value)
        }

    private var _onMapClickedDouble: ((Double, Double) -> Unit)? = null
    override var onMapClicked: ((Double, Double) -> Unit)?
        get() = _onMapClickedDouble
        set(value) {
            _onMapClickedDouble = value
            // PRO 引擎的单击命中检测由 SbMapOsmView.onInterceptTouchEvent → performTapHit 统一派发；
            // 内层 glMapView 是透明叠加层（transparentMode=true，触摸已被递归禁用），
            // 把回调挂在它上面永远不会触发 —— 必须挂到 proView 上。
            proView.onMapClicked = value?.let { cb ->
                { fx: Float, fz: Float -> cb(fx.toDouble(), fz.toDouble()) }
            }
        }

    /** 十字准星指向的世界坐标（无地图数据时返回 null） */
    override fun calcCrosshairWorld(): Pair<Double, Double>? {
        val f = glMapView.calcCrosshairWorld() ?: return null
        return Pair(f.first.toDouble(), f.second.toDouble())
    }

    /** 重置缩放到初始级别 */
    override fun resetZoom() { glMapView.resetZoom() }

    /** 切换到 2D 视角（PRO 本身为俯视双层，转发到 GL 层） */
    override fun switchTo2D() { glMapView.switchTo2D() }

    /** 设置地图视图中心（栅格坐标）：同步 OSM 手势层与 GL 相机，避免首次拖动跳变 */
    override fun setCameraTarget(x: Float, z: Float) {
        proView.moveViewCenter(x, z)
    }

    /** 节流重绘 */
    override fun invalidateThrottled() { glMapView.invalidateThrottled() }

    /** 原始地图字节（来自 GL 层） */
    override val rawBytes: ByteArray? get() = glMapView.rawBytes

    /** 栅格地图几何（来自 GL 层的 mapW/mapH/resolution/origin，非相机视口） */
    override val mapTransform: SbViewTransform get() = glMapView.mapTransform

    /** 是否 2D 视角（来自 GL 层） */
    override val isTwoD: Boolean get() = glMapView.isTwoD

    /** 视图是否锁定（来自 GL 层） */
    override val viewLocked: Boolean get() = glMapView.viewLocked

    /** 地图加载完成回调（转发到 GL 层） */
    override var onMapLoadComplete: (() -> Unit)?
        get() = glMapView.onMapLoadComplete
        set(value) { glMapView.onMapLoadComplete = value }

    /** 是否显示机器人（转发到 GL 层） */
    override var showRobot: Boolean
        get() = glMapView.showRobot
        set(value) {
            glMapView.showRobot = value
            glMapView.syncRenderSource()
        }

    /** 区域绘制模式（转发到 GL 层与 OSM 触摸层，对齐 SbMapGlContainer.setDrawingMode） */
    override fun setDrawingMode(active: Boolean) {
        glMapView.areaDrawingMode = active
        // OSM 触摸层是实际的点击派发方，绘制模式下需跳过标记/区域命中
        proView.areaDrawingMode = active
    }

    override fun worldToScreen(worldX: Double, worldY: Double): Pair<Float, Float>? =
        glMapView.worldToScreen(worldX.toFloat(), worldY.toFloat())

    /** 区域顶点拖动：交给 OSM 触摸层接管手势（按下顶点后拖动只移动顶点、不平移地图） */
    override fun setVertexDragHandler(handler: SbVertexDragHandler?): Boolean {
        proView.vertexDragMode = handler != null
        proView.onVertexHit = handler?.let { h -> { x: Float, y: Float -> h.hitTest(x.toDouble(), y.toDouble()) } }
        proView.onVertexMove = handler?.let { h ->
            { i: Int, x: Float, y: Float -> h.onMove(i, x.toDouble(), y.toDouble()) }
        }
        proView.onVertexDrop = handler?.let { h -> { i: Int, m: Boolean -> h.onDrop(i, m) } }
        proView.onHandleHit = handler?.let { h -> { x: Float, y: Float -> h.hitTestHandle(x.toDouble(), y.toDouble()) } }
        proView.onHandleMove = handler?.let { h ->
            { k: Int, x: Float, y: Float -> h.onHandleMove(k, x.toDouble(), y.toDouble()) }
        }
        proView.onHandleDrop = handler?.let { h -> { k: Int, m: Boolean -> h.onHandleDrop(k, m) } }
        // 绘制期间仍可双指缩放：缩放结束后由编辑器重建临时标记/手柄
        proView.onDrawingZoomEnd = handler?.let { h -> { h.onViewZoomed() } }
        return true
    }

    /** 矩形框选：交给 OSM 触摸层接管拖拽手势（按下未命中顶点即进入框选） */
    override fun setRectDrawHandler(handler: SbRectDrawHandler?): Boolean {
        proView.rectDrawMode = handler != null
        proView.onRectMove = handler?.let { h ->
            { x1: Float, y1: Float, x2: Float, y2: Float ->
                h.onRectMove(x1.toDouble(), y1.toDouble(), x2.toDouble(), y2.toDouble())
            }
        }
        proView.onRectDone = handler?.let { h ->
            { x1: Float, y1: Float, x2: Float, y2: Float, m: Boolean ->
                h.onRectDone(x1.toDouble(), y1.toDouble(), x2.toDouble(), y2.toDouble(), m)
            }
        }
        return true
    }

    /** 重绘请求：内部 GLSurfaceView 不响应 invalidate，转发到 GL 渲染 */
    override fun invalidate() {
        super.invalidate()
        proView.requestRender()
    }

    // ═══════════════════════════════════════════
    // 人性化方法
    // ═══════════════════════════════════════════

    /** 居中到机器人位置 */
    fun followRobot() {
        proView.followRobot(animate = false)
    }

    /** 缩放到包含所有标注 */
    override fun zoomToFit() {
        proView.zoomToFit()
    }

    // ═══════════════════════════════════════════
    // 视图状态（懒加载销毁/重建后恢复相机与缩放）
    // ═══════════════════════════════════════════

    /** 抓取当前视图状态（中心/缩放/旋转/锁定）供销毁后恢复 */
    override fun captureViewState(): SbMapViewState? {
        // 地图尚未完成可行走区自动适应时（无数据 / 适应中 / 新地图刚加载），
        // 不保存视角，返回 null。否则切 Tab 返回时会恢复"默认视角"
        // 覆盖 setMapData 的 fitToWalkableArea 自动适应（"地图加载后没适应"）。
        if (!proView.hasFitZoom) return null
        return proView.captureViewState()
    }

    /**
     * 恢复视图状态：数据重放完成后暂存到 proView，由下一次 setMapData 的
     * 异步适应视图时应用（替换自动适应）。跟随模式下应用后重新居中到机器人。
     */
    override fun restoreViewState(s: SbMapViewState?) {
        if (s == null) return
        proView.restoreViewState(s, followAfterRestore = followActive)
    }

    // ═══════════════════════════════════════════
    // 生命周期
    // ═══════════════════════════════════════════

    override fun onResume() { proView.onResume() }
    override fun onPause() { proView.onPause() }
    override fun onDestroy() {
        proView.onDestroy()
        ioScope.cancel()
        viewScope.cancel()
    }

}
