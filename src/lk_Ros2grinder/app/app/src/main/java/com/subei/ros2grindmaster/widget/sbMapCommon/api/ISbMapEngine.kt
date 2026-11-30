package com.subei.ros2grindmaster.widget.sbMapCommon.api

import android.view.View
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbGridMapData
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapViewState
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbNavExecRange
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbOsmTileSource
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbSegmentLabel
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbThemeColors
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbViewTransform

/**
 * 引擎能力描述（用于 Host 按能力判断而非类型检查）。
 *
 * 各引擎根据自身特性返回对应值，新增能力不破坏旧引擎实现。
 */
data class SbMapEngineCaps(
    /** 是否支持 GPS/OSM 真实底图（PRO=true，GL/Canvas=false） */
    val supportsGPS: Boolean = false,
    /** 是否支持 3D 视角预设切换（GL/Canvas=true，PRO=false） */
    val supports3DPresets: Boolean = false,
    /** 是否支持视角锁定（LEGACY_3D=true，其他=false） */
    val supportsViewLock: Boolean = false,
    /** 是否需要宿主代理 onResume/onPause/onDestroy 生命周期（PRO=true） */
    val needsLifecycle: Boolean = false,
)

/**
 * 引擎统一契约接口（当前唯一实现为 SbMapOsmContainer）。
 *
 * SbMapHostContainer 仅依赖此接口，不再对具体引擎做 `is` 类型检查或
 * `applyToEngine(gl={}, pro={}, d3={})` 三重 lambda 分发。
 *
 * 继承关系：`ISbMapEngine` ⊇ `SbMapOverlayHost` ⊇ `SbMapMarkerHost`。
 */
interface ISbMapEngine : SbMapOverlayHost {

    // ──────────────────────────────────────────
    // 能力描述
    // ──────────────────────────────────────────

    /** 引擎能力集合，Host 据此判断特性支持情况 */
    val caps: SbMapEngineCaps get() = SbMapEngineCaps()

    // ──────────────────────────────────────────
    // 渲染视图（供宿主做 addView / removeView）
    // ──────────────────────────────────────────

    /** 引擎的根 View（实现类 this 本身就是 View） */
    val view: View get() = this as View

    // ──────────────────────────────────────────
    // 地图数据
    // ──────────────────────────────────────────

    /** 全量栅格地图数据（含 Base64 纹理 + 可选 GPS 锚点） */
    fun setMapData(data: SbGridMapData)

    /**
     * 全量差分更新（6 参标准签名）。
     *
     * - GL/Canvas：全部 6 参均使用
     * - OSM/PRO：内部不使用 ox/oy/res 时直接忽略即可，保持 API 对称
     */
    fun applyFullDiff(data: ByteArray, w: Int, h: Int, ox: Double, oy: Double, res: Double)

    /**
     * 增量差分更新。
     *
     * - 建图专用高性能路径：ox/oy 为本次 diff 的栅格原点（单位：格）。
     *   与 [applySeedDiff] 一样可直接写入 rawBytes，无需经过 Base64 纹理，
     *   同时会同步更新 knownBox 包围盒（仅当建图区域以原点外扩时）。
     * - 非建图引擎（GL/OSM/Canvas2d）可忽略 ox/oy，按原有行为处理。
     */
    fun applyMapDiff(changed: List<List<Int>>, ox: Double? = null, oy: Double? = null)

    /**
     * 批量增量更新（[indices]/[values] 等长）。
     *
     * 供隐藏页补放使用：累积的增量可能达数万格，逐格 `List<Int>` 会一次性产生
     * 大量临时对象，故直接传数组。默认实现转成列表走 [applyMapDiff]，
     * 高性能引擎可覆写以避免装箱。
     */
    fun applyMapDiff(indices: IntArray, values: IntArray, ox: Double? = null, oy: Double? = null) {
        val n = minOf(indices.size, values.size)
        val changed = ArrayList<List<Int>>(n)
        for (i in 0 until n) changed.add(listOf(indices[i], values[i]))
        applyMapDiff(changed, ox, oy)
    }

    /**
     * 消费「已知区域包围盒扩展」标志：自上次调用后包围盒是否扩展过。
     * 只有扩展过才返回 true 并清零，外部据此决定是否重新适应相机；
     * 区域内格子值更新（未扩展包围盒）返回 false。默认 false（非建图引擎不需要）。
     */
    fun consumeKnownBoxExpanded(): Boolean = false

    /**
     * 取消进行中的平滑适应（resetZoom 分帧逼近）。
     * 手动驾驶开始时由外部调用，避免驾驶中相机仍被自动逼近。默认空实现。
     */
    fun cancelSmoothFit() {}

    /**
     * 判断传入的地图布局（尺寸/原点/分辨率）与当前底图是否一致。
     * 一致时全量替换只更新数据、不重置相机。默认 false（强制 resetZoom）。
     */
    fun isSameLayout(w: Int, h: Int, ox: Double, oy: Double, res: Double): Boolean = false

    /**
     * 建图首增量种子差分更新（建图专用高性能路径）。
     *
     * 语义等价于"创建 w×h 全 unknown 空白底图 → 写入 changed → 统计包围盒"，
     * 但内部直接对 changed 列表一次 O(|changed|) 遍历完成底图创建 + knownBox 统计，
     * 避免 [applyFullDiff] 扫几十万 unknown cell，也不会造成包围盒圆点化偏差。
     *
     * 默认实现：回退到"创建空白 bytes → 调 applyFullDiff"，保证所有引擎功能可用；
     * Canvas3d 等高性能引擎走专用实现。
     */
    fun applySeedDiff(changed: List<List<Int>>, w: Int, h: Int, ox: Double, oy: Double, res: Double) {
        val size = w * h
        if (size <= 0) return
        val bytes = ByteArray(size) { -1 }
        for ((idx, value) in changed) {
            if (idx in bytes.indices) bytes[idx] = value.toByte()
        }
        applyFullDiff(bytes, w, h, ox, oy, res)
    }

    /**
     * 作废当前底图（全量替换窗口期调用：清空 rawBytes/坐标系，
     * 防止新布局的增量索引写入旧布局底图造成错位）。不需要的引擎可保持默认空实现。
     */
    fun invalidateMapBase() {}

    /** 清除地图纹理 */
    fun clearMap()

    /** 原始栅格字节（灰度图） */
    val rawBytes: ByteArray?

    /** 视图变换：mapW/mapH + resolution + originXY */
    val mapTransform: SbViewTransform

    // ──────────────────────────────────────────
    // 机器人
    // ──────────────────────────────────────────

    /** 机器人位置 X（栅格坐标） */
    var robotX: Double
    /** 机器人位置 Y（栅格坐标） */
    var robotY: Double
    /** 机器人朝向（弧度） */
    var robotAngle: Double

    /** 是否渲染机器人图标 */
    var showRobot: Boolean

    /** 机器人是否已收到真实定位（非默认 0 初始值），渲染/适应判空用 */
    var hasRealRobotPos: Boolean

    /** 添加轨迹点 */
    fun addTrailPoint(x: Double, y: Double)

    /** 清除全部轨迹 */
    fun clearTrail()

    /** 当前轨迹点数（debug 用） */
    val trailSize: Int get() = 0

    /** 跟随机器人模式开关 */
    var followMode: Boolean

    /** 立即居中到机器人（无动画） */
    fun recenterOnRobot()

    /** 跟随模式下保持居中（由外部定时器调用） */
    fun followOnRobot()

    // ──────────────────────────────────────────
    // 导航
    // ──────────────────────────────────────────

    var navGoalX: Double?
    var navGoalY: Double?
    var navOriginX: Double?
    var navOriginY: Double?
    var showNavOrigin: Boolean

    /** 设置导航/作业路径（连续折线，已过滤后端 null 分段） */
    fun setNavPath(path: List<Pair<Double, Double>>)

    /**
     * 设置本次作业的路径着色区间（点索引，含端点，0-based）：
     * `[from, to]` 为本次要执行的点区间（[SbNavExecRange.doneTo] 之前画完成色、之后画强调色），
     * 区间外画灰；null = 不做区分，整条都用强调色（默认）。
     *
     * 只影响"按段范围作业"的显示：整条路径作业 / 续打不下发范围时传 null。
     * 非 GL 引擎（Canvas 建图）无需实现，保持默认空实现即可。
     */
    fun setNavSegExec(range: SbNavExecRange?) {}

    /**
     * 设置段号标签（世界坐标中点 + 0-based 段号），在每段中点绘制段号。
     * 空列表 = 清除标签；null 语义由调用方决定（通常表示"无新数据、保持现状"）。
     * 仅 PRO(OSM) 引擎实现，其余引擎保持默认空实现。
     */
    fun setSegmentLabels(labels: List<SbSegmentLabel>) {}

    /** 清除目标/原点/路径 */
    fun clearNav()

    // ──────────────────────────────────────────
    // 交互模式 / HUD
    // ──────────────────────────────────────────

    /** 交互模式（自由/绘制/选点等） */
    var mode: com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapMode

    /** 底部工具栏可见性 */
    var showZoomToolbar: Boolean

    /** 是否处于建图中（影响尺寸显示逻辑） */
    var isMapping: Boolean

    /** 摇杆手动驾驶中：渲染器用更大的 camera target 阈值，避免每帧重建 ground cache 导致闪屏 */
    var isDriving: Boolean

    /** 简化渲染模式（建图测试用）：跳过 ground cache / 增量烘焙 / 节流，每帧全量直接画到 canvas */
    var simpleRenderMode: Boolean

    /** 卡片圆角 */
    var cornerRadius: Float

    /** 选点模式（十字准星显示） */
    var pickMode: Boolean

    /** 应用全局主题（从 ThemeManager 读取） */
    fun applyAppTheme()

    /** 显式指定主题色（可选，用于覆盖默认） */
    var themeColors: SbThemeColors?

    /** 外部直接传入地图尺寸/面积（避免按栅格计算） */
    fun setMapDimensions(widthM: Double, heightM: Double, areaM2: Double)

    // ──────────────────────────────────────────
    // 相机 / 视图
    // ──────────────────────────────────────────

    /** 缩放到初始级别 */
    fun resetZoom()

    /** 切换到 2D 俯视视角 */
    fun switchTo2D()

    /** 设置 GL 相机目标点（栅格坐标） */
    fun setCameraTarget(x: Float, z: Float)

    /** 十字准星指向的栅格世界坐标 */
    fun calcCrosshairWorld(): Pair<Double, Double>?

    /** 节流式重绘请求 */
    fun invalidateThrottled()

    /** 是否 2D 视角 */
    val isTwoD: Boolean

    /** 视图是否锁定（LEGACY_3D 特有） */
    val viewLocked: Boolean

    // ──────────────────────────────────────────
    // 回调（统一类型，避免 Host 二次包装）
    // ──────────────────────────────────────────

    /** 地图点击（栅格 XY，统一为 Double/Double） */
    var onMapClicked: ((Double, Double) -> Unit)?

    /** 地图异步解析完成 */
    var onMapLoadComplete: (() -> Unit)?

    /** 用户点击工具条按钮（可为 null，此时走引擎默认行为） */
    var onZoomInClick: (() -> Unit)?
    var onZoomOutClick: (() -> Unit)?
    var onRecenterClick: (() -> Unit)?
    var onResetViewClick: (() -> Unit)?
    var onFollowClick: (() -> Unit)?
    var on3DModeClick: (() -> Unit)?
    var onPresetClick: (() -> Unit)?

    // ──────────────────────────────────────────
    // PRO / OSM 特有（默认空实现，非 PRO 引擎忽略即可）
    // ──────────────────────────────────────────

    /** OSM 瓦片图源（MAPNIK / USGS_SAT / OPEN_TOPO_MAP） */
    var tileSource: SbOsmTileSource?
        get() = null
        set(_) {}

    /** 是否显示半透明栅格纹理叠加在 OSM 底图上 */
    var showGridTexture: Boolean
        get() = true
        set(_) {}

    /** 地图区域背景透明：去掉引擎底色（清屏/瓦片加载前背景），露出宿主卡片背景 */
    var transparentBackground: Boolean
        get() = false
        set(_) {}

    /** 设置栅格地图原点 GPS 经纬度 */
    fun setMapGpsOrigin(lat: Double, lng: Double) {}

    /** 自适应缩放（OSM 含所有标注） */
    fun zoomToFit() {}

    /**
     * 抓取当前视图状态（中心/缩放/旋转/锁定）。
     * 懒加载销毁引擎前调用，供 [SbMapState.savedView] 持有并在重建后恢复；
     * 非 PRO 引擎（相机由数据驱动）返回 null 表示无需恢复。
     */
    fun captureViewState(): SbMapViewState? = null

    /**
     * 恢复视图状态。在状态重放（[SbMapState.replayTo]）末尾调用，
     * PRO 引擎在数据重放的异步适应视图时应用，其余引擎忽略。
     */
    fun restoreViewState(s: SbMapViewState?) {}

    // ──────────────────────────────────────────
    // 生命周期（默认空实现，只有 PRO 需要）
    // ──────────────────────────────────────────

    fun onResume() {}
    fun onPause() {}
    fun onDestroy() {}

    // ──────────────────────────────────────────
    // 杂项（Host 统一调用，各引擎按需实现）
    // ──────────────────────────────────────────

    /** 删除指定 ID 的标注点（默认：清空重加；引擎可优化） */
    override fun removeMarker(id: String) {
        val snapshot = markers.toList()
        clearMarkers()
        snapshot.filterNot { it.id == id }.forEach { addMarker(it) }
    }
}
