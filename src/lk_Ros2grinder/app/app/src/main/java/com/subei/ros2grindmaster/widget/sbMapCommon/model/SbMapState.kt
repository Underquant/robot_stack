package com.subei.ros2grindmaster.widget.sbMapCommon.model

import android.util.SparseIntArray
import com.subei.ros2grindmaster.widget.sbMapCommon.api.ISbMapEngine

/**
 * 地图视图状态快照（懒加载销毁/重建后恢复相机、缩放、旋转与锁定）。
 *
 * 仅 PRO 引擎（OSM 双层）需要：GL/Canvas 引擎的相机由数据驱动，
 * 不保存也不恢复。由 [SbMapState.savedView] 持有，切换 Tab 时在
 * [SbMapHostContainer.setMapVisible] 销毁引擎前抓取。
 */
data class SbMapViewState(
    val centerLat: Double,
    val centerLng: Double,
    val zoom: Double,
    val minZoom: Double,
    val maxZoom: Double,
    val orientation: Float,
    val viewLocked: Boolean,
)

/**
 * 地图引擎的全部可重放状态。
 *
 * SbMapHostContainer 在切换引擎时，不再手动逐个字段赋值 3 份，
 * 而是调用 `state.replayTo(newEngine)` 一次性完成全部状态迁移。
 *
 * Host 所有公开 setter 也改为「先写 state 再转发」：
 * ```kotlin
 * var followMode: Boolean
 *     get() = state.followMode
 *     set(v) { state.followMode = v; currentEngine?.followMode = v }
 * ```
 */
data class SbMapState(
    // ── 地图数据 ──────────────────────────────
    var mapData: SbGridMapData? = null,
    var fullDiff: FullDiffParams? = null,
    val markers: MutableList<SbMapMarker> = mutableListOf(),
    val areas: MutableList<SbMapArea> = mutableListOf(),
    val trail: MutableList<Pair<Double, Double>> = mutableListOf(),
    var navPath: List<Pair<Double, Double>>? = null,
    /** 本次作业的路径着色区间（含端点）；null = 整条路径都执行 */
    var navSegExec: SbNavExecRange? = null,
    /** 段号标签（世界坐标中点 + 0-based 段号）；null/空表示不显示 */
    var segmentLabels: List<SbSegmentLabel>? = null,

    // ── GPS / OSM 特有 ──────────────────────
    var gpsOrigin: Pair<Double, Double>? = null,
    var gpsOriginSet: Boolean = false,
    var tileSource: SbOsmTileSource? = null,
    var showGridTexture: Boolean = true,

    // ── 模式开关 ──────────────────────────────
    var mode: SbMapMode = SbMapMode.FREE,
    var showToolbar: Boolean = false,
    var isMapping: Boolean = false,
    var cornerRadius: Float = 0f,
    var showRobot: Boolean = true,
    var hasRealRobotPos: Boolean = false,
    var pickMode: Boolean = false,
    var followMode: Boolean = false,
    /** 地图区域背景透明（去掉引擎底色，露出宿主卡片背景） */
    var transparentBackground: Boolean = false,

    // ── 机器人 ────────────────────────────────
    var robotX: Double = 0.0,
    var robotY: Double = 0.0,
    var robotAngle: Double = 0.0,

    // ── 导航 ──────────────────────────────────
    var navGoalX: Double? = null,
    var navGoalY: Double? = null,
    var navOriginX: Double? = null,
    var navOriginY: Double? = null,
    var showNavOrigin: Boolean = false,

    // ── 尺寸（来自 RobotManager）───────────────
    var dims: Triple<Double, Double, Double>? = null,

    // ── 主题 ──────────────────────────────────
    var themeApplied: Boolean = false,
    var explicitTheme: SbThemeColors? = null,

    // ── 视图状态（懒加载销毁重建后恢复；PRO 引擎专用）────────
    var savedView: SbMapViewState? = null,
) {
    /**
     * 隐藏/引擎销毁期间累积的增量 diff（idx -> value）。
     *
     * 后端 `map_diff` 是相对上一帧的真增量，不能丢：本页隐藏时引擎已被
     * `setMapVisible(false)` 销毁，若直接丢弃，切回后中间那批格子会永久缺失。
     * 这里按 idx 覆盖合并（同一格多次变化只保留最后值），引擎重建时由
     * [replayTo] 在底图之后一次性应用。
     */
    val pendingMapDiff = SparseIntArray()

    /**
     * 累积量超过 [MAX_PENDING_DIFF_CELLS] 后置 true 并丢弃累积：
     * 此时无法用增量还原，调用方应改为重新拉取整幅地图（见 Host 的
     * `consumePendingDiffOverflow`）。正常建图会话远达不到该上限。
     */
    var pendingMapDiffOverflow: Boolean = false
        private set

    /** 累积增量（主线程调用）。cell 约定为 [idx, value]。 */
    fun accumulateMapDiff(changed: List<List<Int>>) {
        if (pendingMapDiffOverflow) return
        for (cell in changed) {
            if (cell.size < 2) continue
            if (pendingMapDiff.size() >= MAX_PENDING_DIFF_CELLS &&
                pendingMapDiff.indexOfKey(cell[0]) < 0
            ) {
                pendingMapDiff.clear()
                pendingMapDiffOverflow = true
                return
            }
            pendingMapDiff.put(cell[0], cell[1])
        }
    }

    /** 底图被整幅替换（setMapData / applyFullDiff / clearMap）时作废旧增量 */
    fun clearPendingMapDiff() {
        pendingMapDiff.clear()
        pendingMapDiffOverflow = false
    }

    /** 消费溢出标记：true 表示隐藏期间增量过多，需要重新拉整图 */
    fun consumePendingDiffOverflow(): Boolean {
        val overflow = pendingMapDiffOverflow
        pendingMapDiffOverflow = false
        return overflow
    }

    private companion object {
        /** 累积增量的格子上限（约 4MB 原语存储）；超过则改走整图刷新 */
        const val MAX_PENDING_DIFF_CELLS = 500_000
    }

    /** applyFullDiff 的 6 参数完整打包 */
    data class FullDiffParams(
        val data: ByteArray,
        val w: Int, val h: Int,
        val ox: Double, val oy: Double, val res: Double
    ) {
        // ByteArray 不参与 data class 默认 equals/hash，避免 MapState diff 出错（忽略实际内容）
        override fun equals(other: Any?): Boolean {
            if (this === other) return true
            if (other !is FullDiffParams) return false
            return w == other.w && h == other.h &&
                    ox == other.ox && oy == other.oy && res == other.res &&
                    data.size == other.data.size
        }
        override fun hashCode(): Int {
            var result = w
            result = 31 * result + h
            result = 31 * result + ox.hashCode()
            result = 31 * result + oy.hashCode()
            result = 31 * result + res.hashCode()
            result = 31 * result + data.size
            return result
        }
    }

    /**
     * 把当前缓存的全部状态一次性重放到目标引擎。
     *
     * 顺序很重要：主题 → 模式 → 数据 → 叠加层 → 机器人/导航 → PRO 特有。
     * 切换引擎后调用一次即可。
     */
    fun replayTo(engine: ISbMapEngine) {
        // 1) 主题
        explicitTheme.let { engine.themeColors = it }
        if (themeApplied && explicitTheme == null) engine.applyAppTheme()

        // 2) 模式/UI 开关
        engine.mode = mode
        engine.showZoomToolbar = showToolbar
        engine.isMapping = isMapping
        engine.cornerRadius = cornerRadius
        engine.showRobot = showRobot
        engine.pickMode = pickMode
        engine.followMode = followMode
        engine.transparentBackground = transparentBackground

        // 3) 尺寸
        dims?.let { engine.setMapDimensions(it.first, it.second, it.third) }

        // 4) 地图数据
        // mapData 与 fullDiff 都表示整幅底图，引擎侧后调用的覆盖先调用的
        // （此处 setMapData 在前、applyFullDiff 在后）。
        // 两者都在时按原顺序全跑 = 每轮重建把整图加载两遍：Base64 解码 + 逐格烘焙 +
        // 整幅纹理上传（整图 4M 格时约数十毫秒 GL 线程），后一次完全覆盖前一次。
        // 仅在 savedView 非空时跳过 mapData —— 那时相机会由第 10 步 restoreViewState 恢复，
        // mapData 的异步 autoFit 结果本来就会被覆盖；savedView 为空（尚未适应过视图）时
        // 保留它作兜底取景，此时行为与修改前完全一致。
        if (fullDiff == null || savedView == null) {
            mapData?.let { engine.setMapData(it) }
        }
        fullDiff?.let { engine.applyFullDiff(it.data, it.w, it.h, it.ox, it.oy, it.res) }

        // 4.1) 隐藏期间累积的增量：必须晚于底图重放（增量相对底图）。
        // 引擎若仍在异步加载底图，会由引擎侧排队，加载完成后再补放。
        if (!pendingMapDiffOverflow && pendingMapDiff.size() > 0) {
            // 批量数组下发：避免逐格 listOf(idx, value) 的一次性装箱分配
            val n = pendingMapDiff.size()
            val indices = IntArray(n)
            val values = IntArray(n)
            for (i in 0 until n) {
                indices[i] = pendingMapDiff.keyAt(i)
                values[i] = pendingMapDiff.valueAt(i)
            }
            engine.applyMapDiff(indices, values)
        }
        // 已交给引擎（或引擎队列）后清空；溢出标记保留给调用方决定是否整图重拉
        pendingMapDiff.clear()

        // 5) 叠加层（标记/区域）
        engine.clearMarkers(); markers.forEach { engine.addMarker(it) }
        engine.clearAreas(); areas.forEach { engine.addArea(it) }

        // 6) 轨迹
        trail.forEach { engine.addTrailPoint(it.first, it.second) }

        // 7) 机器人位置
        engine.robotX = robotX
        engine.robotY = robotY
        engine.robotAngle = robotAngle

        // 8) 导航
        engine.navGoalX = navGoalX
        engine.navGoalY = navGoalY
        engine.navOriginX = navOriginX
        engine.navOriginY = navOriginY
        engine.showNavOrigin = showNavOrigin
        navPath?.let { engine.setNavPath(it) }
        engine.setNavSegExec(navSegExec)
        segmentLabels?.let { engine.setSegmentLabels(it) }

        // 9) OSM/PRO 特有
        engine.showGridTexture = showGridTexture
        tileSource?.let { engine.tileSource = it }
        if (gpsOriginSet) gpsOrigin?.let { engine.setMapGpsOrigin(it.first, it.second) }

        // 10) 视图状态（在数据/机器人/原点重放完成后恢复相机与缩放；
        //      PRO 引擎在数据重放的异步适应视图时应用，其余引擎忽略）
        engine.restoreViewState(savedView)
    }
}
