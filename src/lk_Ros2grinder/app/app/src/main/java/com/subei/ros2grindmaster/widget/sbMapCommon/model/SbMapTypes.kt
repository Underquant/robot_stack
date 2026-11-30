package com.subei.ros2grindmaster.widget.sbMapCommon.model

import android.graphics.Color

/**
 * 栅格地图数据（映射后端 GridMapData/MapStatusResponse）
 */
data class SbGridMapData(
    val available: Boolean = false,
    val width: Int = 0,
    val height: Int = 0,
    val resolution: Double = 0.05,
    val originX: Double = 0.0,
    val originY: Double = 0.0,
    val data: String = "", // base64 编码的占据栅格字节
    /** 栅格地图原点对应的 GPS 纬度（可选，供 sbMapOsm 对齐 OSM 底图） */
    val originLat: Double? = null,
    /** 栅格地图原点对应的 GPS 经度（可选，供 sbMapOsm 对齐 OSM 底图） */
    val originLng: Double? = null
)

/**
 * 地图增量更新（映射后端 MapDiffData）
 *
 * [changed] 与 [indices]/[values] 二选一：前者是 WS 解析后的常规表示，
 * 后者供隐藏页补放等大批量场景使用 —— 等长 IntArray 可避免逐格 `List<Int>` 装箱。
 */
data class SbMapDiff(
    val w: Int = 0,
    val h: Int = 0,
    val res: Double = 0.05,
    val ox: Double = 0.0,
    val oy: Double = 0.0,
    val full: Boolean = false,
    val changed: List<List<Int>> = emptyList(),
    val indices: IntArray? = null,
    val values: IntArray? = null
) {
    /** 本次增量的格子数（两种表示取其一） */
    val cellCount: Int get() = indices?.size ?: changed.size
}

/** 遍历增量格子，屏蔽 [SbMapDiff.changed] 与批量数组两种表示的差异。 */
inline fun SbMapDiff.forEachCell(action: (idx: Int, value: Int) -> Unit) {
    val idxArr = indices
    val valArr = values
    if (idxArr != null && valArr != null) {
        val n = minOf(idxArr.size, valArr.size)
        for (i in 0 until n) action(idxArr[i], valArr[i])
    } else {
        for (cell in changed) {
            if (cell.size >= 2) action(cell[0], cell[1])
        }
    }
}

/**
 * 视图变换状态
 */
data class SbViewTransform(
    var offX: Float = 0f,
    var offY: Float = 0f,
    var scale: Float = 1f,
    var originX: Double = 0.0,
    var originY: Double = 0.0,
    var resolution: Double = 0.05,
    var mapW: Int = 0,
    var mapH: Int = 0,
    var valid: Boolean = false
)

/**
 * 段号标签 —— 由车机 `/segment_labels`、后端 `grinder.segment_labels` 解析而来。
 *
 * [index] 是要在地图上显示的**0-based 段号**（展示层一律显示 `index + 1`）；[x]/[y] 是该段
 * 中点（首尾平均）的世界坐标（米），与 `full_path_pts` 同一坐标系。
 *
 * 该值不一定等于车机的绝对段号：作业页下发前会按本次作业的出发点重新编号（出发点那一段 → 0，
 * 出发点之前的段不发），见 AutoFragment.pushSegmentLabels；未选段范围（整条路径）时才是车机
 * 原样的绝对段号（与 `/segment_progress` 分子、段范围选择器同口径）。
 */
data class SbSegmentLabel(
    val index: Int,
    val x: Double,
    val y: Double,
) {
    companion object {
        /**
         * 解析后端 `grinder.segment_labels`（`[[段号, x, y], ...]`）。
         * 行数不足 3 或非数字的行会被跳过；每条记录保留原样的 0-based 段号。
         */
        fun fromRaw(raw: List<List<Double>>?): List<SbSegmentLabel> =
            raw?.mapNotNull { row ->
                if (row.size < 3) null
                else SbSegmentLabel(row[0].toInt(), row[1], row[2])
            } ?: emptyList()
    }
}

/**
 * 导航路径的着色区间（折线点索引，含端点，0-based），由作业页按段范围 + 段进度换算后下发。
 *
 * 一条路径按这三个边界分成最多四段：
 * `[0, from)` 灰（本次不执行）→ `[from, doneTo]` 完成色（已走完）→ `(doneTo, to]` 强调色
 * （本次待执行）→ `(to, 末尾]` 灰（本次不执行）。
 *
 * @param from   本次作业要执行的点区间起点（含）
 * @param to     本次作业要执行的点区间终点（含）
 * @param doneTo 已走完的最后一个点索引（含）；<= [from]-1（默认 -1）表示还没有走完的段
 */
data class SbNavExecRange(
    val from: Int,
    val to: Int,
    val doneTo: Int = -1,
)

/**
 * 覆盖路径起点/终点标记的比例（均以屏幕像素恒定的 `rCore` 为单位）。
 *
 * GL 与 Canvas 两套渲染器的 `rCore` 换算口径不同（GL 用 `0.03·cameraDistance`，
 * Canvas 用 `(7f·scale).coerceIn(4f, 22f)`），但两端的相对比例必须一致，
 * 否则切换引擎时标记的大小/粗细会跳变。
 */
object NavEndpointSpec {
    /** 起点/终点：实心点半径（绿/红各一点，不带环、不带箭头、不留白芯） */
    const val START_DOT = 1f
    const val END_DOT = 0.9f

    /** 中间拐点：实心点半径（端点更小，避免和端点抢视觉） */
    const val CORNER_DOT = 0.42f
}

/**
 * 地图主题色 — 桥接全局 ThemeManager 与地图渲染器。
 *
 * 通过 [fromThemeColors] 从 [com.subei.ros2grindmaster.widget.manager.ThemeColors] 构建，
 * 确保地图地面、强调色、面板覆盖层与 App 主题一致。
 */
data class SbThemeColors(
    // ── 地图地面（从 ThemeColors.map*）──
    val bg: Int = Color.rgb(10, 12, 18),
    val free: Int = Color.rgb(238, 240, 245),
    val occupied: Int = Color.WHITE,
    val unknown: Int = Color.rgb(65, 70, 80),
    // ── 强调色 ──
    val accent: Int = Color.rgb(0, 212, 255),
    val accentDim: Int = Color.rgb(0, 155, 200),
    val accentGreen: Int = Color.rgb(0, 212, 106),
    val accentRed: Int = Color.rgb(240, 74, 90),
    val accentOrange: Int = Color.rgb(200, 128, 64),
    // ── 网格 ──
    val grid: Int = Color.argb(18, 100, 180, 255),
    val gridMinor: Int = Color.argb(35, 100, 180, 255),
    // ── 机器人（统一橙色，独立于 App 主题强调色）──
    val robotGlow: Int = Color.argb(70, 255, 140, 0),
    val robotBody: Int = Color.rgb(255, 140, 0),
    val robotDirArrow: Int = Color.rgb(255, 205, 120),
    val trailFade: Int = Color.argb(24, 255, 140, 0),
    val robotShadow: Int = Color.argb(60, 0, 0, 0),
    val trail: Int = Color.argb(220, 255, 140, 0),
    val occupiedHot: Int = Color.WHITE,
    val occupiedCool: Int = Color.rgb(208, 208, 214),
    // ── 覆盖层（陀螺仪/比例尺/标签/选点面板 — 始终为半透明深色面板）──
    val overlayBg: Int = Color.argb(190, 12, 16, 22),
    val overlayBgLight: Int = Color.argb(200, 250, 250, 255),
    val overlayBorder: Int = Color.rgb(71, 85, 105),
    val overlayText: Int = Color.rgb(226, 232, 240),
    val overlayTextDim: Int = Color.argb(140, 148, 163, 184),
    // ── 导航 ──
    val navGoal: Int = Color.rgb(255, 60, 60),
    val navOrigin: Int = Color.rgb(255, 200, 50),
    // ── 十字准星 ──
    val pickCrosshairOuter: Int = Color.argb(40, 255, 200, 50),
    val pickCrosshairLine: Int = Color.argb(200, 56, 189, 248),
    val pickCrosshairInner: Int = Color.argb(160, 56, 189, 248),
    val pickCrosshairDot: Int = Color.rgb(255, 80, 80),
    // ── 面积/坐标标签 ──
    val labelText: Int = Color.WHITE,
    val labelStroke: Int = Color.rgb(25, 32, 42),
    // ── 文字低对比度 ──
    val textDim: Int = Color.rgb(120, 135, 160),
) {
    companion object {
        /**
         * 从 App 全局主题色 [com.subei.ros2grindmaster.widget.manager.ThemeColors]
         * 构建地图渲染所需的 [SbThemeColors]。
         */
        fun fromThemeColors(tc: com.subei.ros2grindmaster.widget.manager.ThemeColors): SbThemeColors {
            // 障碍物栅格统一使用白色系：低占据(80%)端为浅灰、满占据(100%)端为白色
            val cool = Color.rgb(208, 208, 214)
            // 覆盖层面板（罗盘/尺寸卡/工具条/加载层）直接取皮肤 surface 底色，
            // 半透明叠加在地图上；文字/描边取皮肤 textPrimary/outlineVariant，
            // 保证暖灰/深蓝、深/浅 4 套皮肤的配色全部跟皮肤走。
            val surface = tc.surface
            val overlayBg = Color.argb(
                230,
                Color.red(surface), Color.green(surface), Color.blue(surface)
            )
            return SbThemeColors(
                bg = tc.mapBg,
                free = tc.mapFree,
                occupied = tc.mapOccupied,
                unknown = tc.mapUnknown,
                accent = tc.accentColor,
                accentDim = tc.accentCyanDim,
                accentGreen = tc.accentGreen,
                accentRed = tc.accentRed,
                accentOrange = tc.accentOrange,
                grid = Color.argb(18, Color.red(tc.accentColor), Color.green(tc.accentColor), Color.blue(tc.accentColor)),
                gridMinor = Color.argb(35, Color.red(tc.accentColor), Color.green(tc.accentColor), Color.blue(tc.accentColor)),
                occupiedHot = tc.mapOccupied,
                occupiedCool = cool,
                overlayBg = overlayBg,
                overlayBgLight = overlayBg,
                overlayBorder = tc.outlineVariant,
                overlayText = tc.textPrimary,
                overlayTextDim = tc.textDim,
                navGoal = tc.accentRed,
                navOrigin = tc.accentOrange,
                pickCrosshairLine = Color.argb(200, Color.red(tc.accentColor), Color.green(tc.accentColor), Color.blue(tc.accentColor)),
                pickCrosshairInner = Color.argb(160, Color.red(tc.accentColor), Color.green(tc.accentColor), Color.blue(tc.accentColor)),
                pickCrosshairDot = tc.accentRed,
                labelText = tc.textPrimary,
                labelStroke = tc.bgSecondary,
                textDim = tc.textDim,
            )
        }
    }
}

/**
 * 地图交互模式
 */
enum class SbMapMode {
    /** 自由平移/缩放，无额外交互 */
    FREE,
    /** 导航模式 — 单机设置目标点 */
    NAVIGATION,
    /** SLAM 模式 */
    SLAM,
    /** 航点选取模式 */
    WAYPOINT_SELECT,
    /** 地图管理模式 */
    MAP_MANAGEMENT
}

/**
 * 地图标注点类型
 */
enum class SbMarkerType(val label: String) {
    WAYPOINT("路点"),
    CHARGING("充电桩"),
    START("起点"),
    END("终点"),
    ROBOT("机器人"),
    PICKUP("取货点"),
    DROPOFF("卸货点"),
    CUSTOM("自定义")
}

/**
 * 区域绘制中的临时顶点标记 id 前缀（见 MapAreaEditor）。
 * 渲染器据此过滤出绘制中的顶点并连成预览折线。
 */
const val TEMP_AREA_MARKER_ID_PREFIX = "area_temp_"

/**
 * 区域绘制/调整中「边中点」标记的 id 前缀（见 MapAreaEditor）。
 * 每条边的中点都放一个标记，按住它即可在该边插入一个新顶点并直接拖动。
 * 该前缀不属于 [TEMP_AREA_MARKER_ID_PREFIX]，因此不会被连进预览多边形。
 */
const val TEMP_AREA_EDGE_MARKER_ID_PREFIX = "area_mid_"

/**
 * 区域调整模式下的「整体移动」手柄标记 id（见 MapAreaEditor）。
 * 位于区域包围盒下方，按住拖动即整体平移整个区域。
 */
const val TEMP_AREA_MOVE_HANDLE_ID = "area_handle_move"

/**
 * 区域调整模式下的「整体旋转」手柄标记 id（见 MapAreaEditor）。
 * 位于区域包围盒上方，按住绕区域中心拖动即整体旋转。
 */
const val TEMP_AREA_ROTATE_HANDLE_ID = "area_handle_rotate"

/**
 * 区域调整模式下的「横向尺寸」手柄标记 id（见 MapAreaEditor）。
 * 位于区域包围盒右侧，左右拖动只改沿 x 的尺寸（左边界固定），纵向尺寸不受影响。
 */
const val TEMP_AREA_WIDTH_HANDLE_ID = "area_handle_width"

/**
 * 区域调整模式下的「纵向尺寸」手柄标记 id（见 MapAreaEditor）。
 * 位于区域包围盒下侧，上下拖动只改沿 y 的尺寸（上边界固定），横向尺寸不受影响。
 */
const val TEMP_AREA_HEIGHT_HANDLE_ID = "area_handle_height"

/**
 * 整体操作手柄配色：移动绿 / 旋转紫 / 横向尺寸蓝 / 纵向尺寸青。
 * 编辑器（决定手柄位置）与渲染器（画手柄图标）共用同一份，避免两处硬编码后漂移。
 */
val TEMP_AREA_MOVE_HANDLE_COLOR: Int = Color.rgb(34, 197, 94)
val TEMP_AREA_ROTATE_HANDLE_COLOR: Int = Color.rgb(168, 85, 247)
val TEMP_AREA_WIDTH_HANDLE_COLOR: Int = Color.rgb(59, 130, 246)
val TEMP_AREA_HEIGHT_HANDLE_COLOR: Int = Color.rgb(20, 184, 166)

/**
 * 区域绘制/调整中预览多边形的描边与填充色（与顶点标记默认色一致）。
 * 固定常量，避免顶点标记因选中高亮换色时预览色随之跳变。
 */
val TEMP_AREA_PREVIEW_COLOR: Int = Color.rgb(255, 140, 0)

// 覆盖路径的端点标记色与"跳过段"色不在这里定义：它们直接取地图主题色
// （起点 = theme.accentGreen、终点 = theme.accentRed、跳过段 = theme.textDim），
// 见 GL 渲染器 render/OverlayRenderer.kt 与 Canvas 渲染器
// engine/sbMapCanvas/render/OverlayRenderer.kt —— 4 套皮肤深浅色下都能自动适配。

/**
 * 渲染器使用的标注点数据（简化版，供 GL 渲染器内部使用）
 */
data class SbMarker(
    val x: Double,
    val y: Double,
    val type: SbMarkerType,
    val color: Int,
    val name: String = "",
    val id: String = ""
)

/**
 * 渲染器使用的区域数据（简化版，供 GL 渲染器内部使用）
 */
data class SbRenderArea(
    val points: List<Pair<Double, Double>>,
    val color: Int,
    val fillColor: Int,
    val name: String = ""
)

/**
 * 后端 landmark_type (Int) → SbMarkerType 映射
 * 对齐后端 MapPointType: 1=CHARGING 2=SHELF 3=POI 4=DOCKING 5=CUSTOM 6=START 7=END
 */
fun landmarkTypeToMarkerType(code: Int): SbMarkerType = when (code) {
    1 -> SbMarkerType.CHARGING
    2 -> SbMarkerType.PICKUP
    3 -> SbMarkerType.WAYPOINT
    4 -> SbMarkerType.DROPOFF
    5 -> SbMarkerType.CUSTOM
    6 -> SbMarkerType.START
    7 -> SbMarkerType.END
    else -> SbMarkerType.WAYPOINT
}

/** 标注点类型的显示文字（统一来源，避免各处硬编码 when） */
fun landmarkTypeLabel(code: Int): String =
    if (code in 1..7) landmarkTypeToMarkerType(code).label else "标注"

/**
 * 地图标注点
 */
data class SbMapMarker(
    val id: String = "",
    val name: String = "",
    val x: Double = 0.0,
    val y: Double = 0.0,
    val type: SbMarkerType = SbMarkerType.CUSTOM,
    val color: Int = Color.rgb(59, 130, 246),
    val angle: Double = 0.0,
    val label: String = ""
) {
    companion object {
        fun defaultColorForType(type: SbMarkerType): Int = when (type) {
            SbMarkerType.WAYPOINT -> Color.rgb(59, 130, 246)
            SbMarkerType.CHARGING -> Color.rgb(52, 211, 153)
            SbMarkerType.START -> Color.rgb(255, 205, 120)
            SbMarkerType.END -> Color.rgb(239, 68, 68)
            SbMarkerType.ROBOT -> Color.rgb(255, 140, 0)
            SbMarkerType.PICKUP -> Color.rgb(251, 191, 36)
            SbMarkerType.DROPOFF -> Color.rgb(239, 68, 68)
            SbMarkerType.CUSTOM -> Color.rgb(130, 60, 210)
        }
    }
}

/**
 * 地图区域（多边形封闭区域）
 */
data class SbMapArea(
    val id: String,
    val name: String,
    val points: List<Pair<Double, Double>>,
    val type: String = "CUSTOM",
    val color: Int = 0xFF64C8FF.toInt(),
    val fillColor: Int = 0x6664C8FF.toInt()
)
