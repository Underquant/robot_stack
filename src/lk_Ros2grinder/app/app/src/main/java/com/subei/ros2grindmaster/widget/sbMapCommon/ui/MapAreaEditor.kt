package com.subei.ros2grindmaster.widget.sbMapCommon.ui

import android.graphics.Color
import com.subei.ros2grindmaster.widget.sbMapCommon.api.SbAreaHandle
import com.subei.ros2grindmaster.widget.sbMapCommon.api.SbMapMarkerHost
import com.subei.ros2grindmaster.widget.sbMapCommon.api.SbRectDrawHandler
import com.subei.ros2grindmaster.widget.sbMapCommon.api.SbVertexDragHandler
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapMarker
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMarkerType
import com.subei.ros2grindmaster.widget.sbMapCommon.model.TEMP_AREA_EDGE_MARKER_ID_PREFIX
import com.subei.ros2grindmaster.widget.sbMapCommon.model.TEMP_AREA_MARKER_ID_PREFIX
import com.subei.ros2grindmaster.widget.sbMapCommon.model.TEMP_AREA_HEIGHT_HANDLE_COLOR
import com.subei.ros2grindmaster.widget.sbMapCommon.model.TEMP_AREA_HEIGHT_HANDLE_ID
import com.subei.ros2grindmaster.widget.sbMapCommon.model.TEMP_AREA_MOVE_HANDLE_COLOR
import com.subei.ros2grindmaster.widget.sbMapCommon.model.TEMP_AREA_MOVE_HANDLE_ID
import com.subei.ros2grindmaster.widget.sbMapCommon.model.TEMP_AREA_ROTATE_HANDLE_COLOR
import com.subei.ros2grindmaster.widget.sbMapCommon.model.TEMP_AREA_ROTATE_HANDLE_ID
import com.subei.ros2grindmaster.widget.sbMapCommon.model.TEMP_AREA_WIDTH_HANDLE_COLOR
import com.subei.ros2grindmaster.widget.sbMapCommon.model.TEMP_AREA_WIDTH_HANDLE_ID
import com.subei.ros2grindmaster.widget.sbMapCommon.utils.MapAreaUtils
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.sin

/**
 * 地图区域编辑器（公用组件）。
 *
 * 封装区域绘制/调整过程中的状态管理、顶点操作、临时标记点与预览区域渲染等逻辑。
 * 适用于「添加区域」和「调整已有区域」场景，三引擎（sbMapGl / sbMapCanvas / sbMapOsm）共用。
 *
 * 设计要点：
 * - 依赖 [SbMapMarkerHost] 接口而非具体视图类型，实现引擎解耦；
 * - 通过 [SbMapMarkerHost.setDrawingMode] 在绘制开始/结束时切换地图手势状态
 *   （sbMapCanvas 引擎借此禁用 pan/zoom，sbMapGl / sbMapOsm 引擎若已通过其他机制禁用则保持空实现）；
 * - 临时标记点 id 以 `"area_temp_"`（顶点）/ `"area_mid_"`（边中点）前缀标识，
 *   便于按前缀过滤删除，不影响业务标记点。
 *
 * 顶点调整（[startEditing]）交互：点击顶点标记选中该顶点（屏幕距离命中，见 [findVertexNear]），
 * 再点击地图新位置即可移动选中顶点；未选中顶点时点击空白处则新增顶点。
 *
 * 边中点：多边形闭合后每条边的中点都有一个中点标记（见 [buildEdgeMidMarker]），
 * 按住它即在该边插入一个新顶点并直接进入拖动（见 [hitTest]），
 * 因此可以「就地加密顶点」而不必先删后加。
 *
 * 整体操作手柄（新建绘制画满 [MIN_POINTS] 个顶点后、以及调整已有区域时都显示）：
 * 在区域**自身坐标系**（见 [localAxes]，随区域一起旋转）的四条边外侧各放一个，
 * 依次为「整体移动」（u 负方向，四向箭头）、「横向尺寸」（u 正方向，左右双箭头）、
 * 「纵向尺寸」（v 负方向，上下双箭头）、「整体旋转」（v 正方向）。按住拖动即整体平移 /
 * 只改长 / 只改高 / 绕中心旋转；因为定位与缩放都在区域自身坐标系里，
 * 矩形旋转后再拉伸仍是矩形，不会被拉成平行四边形。
 * 四者只在顶点未命中时生效，不影响逐顶点拖动。
 *
 * 绘制模式（[DrawMode]）：
 * - [DrawMode.POLYGON]：逐点点击添加顶点（原有行为），顶点与边中点都可拖动；
 * - [DrawMode.RECT]：按住拖拽框选，抬起即生成 4 个角点（跟手实时预览）。
 *   矩形生成后 4 个角点只作显示、不参与拖动（整体平移/改长/改宽/旋转由四个手柄完成，
 *   见 [pointsInteractive]），需要逐顶点编辑时改用「多边形」模式或调整已有区域。
 */
internal class MapAreaEditor(private val mapView: SbMapMarkerHost) {

    /** 区域绘制模式：[POLYGON] 逐点点击的自由多边形；[RECT] 按住拖拽框选矩形 */
    enum class DrawMode { POLYGON, RECT }

    var isDrawing: Boolean = false
        private set

    /** 当前绘制模式（绘制过程中由外部切换，见 [setDrawMode]） */
    var drawMode: DrawMode = DrawMode.POLYGON
        private set

    /** 当前选中的顶点下标，未选中为 -1（仅调整模式下有意义） */
    var selectedIndex: Int = -1
        private set

    /**
     * 顶点发生变化（新增/撤销/拖动/插入/清空）时回调，
     * 供外部实时刷新顶点数与面积等派生信息（拖动路径不经过调用方，必须靠回调驱动）。
     */
    var onPointsChanged: (() -> Unit)? = null

    private val drawingPoints = mutableListOf<Pair<Double, Double>>()

    /** 宿主引擎是否支持「按住拖动顶点」（不支持时不显示边中点，避免出现点不动的死点） */
    private var dragSupported: Boolean = false

    /**
     * 是否显示整体操作手柄（移动/横向尺寸/纵向尺寸/旋转）。
     * 新建绘制（[startDrawing]）与调整已有区域（[startEditing]）都启用；
     * 顶点数不足 [MIN_POINTS] 时由 [refreshHandles] 自动收起，避免出现拖不动的死手柄。
     */
    private var handlesEnabled: Boolean = false

    /**
     * 顶点与边中点是否可拖动。
     *
     * 矩形模式（[DrawMode.RECT]）下 4 个角点仅作显示：矩形的整体变换（平移/改长/改宽/旋转）
     * 由四个操作手柄完成，不再需要逐顶点操作，因此不参与命中，也不显示边中点（避免出现
     * 拖不动却能点中的「死点」）。多边形模式与调整已有区域时保持可拖动。
     */
    private val pointsInteractive: Boolean get() = drawMode != DrawMode.RECT

    /** 移动手柄拖动基准：上一次手柄所在世界坐标（按下命中时初始化，见 [hitTestHandle]） */
    private var handleRefX: Double = 0.0
    private var handleRefY: Double = 0.0

    /** 旋转手柄拖动基准：上一次手柄相对区域中心的角度（按下命中时初始化） */
    private var handleRefAngle: Double = 0.0

    /**
     * 单轴尺寸手柄（横向/纵向）的拖动基准：按下时的顶点快照、区域中心、
     * 区域自身坐标系（横向轴 u / 纵向轴 v）、不动的对边坐标、被拖那条边的坐标、
     * 按下时手柄与区域的间隙。
     *
     * 换算方式为「手指位置 → 被拖那条边的新位置 → 相对按下时的比例」整体缩放，
     * 而不是逐帧乘增量：增量方式在尺寸不断变小时会连乘，几下就把区域缩成一条线。
     * 间隙取按下时的值（冻结基准，避免区域连续变换中反复重算引入漂移），
     * 否则手柄与手指会越拖越错位。
     *
     * 命中即拖动按的是「手柄中心跟手」：按下时记下手指与手柄中心在拖动轴上的偏差
     * （[axisTouchOffset]，手指按在手柄边缘时非零），拖动中先补偿该偏差再反推边位置。
     * 不补偿的话，按偏一点区域尺寸就会在首帧猛跳一下，手感是"一抓手柄区域就窜"。
     *
     * 坐标一律在 [localAxes] 给出的区域自身坐标系里换算（按下时冻结）：缩放方向与区域
     * 自己的边平行，因此矩形旋转后再拉伸仍是矩形，不会被拉成平行四边形。
     */
    private var axisRefPoints: List<Pair<Double, Double>> = emptyList()
    private var axisCenterX: Double = 0.0
    private var axisCenterY: Double = 0.0
    private var axisDirX: Double = 1.0
    private var axisDirY: Double = 0.0
    private var axisPerpX: Double = 0.0
    private var axisPerpY: Double = 1.0
    private var axisAnchor: Double = 0.0
    private var axisRefEdge: Double = 0.0
    private var axisRefGap: Double = 0.0

    /** 按下时手指与手柄中心在拖动轴上的偏差（拖动中补偿，保证手柄中心跟手、区域首帧不跳） */
    private var axisTouchOffset: Double = 0.0

    /** 顶点拖动处理器（挂到支持拖动的引擎上，拖动顶点时不平移地图） */
    private val vertexDragHandler = object : SbVertexDragHandler {
        override fun hitTest(worldX: Double, worldY: Double): Int {
            // 矩形模式的角点仅作显示：直接判定未命中，让手势落到整体操作手柄上
            if (!pointsInteractive) return -1
            val vertex = findVertexNear(worldX, worldY)
            if (vertex >= 0) return vertex
            // 未命中顶点：看是否按住某条边的中点。命中则在该边插入一个新顶点
            // （位置即触点），并直接返回它的下标，于是整段手势都在拖动这个新顶点。
            val edge = findEdgeMidNear(worldX, worldY)
            if (edge < 0) return -1
            insertVertex(edge + 1, worldX, worldY)
            return edge + 1
        }

        override fun onMove(index: Int, worldX: Double, worldY: Double) {
            if (index !in drawingPoints.indices) return
            drawingPoints[index] = Pair(worldX, worldY)
            if (selectedIndex != index) {
                // 拖动中的顶点高亮显示，便于确认正在移动哪一个
                selectedIndex = index
                refreshTempMarkers()
            } else {
                updateTempMarker(index)
            }
            notifyChanged()
        }

        override fun onDrop(index: Int, moved: Boolean) {
            if (moved) clearSelection() else selectVertex(index)
        }

        /** 绘制期间双指缩放结束：手柄间隙按屏幕 dp 换算，缩放后需重建标记位置 */
        override fun onViewZoomed() {
            if (isDrawing) refreshTempMarkers()
        }

        override fun hitTestHandle(worldX: Double, worldY: Double): Int {
            val handle = findHandleNear(worldX, worldY)
            if (handle == SbAreaHandle.NONE) return handle
            // 记下拖动基准。手柄刚性跟随区域（始终在包围盒外侧固定间隙处），
            // 因此按下时的手柄位置/角度就是位移与旋转的起点。
            val (cx, cy) = pointsCenter()
            val (hx, hy) = handlePosition(handle)
            handleRefX = hx
            handleRefY = hy
            handleRefAngle = atan2(hy - cy, hx - cx)
            if (handle == SbAreaHandle.WIDTH || handle == SbAreaHandle.HEIGHT) {
                // 尺寸手柄：记下对边（不动的那条）与被拖那条边，以及按下时的间隙；
                // 坐标全部换算到区域自身的坐标系里（u=横向轴、v=纵向轴），
                // 这样矩形旋转后拉伸是沿自己的边，形状仍是矩形
                axisRefPoints = drawingPoints.toList()
                val (u, v) = localAxes()
                val box = localBox(u, v)
                axisCenterX = cx
                axisCenterY = cy
                axisDirX = u.first
                axisDirY = u.second
                axisPerpX = v.first
                axisPerpY = v.second
                axisRefGap = handleGap(box)
                // 手指按在手柄上不一定是正中心（命中半径内任意点都算命中）：
                // 记下手指与手柄中心在拖动轴上的偏差，拖动中补偿，保证按下去区域不动、
                // 拖多少手柄中心就走多少（否则按偏一点，区域尺寸首帧就跳一下）
                val axisX = if (handle == SbAreaHandle.WIDTH) axisDirX else axisPerpX
                val axisY = if (handle == SbAreaHandle.WIDTH) axisDirY else axisPerpY
                axisTouchOffset = (worldX - hx) * axisX + (worldY - hy) * axisY
                if (handle == SbAreaHandle.WIDTH) {
                    // 横向：拖 u 正方向那条边，负方向那条边固定
                    axisAnchor = box.aMin
                    axisRefEdge = box.aMax
                } else {
                    // 纵向：拖 v 负方向那条边，正方向那条边固定
                    axisAnchor = box.bMax
                    axisRefEdge = box.bMin
                }
            }
            return handle
        }

        override fun onHandleMove(handle: Int, worldX: Double, worldY: Double) {
            if (drawingPoints.size < MIN_POINTS) return
            when (handle) {
                SbAreaHandle.MOVE -> {
                    val dx = worldX - handleRefX
                    val dy = worldY - handleRefY
                    if (dx == 0.0 && dy == 0.0) return
                    drawingPoints.indices.forEach { i ->
                        val (px, py) = drawingPoints[i]
                        drawingPoints[i] = Pair(px + dx, py + dy)
                    }
                    handleRefX = worldX
                    handleRefY = worldY
                }
                SbAreaHandle.ROTATE -> {
                    val (cx, cy) = pointsCenter()
                    val angle = atan2(worldY - cy, worldX - cx)
                    // 归一化到 (-π, π]，避免跨越 ±π 时整圈反向猛转
                    val delta = atan2(sin(angle - handleRefAngle), cos(angle - handleRefAngle))
                    if (delta == 0.0) return
                    val cosD = cos(delta)
                    val sinD = sin(delta)
                    drawingPoints.indices.forEach { i ->
                        val (px, py) = drawingPoints[i]
                        val rx = px - cx
                        val ry = py - cy
                        drawingPoints[i] = Pair(cx + rx * cosD - ry * sinD, cy + rx * sinD + ry * cosD)
                    }
                    handleRefAngle = angle
                }
                SbAreaHandle.WIDTH, SbAreaHandle.HEIGHT -> {
                    if (axisRefPoints.size < MIN_POINTS) return
                    val horizontal = handle == SbAreaHandle.WIDTH
                    val span = axisRefEdge - axisAnchor
                    if (abs(span) < EPS) return
                    // 手指位置换算到区域自身的坐标系：横向手柄看 u 轴分量，纵向手柄看 v 轴分量
                    val worldDx = worldX - axisCenterX
                    val worldDy = worldY - axisCenterY
                    // 先补偿按下时手指与手柄中心的偏差（手柄中心跟手），再换算到区域自身坐标系：
                    // 横向手柄看 u 轴分量，纵向手柄看 v 轴分量
                    val touch = (if (horizontal) {
                        worldDx * axisDirX + worldDy * axisDirY
                    } else {
                        worldDx * axisPerpX + worldDy * axisPerpY
                    }) - axisTouchOffset
                    // 手柄在被拖那条边外 axisRefGap 处，手指在反方向减去这段间隙才是边的新坐标：
                    // 横向手柄在 u 正方向边外（新坐标 = 手指 - 间隙），纵向手柄在 v 负方向边外（新坐标 = 手指 + 间隙）
                    val edge = touch - if (horizontal) axisRefGap else -axisRefGap
                    // 夹住比例：反向拖过对边会镜像翻转、贴到对边会把区域压成一条线，两端都不该发生
                    val factor = ((edge - axisAnchor) / span).coerceIn(MIN_SCALE_FACTOR, MAX_SCALE_FACTOR)
                    if (factor == 1.0) return
                    // 只按比例改这一轴的坐标，另一轴原样保留：长与宽互不影响；
                    // 缩放方向与区域自己的边平行，因此矩形旋转后拉伸仍是矩形（不会变平行四边形）
                    drawingPoints.clear()
                    axisRefPoints.forEach { (px, py) ->
                        val dx = px - axisCenterX
                        val dy = py - axisCenterY
                        val a = dx * axisDirX + dy * axisDirY
                        val b = dx * axisPerpX + dy * axisPerpY
                        val na = if (horizontal) axisAnchor + (a - axisAnchor) * factor else a
                        val nb = if (horizontal) b else axisAnchor + (b - axisAnchor) * factor
                        drawingPoints.add(
                            Pair(
                                axisCenterX + na * axisDirX + nb * axisPerpX,
                                axisCenterY + na * axisDirY + nb * axisPerpY
                            )
                        )
                    }
                }
            }
            refreshTempMarkers()
            notifyChanged()
        }
    }

    /** 矩形是否已框选完成（[DrawMode.RECT] 下 [canFinish] 的判据） */
    private var rectDefined: Boolean = false

    /** 本次框选是否已开始改动顶点（用于把「框选前」的顶点快照一次） */
    private var rectDragging: Boolean = false

    /** 框选开始前的顶点快照（框选被取消或矩形过小时回滚） */
    private var rectBackup: List<Pair<Double, Double>> = emptyList()
    private var rectBackupDefined: Boolean = false

    /** 矩形框选处理器（挂到支持框选的引擎上，按下未命中顶点时拖出矩形） */
    private val rectDrawHandler = object : SbRectDrawHandler {
        override fun onRectMove(x1: Double, y1: Double, x2: Double, y2: Double) {
            if (!isDrawing || drawMode != DrawMode.RECT) return
            if (!rectDragging) {
                rectDragging = true
                rectBackup = drawingPoints.toList()
                rectBackupDefined = rectDefined
                // 丢弃上一次绘制残留的边中点：框选过程中只跟手更新 4 个角点
                clearTempMarkers()
            }
            applyRect(x1, y1, x2, y2, committed = false)
        }

        override fun onRectDone(x1: Double, y1: Double, x2: Double, y2: Double, moved: Boolean) {
            if (!isDrawing || drawMode != DrawMode.RECT) return
            val dragging = rectDragging
            rectDragging = false
            // 未拖动过（点击）或手势被取消（引擎回传 moved=false）：不改动已有顶点
            if (!moved) {
                if (dragging) rollbackRect()
                return
            }
            if (!isRectValid(x1, y1, x2, y2)) {
                // 退化的细条矩形：回滚，避免误操作丢失已画好的区域
                if (dragging) rollbackRect()
                return
            }
            applyRect(x1, y1, x2, y2, committed = true)
        }
    }

    val pointCount: Int get() = drawingPoints.size

    fun startDrawing(mode: DrawMode = DrawMode.POLYGON) {
        isDrawing = true
        drawMode = mode
        selectedIndex = -1
        // 新建绘制同样显示整体操作手柄：画满 MIN_POINTS 个顶点后即可整体平移/改长/改宽/旋转，
        // 顶点不足时 refreshHandles 会自动收起手柄（不给「拖不动的死手柄」）
        handlesEnabled = true
        drawingPoints.clear()
        resetRectState()
        mapView.setDrawingMode(true)
        // 拖动处理器两种模式都挂载：矩形模式下它的 hitTest 恒返回未命中（角点仅显示），
        // 但手柄拖动依赖它把「手柄按下」这条路径接管下来，因此不能省
        dragSupported = mapView.setVertexDragHandler(vertexDragHandler)
        mapView.setRectDrawHandler(if (mode == DrawMode.RECT) rectDrawHandler else null)
        refreshTempMarkers()
        notifyChanged()
    }

    /**
     * 绘制过程中切换绘制模式（矩形 ⇄ 多边形）。
     * 切换会清空已放置的顶点，避免两种模式的顶点语义混淆。
     */
    fun setDrawMode(mode: DrawMode) {
        if (drawMode == mode) return
        drawMode = mode
        if (!isDrawing) return
        drawingPoints.clear()
        selectedIndex = -1
        resetRectState()
        mapView.setRectDrawHandler(if (mode == DrawMode.RECT) rectDrawHandler else null)
        refreshTempMarkers()
        notifyChanged()
    }

    fun startEditing(initialPoints: List<Pair<Double, Double>>, selected: Int = -1) {
        isDrawing = true
        // 调整已有区域一律按自由多边形编辑（矩形只是绘制期的快捷方式）
        drawMode = DrawMode.POLYGON
        selectedIndex = if (selected in initialPoints.indices) selected else -1
        // 调整已有区域：显示整体操作手柄
        handlesEnabled = true
        drawingPoints.clear()
        drawingPoints.addAll(initialPoints)
        resetRectState()
        mapView.setDrawingMode(true)
        dragSupported = mapView.setVertexDragHandler(vertexDragHandler)
        mapView.setRectDrawHandler(null)
        refreshTempMarkers()
        notifyChanged()
    }

    fun cancelDrawing() {
        isDrawing = false
        selectedIndex = -1
        drawingPoints.clear()
        resetRectState()
        clearTempMarkers()
        mapView.setVertexDragHandler(null)
        mapView.setRectDrawHandler(null)
        mapView.setDrawingMode(false)
        notifyChanged()
    }

    fun addPoint(worldX: Double, worldY: Double) {
        if (!isDrawing) return
        // 矩形模式由拖拽框选生成顶点，点击不产生顶点
        if (drawMode == DrawMode.RECT) return
        drawingPoints.add(Pair(worldX, worldY))
        refreshTempMarkers()
        notifyChanged()
    }

    /**
     * 在下标 [index] 处插入一个新顶点（用于「按住边中点加点」），
     * 并把插入后的顶点置为选中、重建全部临时标记（含各边中点）。
     */
    private fun insertVertex(index: Int, worldX: Double, worldY: Double) {
        if (!isDrawing) return
        drawingPoints.add(index.coerceIn(0, drawingPoints.size), Pair(worldX, worldY))
        selectedIndex = index
        refreshTempMarkers()
        notifyChanged()
    }

    fun undoLastPoint(): Boolean {
        if (!isDrawing || drawingPoints.isEmpty()) return false
        // 矩形的 4 个角点是整体生成的，撤销即整体清空（再拖拽重新框选）
        if (drawMode == DrawMode.RECT) return clearPoints()
        drawingPoints.removeAt(drawingPoints.lastIndex)
        if (selectedIndex >= drawingPoints.size) selectedIndex = -1
        refreshTempMarkers()
        notifyChanged()
        return true
    }

    /** 清空已放置的全部顶点（保留绘制模式，便于重新绘制） */
    fun clearPoints(): Boolean {
        if (!isDrawing || drawingPoints.isEmpty()) return false
        drawingPoints.clear()
        selectedIndex = -1
        resetRectState()
        refreshTempMarkers()
        notifyChanged()
        return true
    }

    /** 是否可完成绘制：矩形需已框选完成；自由多边形需 ≥ [MIN_POINTS] 个顶点 */
    fun canFinish(): Boolean = isDrawing && when (drawMode) {
        DrawMode.RECT -> rectDefined
        DrawMode.POLYGON -> drawingPoints.size >= MIN_POINTS
    }

    fun getPoints(): List<Pair<Double, Double>> = drawingPoints.toList()

    /** 选中指定顶点（调整模式下用） */
    fun selectVertex(index: Int) {
        if (!isDrawing || index !in drawingPoints.indices) return
        selectedIndex = index
        refreshTempMarkers()
    }

    /** 移动指定顶点到新位置（调整模式下用） */
    fun moveVertex(index: Int, worldX: Double, worldY: Double): Boolean {
        if (!isDrawing || index !in drawingPoints.indices) return false
        drawingPoints[index] = Pair(worldX, worldY)
        updateTempMarker(index)
        notifyChanged()
        return true
    }

    /**
     * 命中距离 (worldX, worldY) 最近的顶点下标；未命中返回 -1。
     *
     * 优先按屏幕距离判定（[SbMapMarkerHost.worldToScreen]，阈值 [HIT_RADIUS_DP] dp），
     * 保证不同缩放级别下点击手感一致；宿主/引擎不支持屏幕投影时退化为最近顶点。
     */
    fun findVertexNear(worldX: Double, worldY: Double): Int {
        if (!isDrawing || drawingPoints.isEmpty()) return -1
        val tap = mapView.worldToScreen(worldX, worldY)
        if (tap != null) {
            val maxD2 = mapView.dpToPx(HIT_RADIUS_DP).let { it * it }
            var best = -1
            var bestD2 = Float.MAX_VALUE
            drawingPoints.forEachIndexed { index, (px, py) ->
                val s = mapView.worldToScreen(px, py) ?: return@forEachIndexed
                val d2 = (s.first - tap.first) * (s.first - tap.first) +
                    (s.second - tap.second) * (s.second - tap.second)
                if (d2 < bestD2) {
                    bestD2 = d2
                    best = index
                }
            }
            return if (bestD2 <= maxD2) best else -1
        }
        // 无屏幕投影能力：退化为最近顶点（不设阈值），仍可完成「先选后移」
        var best = -1
        var bestD2 = Double.MAX_VALUE
        drawingPoints.forEachIndexed { index, (px, py) ->
            val dx = px - worldX
            val dy = py - worldY
            val d2 = dx * dx + dy * dy
            if (d2 < bestD2) {
                bestD2 = d2
                best = index
            }
        }
        return best
    }

    /**
     * 命中距离 (worldX, worldY) 最近「边中点」的边下标（边 i 连接顶点 i 与 i+1）；
     * 未命中返回 -1。多边形未闭合（顶点数 < [MIN_POINTS]）时不存在边中点。
     *
     * 判定方式与 [findVertexNear] 一致（屏幕距离 + 阈值 [HIT_RADIUS_DP] dp）。
     */
    fun findEdgeMidNear(worldX: Double, worldY: Double): Int {
        if (!isDrawing || drawingPoints.size < MIN_POINTS) return -1
        val mids = edgeMidpoints()
        val tap = mapView.worldToScreen(worldX, worldY)
        if (tap != null) {
            val maxD2 = mapView.dpToPx(HIT_RADIUS_DP).let { it * it }
            var best = -1
            var bestD2 = Float.MAX_VALUE
            mids.forEachIndexed { edge, (mx, my) ->
                val s = mapView.worldToScreen(mx, my) ?: return@forEachIndexed
                val d2 = (s.first - tap.first) * (s.first - tap.first) +
                    (s.second - tap.second) * (s.second - tap.second)
                if (d2 < bestD2) {
                    bestD2 = d2
                    best = edge
                }
            }
            return if (bestD2 <= maxD2) best else -1
        }
        var best = -1
        var bestD2 = Double.MAX_VALUE
        mids.forEachIndexed { edge, (mx, my) ->
            val dx = mx - worldX
            val dy = my - worldY
            val d2 = dx * dx + dy * dy
            if (d2 < bestD2) {
                bestD2 = d2
                best = edge
            }
        }
        return best
    }

    /**
     * 命中整体操作手柄（移动 / 横向尺寸 / 纵向尺寸 / 旋转），返回 [SbAreaHandle] 之一，
     * 未命中返回 [SbAreaHandle.NONE]。
     *
     * 判定方式与 [findVertexNear] 一致（屏幕距离 + 阈值 [HIT_RADIUS_DP] dp）。
     * 引擎侧只在顶点未命中后才调用它（见 [SbVertexDragHandler.hitTestHandle]），
     * 因此不会与逐顶点拖动抢手势。
     */
    fun findHandleNear(worldX: Double, worldY: Double): Int {
        if (!handlesEnabled || !dragSupported) return SbAreaHandle.NONE
        if (drawingPoints.size < MIN_POINTS) return SbAreaHandle.NONE
        val tap = mapView.worldToScreen(worldX, worldY) ?: return SbAreaHandle.NONE
        val maxD2 = mapView.dpToPx(HIT_RADIUS_DP).let { it * it }
        var best = SbAreaHandle.NONE
        var bestD2 = Float.MAX_VALUE
        for (handle in intArrayOf(
            SbAreaHandle.MOVE,
            SbAreaHandle.WIDTH,
            SbAreaHandle.HEIGHT,
            SbAreaHandle.ROTATE
        )) {
            val (hx, hy) = handlePosition(handle)
            val s = mapView.worldToScreen(hx, hy) ?: continue
            val d2 = (s.first - tap.first) * (s.first - tap.first) +
                (s.second - tap.second) * (s.second - tap.second)
            if (d2 < bestD2) {
                bestD2 = d2
                best = handle
            }
        }
        return if (best == SbAreaHandle.NONE || bestD2 > maxD2) SbAreaHandle.NONE else best
    }

    /**
     * 手柄 [handle] 的世界坐标（顶点不足 3 个时无手柄，退化为区域中心）。
     * 区域自身坐标系（[localAxes]）的四条边各放一个：u 负方向=移动、u 正方向=横向尺寸、
     * v 负方向=纵向尺寸、v 正方向=旋转；手柄落在哪个方向，拖动就只作用在哪个方向。
     *
     * 因为用的是区域自身坐标系，矩形旋转后手柄会跟着一起转（始终贴在矩形自己的边上），
     * 轴对齐时与直接用世界坐标轴的左右上下完全等价。
     */
    private fun handlePosition(handle: Int): Pair<Double, Double> {
        if (drawingPoints.size < MIN_POINTS) return pointsCenter()
        val (cx, cy) = pointsCenter()
        val (u, v) = localAxes()
        val box = localBox(u, v)
        val gap = handleGap(box)
        return when (handle) {
            // 移动手柄放在 u 负方向外侧（四向箭头，拖它整体平移）
            SbAreaHandle.MOVE -> offsetAlong(cx, cy, u, box.aMin - gap)
            // 旋转手柄放在 v 正方向外侧
            SbAreaHandle.ROTATE -> offsetAlong(cx, cy, v, box.bMax + gap)
            // 纵向尺寸手柄放在 v 负方向外侧
            SbAreaHandle.HEIGHT -> offsetAlong(cx, cy, v, box.bMin - gap)
            // 横向尺寸手柄放在 u 正方向外侧
            else -> offsetAlong(cx, cy, u, box.aMax + gap)
        }
    }

    /** 区域中心沿单位向量 [axis] 平移 [dist] 后的世界坐标 */
    private fun offsetAlong(
        cx: Double,
        cy: Double,
        axis: Pair<Double, Double>,
        dist: Double
    ): Pair<Double, Double> = Pair(cx + axis.first * dist, cy + axis.second * dist)

    /** 顶点坐标平均值（旋转围绕它进行，因此旋转过程中它保持不变） */
    private fun pointsCenter(): Pair<Double, Double> {
        if (drawingPoints.isEmpty()) return Pair(0.0, 0.0)
        var sumX = 0.0
        var sumY = 0.0
        drawingPoints.forEach { sumX += it.first; sumY += it.second }
        return Pair(sumX / drawingPoints.size, sumY / drawingPoints.size)
    }

    /**
     * 区域自身的坐标系：u 沿第一条边（「横向」），v 与 u 正交（「纵向」），两者都是单位向量。
     *
     * 手柄定位与尺寸缩放都在这个坐标系里做，因此矩形旋转后拉伸仍沿着自己的边，
     * 形状保持矩形；轴对齐矩形得到 u=(1,0)、v=(0,1)，与直接用世界坐标轴完全等价。
     * v 的朝向取「与第二条边同侧」的那一侧，保证纵向手柄落在区域长出去的那一边。
     */
    private fun localAxes(): Pair<Pair<Double, Double>, Pair<Double, Double>> {
        val p0 = drawingPoints[0]
        val p1 = drawingPoints[1 % drawingPoints.size]
        var ux = p1.first - p0.first
        var uy = p1.second - p0.second
        val len = hypot(ux, uy)
        if (len < EPS) {
            // 首条边退化：无法定方向，回退到世界坐标轴
            ux = 1.0
            uy = 0.0
        } else {
            ux /= len
            uy /= len
        }
        val p2 = drawingPoints[2 % drawingPoints.size]
        var vx = -uy
        var vy = ux
        if ((p2.first - p0.first) * vx + (p2.second - p0.second) * vy < 0) {
            vx = -vx
            vy = -vy
        }
        return Pair(Pair(ux, uy), Pair(vx, vy))
    }

    /**
     * 区域在自身坐标系（[localAxes]）下、相对区域中心的包围盒。
     * [aMin]/[aMax] 为 u 轴上的最小/最大投影，[bMin]/[bMax] 为 v 轴上的。
     */
    private fun localBox(u: Pair<Double, Double>, v: Pair<Double, Double>): LocalBox {
        val (cx, cy) = pointsCenter()
        var aMin = Double.MAX_VALUE
        var aMax = -Double.MAX_VALUE
        var bMin = Double.MAX_VALUE
        var bMax = -Double.MAX_VALUE
        drawingPoints.forEach { (x, y) ->
            val dx = x - cx
            val dy = y - cy
            val a = dx * u.first + dy * u.second
            val b = dx * v.first + dy * v.second
            if (a < aMin) aMin = a
            if (a > aMax) aMax = a
            if (b < bMin) bMin = b
            if (b > bMax) bMax = b
        }
        return LocalBox(aMin, aMax, bMin, bMax)
    }

    /**
     * 手柄与区域之间的间隙（世界单位）。
     *
     * 按屏幕像素恒定（[HANDLE_GAP_DP] dp）：手柄始终紧贴区域边缘外侧固定屏幕距离，
     * 大小区域手感一致。此前按区域外包尺寸的 25% 取值，区域画得大（接近满屏）时
     * 四个手柄被推到视野之外，绘制模式又冻结了平移缩放，手柄等于消失 —— 表现就是
     * "添加/编辑区域时的 4 个操作按钮经常看不到"。
     *
     * 间隙取值大于顶点命中半径（[HIT_RADIUS_DP]），保证手柄中心不会被顶点命中抢占。
     * 宿主不支持屏幕投影时退化为原来的尺寸比例逻辑（[HANDLE_GAP_RATIO]）。
     */
    private fun handleGap(box: LocalBox): Double {
        val pxPerWorld = screenPxPerWorldUnit()
        if (pxPerWorld > 0f) return mapView.dpToPx(HANDLE_GAP_DP).toDouble() / pxPerWorld
        return max(box.aMax - box.aMin, box.bMax - box.bMin) * HANDLE_GAP_RATIO
    }

    /** 区域中心附近 1 世界单位对应的屏幕像素数（不支持投影或值无效时返回 0） */
    private fun screenPxPerWorldUnit(): Float {
        val (cx, cy) = pointsCenter()
        val s0 = mapView.worldToScreen(cx, cy) ?: return 0f
        val s1 = mapView.worldToScreen(cx + 1.0, cy) ?: return 0f
        val d = hypot((s1.first - s0.first).toDouble(), (s1.second - s0.second).toDouble())
        return if (d > 0.5) d.toFloat() else 0f
    }

    /** 区域在自身坐标系下相对中心的包围盒，见 [localBox] */
    private data class LocalBox(
        val aMin: Double,
        val aMax: Double,
        val bMin: Double,
        val bMax: Double
    )

    /** 各条边的中点世界坐标，下标即边下标（边 i：顶点 i → 顶点 i+1，最后一条边闭合回 0） */
    private fun edgeMidpoints(): List<Pair<Double, Double>> {
        val n = drawingPoints.size
        if (n < MIN_POINTS) return emptyList()
        return drawingPoints.indices.map { i ->
            val a = drawingPoints[i]
            val b = drawingPoints[(i + 1) % n]
            Pair((a.first + b.first) / 2.0, (a.second + b.second) / 2.0)
        }
    }

    /** 取消当前选中（调整模式下用） */
    fun clearSelection() {
        if (selectedIndex < 0) return
        selectedIndex = -1
        refreshTempMarkers()
    }

    fun clear() {
        isDrawing = false
        selectedIndex = -1
        drawingPoints.clear()
        resetRectState()
        clearTempMarkers()
        mapView.setVertexDragHandler(null)
        mapView.setRectDrawHandler(null)
        mapView.setDrawingMode(false)
        notifyChanged()
    }

    private fun notifyChanged() {
        onPointsChanged?.invoke()
    }

    // ── 矩形框选 ────────────────────────────────

    /**
     * 用对角点生成矩形的 4 个顶点（顺序：左下 → 右下 → 右上 → 左上，首尾闭合即矩形）。
     *
     * [committed] 为 false 表示框选进行中的跟手预览：只增量替换 4 个角点标记，
     * 不做全量重建（框选过程中每帧都会调用，必须保持轻量）。
     */
    private fun applyRect(x1: Double, y1: Double, x2: Double, y2: Double, committed: Boolean) {
        drawingPoints.clear()
        drawingPoints.add(Pair(x1, y1))
        drawingPoints.add(Pair(x2, y1))
        drawingPoints.add(Pair(x2, y2))
        drawingPoints.add(Pair(x1, y2))
        selectedIndex = -1
        rectDefined = committed
        if (committed) refreshTempMarkers() else updateRectMarkers()
        notifyChanged()
    }

    /** 框选过程中的轻量刷新：只替换 4 个角点标记（角点数固定，无需清空重建） */
    private fun updateRectMarkers() {
        drawingPoints.indices.forEach { index ->
            mapView.removeMarker("$TEMP_AREA_MARKER_ID_PREFIX$index")
            mapView.addMarker(buildTempMarker(index))
        }
    }

    /**
     * 框选出的矩形是否可用：要求长与宽在屏幕上都不小于 [MIN_RECT_DP]。
     * 用屏幕距离而非世界距离判定，手感不随缩放级别变化；
     * 宿主不支持屏幕投影时退化为「长宽非零」。
     */
    private fun isRectValid(x1: Double, y1: Double, x2: Double, y2: Double): Boolean {
        val s1 = mapView.worldToScreen(x1, y1)
        val s2 = mapView.worldToScreen(x2, y2)
        if (s1 != null && s2 != null) {
            val minPx = mapView.dpToPx(MIN_RECT_DP)
            return abs(s2.first - s1.first) >= minPx && abs(s2.second - s1.second) >= minPx
        }
        return x1 != x2 && y1 != y2
    }

    /** 撤销本次框选的临时改动，恢复框选前的顶点（框选被取消或矩形过小时调用） */
    private fun rollbackRect() {
        drawingPoints.clear()
        drawingPoints.addAll(rectBackup)
        rectDefined = rectBackupDefined
        selectedIndex = -1
        refreshTempMarkers()
        notifyChanged()
    }

    /** 复位矩形框选状态（每次开始绘制/切换模式/清空时调用） */
    private fun resetRectState() {
        rectDefined = false
        rectDragging = false
        rectBackup = emptyList()
        rectBackupDefined = false
    }

    private fun refreshTempMarkers() {
        clearTempMarkers()
        drawingPoints.indices.forEach { mapView.addMarker(buildTempMarker(it)) }
        // 边中点：需要「按住拖动」的能力才有意义，否则不显示（避免点不动的死点）；
        // 矩形模式角点不可拖动，同样不显示边中点
        if (dragSupported && pointsInteractive) {
            edgeMidpoints().indices.forEach { mapView.addMarker(buildEdgeMidMarker(it)) }
        }
        refreshHandles()
    }

    /**
     * 重建四个整体操作手柄：移动（左）、横向尺寸（右）、纵向尺寸（下）、旋转（上）。
     * 手柄位置由顶点算出，因此顶点变化、整体平移/旋转/改尺寸后都必须同步刷新。
     * [handlesEnabled] 为 false、引擎不支持拖动、或顶点数不足 [MIN_POINTS] 时不显示。
     */
    private fun refreshHandles() {
        mapView.removeMarker(TEMP_AREA_MOVE_HANDLE_ID)
        mapView.removeMarker(TEMP_AREA_ROTATE_HANDLE_ID)
        mapView.removeMarker(TEMP_AREA_WIDTH_HANDLE_ID)
        mapView.removeMarker(TEMP_AREA_HEIGHT_HANDLE_ID)
        if (!handlesEnabled || !dragSupported || drawingPoints.size < MIN_POINTS) return
        mapView.addMarker(buildHandleMarker(SbAreaHandle.MOVE))
        mapView.addMarker(buildHandleMarker(SbAreaHandle.WIDTH))
        mapView.addMarker(buildHandleMarker(SbAreaHandle.HEIGHT))
        mapView.addMarker(buildHandleMarker(SbAreaHandle.ROTATE))
    }

    /**
     * 仅更新单个顶点标记（拖动顶点时高频调用）。
     * 采用「移除旧标记 + 添加新标记」，渲染时的顶点顺序由 id 序号决定（见 MapAreaUtils.tempAreaMarkersOrdered）。
     * 顶点移动会带动相邻两条边的中点与整体操作手柄，因此一并刷新。
     */
    private fun updateTempMarker(index: Int) {
        if (index !in drawingPoints.indices) return
        mapView.removeMarker("$TEMP_AREA_MARKER_ID_PREFIX$index")
        mapView.addMarker(buildTempMarker(index))
        if (dragSupported && pointsInteractive && drawingPoints.size >= MIN_POINTS) {
            val n = drawingPoints.size
            // 顶点 index 分别是边 (index-1) 的终点与边 index 的起点
            arrayOf((index - 1 + n) % n, index).distinct().forEach { edge ->
                mapView.removeMarker("$TEMP_AREA_EDGE_MARKER_ID_PREFIX$edge")
                mapView.addMarker(buildEdgeMidMarker(edge))
            }
        }
        refreshHandles()
    }

    private fun buildTempMarker(index: Int): SbMapMarker {
        val (wx, wy) = drawingPoints[index]
        return SbMapMarker(
            id = "$TEMP_AREA_MARKER_ID_PREFIX$index",
            name = "${index + 1}",
            label = "",
            x = wx, y = wy,
            type = SbMarkerType.CUSTOM,
            color = if (index == selectedIndex) TEMP_MARKER_SELECTED_COLOR else TEMP_MARKER_COLOR
        )
    }

    /** 边 [edge] 的中点标记（按住它即在该边插入新顶点） */
    private fun buildEdgeMidMarker(edge: Int): SbMapMarker {
        val (wx, wy) = edgeMidpoints()[edge]
        return SbMapMarker(
            id = "$TEMP_AREA_EDGE_MARKER_ID_PREFIX$edge",
            name = "",
            label = "",
            x = wx, y = wy,
            type = SbMarkerType.CUSTOM,
            color = EDGE_MID_MARKER_COLOR
        )
    }

    /** 整体操作手柄标记（拖它整体平移 / 只改横向尺寸 / 只改纵向尺寸 / 绕中心旋转，见 [findHandleNear]） */
    private fun buildHandleMarker(handle: Int): SbMapMarker {
        val (wx, wy) = handlePosition(handle)
        val id = when (handle) {
            SbAreaHandle.MOVE -> TEMP_AREA_MOVE_HANDLE_ID
            SbAreaHandle.WIDTH -> TEMP_AREA_WIDTH_HANDLE_ID
            SbAreaHandle.HEIGHT -> TEMP_AREA_HEIGHT_HANDLE_ID
            else -> TEMP_AREA_ROTATE_HANDLE_ID
        }
        val color = when (handle) {
            SbAreaHandle.MOVE -> TEMP_AREA_MOVE_HANDLE_COLOR
            SbAreaHandle.WIDTH -> TEMP_AREA_WIDTH_HANDLE_COLOR
            SbAreaHandle.HEIGHT -> TEMP_AREA_HEIGHT_HANDLE_COLOR
            else -> TEMP_AREA_ROTATE_HANDLE_COLOR
        }
        return SbMapMarker(
            id = id,
            name = "",
            label = "",
            x = wx, y = wy,
            type = SbMarkerType.CUSTOM,
            color = color
        )
    }

    private fun clearTempMarkers() {
        // 接口未提供按前缀批量删除的能力，采用「保留非临时点 + 全清重建」策略。
        // 标记点数量通常不多（数十个量级），性能影响可忽略；同时保证引擎内部 list 一致性。
        val nonTemp = mapView.markers.filterNot { MapAreaUtils.isTempAreaMarkerId(it.id) }
        mapView.clearMarkers()
        nonTemp.forEach { mapView.addMarker(it) }
    }

    companion object {
        const val MIN_POINTS = 3

        /** 顶点命中半径（dp）：点击落在此范围内的顶点上视为选中该顶点 */
        private const val HIT_RADIUS_DP = 24f

        /** 矩形框选的最小边长（dp）：屏幕上任一边小于它视为误触，丢弃并回滚 */
        private const val MIN_RECT_DP = 12f

        private val TEMP_MARKER_COLOR = Color.rgb(255, 140, 0)

        /** 选中顶点高亮色（青色，与默认橙色区分） */
        private val TEMP_MARKER_SELECTED_COLOR = Color.rgb(0, 212, 255)

        /** 边中点标记色（灰蓝，与顶点橙/选中青都拉开区分） */
        private val EDGE_MID_MARKER_COLOR = Color.rgb(148, 163, 184)

        /**
         * 手柄与区域包围盒的间隙比例（相对区域外包尺寸）。
         * 仅在不支持屏幕投影的宿主退化路径中使用；支持投影时用屏幕恒定的 [HANDLE_GAP_DP]。
         */
        private const val HANDLE_GAP_RATIO = 0.25

        /**
         * 手柄与区域边缘的屏幕恒定间隙（dp）。
         * 必须大于顶点命中半径（[HIT_RADIUS_DP] = 24dp），否则手柄中心落在顶点命中区
         * 内会被顶点拖动抢占；取 32dp 让手柄尽量远离顶点命中区，抓手柄不容易误拖顶点，
         * 手柄内缘也不至于压住区域轮廓线。
         */
        private const val HANDLE_GAP_DP = 32f

        /**
         * 尺寸手柄的单次比例上下限：反向拖过对边会镜像翻转、贴到对边会把区域压成一条线，
         * 两端都夹住，保证拖动过程中形状不翻、尺寸不退化。
         */
        private const val MIN_SCALE_FACTOR = 0.05
        private const val MAX_SCALE_FACTOR = 20.0

        /** 世界坐标下的浮点零判据（用于判定包围盒某一边长度是否退化） */
        private const val EPS = 1e-9
    }
}
