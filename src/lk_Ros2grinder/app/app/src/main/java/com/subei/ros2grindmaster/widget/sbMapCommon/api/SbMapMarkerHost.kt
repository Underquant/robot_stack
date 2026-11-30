package com.subei.ros2grindmaster.widget.sbMapCommon.api

import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapMarker

/**
 * 标记点操作接口（公用接口，供 MapAreaEditor 解耦具体地图视图类型）。
 *
 * SbMapHostContainer / SbMapView / SbMapCanvas3dView 等均可实现此接口。
 */
interface SbMapMarkerHost {
    val markers: List<SbMapMarker>
    fun addMarker(marker: SbMapMarker)
    fun clearMarkers()

    /** 移除指定标记（默认忽略，容器/引擎按需实现） */
    fun removeMarker(id: String) {}

    /**
     * 切换地图绘制模式（区域绘制时禁用 pan/zoom 手势）。
     *
     * 默认空实现 — 各引擎视图按需 override：
     * - sbMapCanvas 引擎（SbMapCanvas3dView / SbMapCanvas2dView）通过 areaDrawingMode 属性实现
     * - sbMapGl / sbMapOsm 引擎若已通过其他机制禁用手势，可保持空实现
     *
     * 该方法由 [com.subei.ros2grindmaster.widget.sbMapCommon.ui.MapAreaEditor]
     * 在 startDrawing / cancelDrawing / clear 时自动调用，外部通常不需要直接调用。
     */
    fun setDrawingMode(active: Boolean) {}

    /**
     * 世界坐标 → 屏幕像素（区域顶点命中判定用）。
     *
     * 默认返回 null（不支持屏幕投影的宿主/引擎），调用方需自行退化为
     * 「最近顶点」策略，不得依赖此返回值一定非空。
     */
    fun worldToScreen(worldX: Double, worldY: Double): Pair<Float, Float>? = null

    /** dp → px（顶点命中半径换算）；默认按 1x 密度，容器/引擎按实际密度覆盖 */
    fun dpToPx(dp: Float): Float = dp

    /**
     * 设置区域顶点拖动处理器（区域绘制/调整时由 MapAreaEditor 挂载）。
     *
     * @return true 表示当前引擎已接管顶点拖动（按下顶点后拖动只移动顶点、不平移地图）；
     *         false 表示引擎不支持拖动，调用方退化为「点选顶点 → 点新位置移动」
     */
    fun setVertexDragHandler(handler: SbVertexDragHandler?): Boolean = false

    /**
     * 设置矩形框选处理器（矩形绘制模式下由 MapAreaEditor 挂载）。
     *
     * @return true 表示当前引擎支持「按住拖拽框选」（按下 → 拖动 → 抬起 一步生成矩形）；
     *         false 表示不支持，调用方需退化为逐点绘制
     */
    fun setRectDrawHandler(handler: SbRectDrawHandler?): Boolean = false
}

/**
 * 区域整体操作手柄类型（[SbVertexDragHandler.hitTestHandle] 的返回值）。
 */
object SbAreaHandle {
    /** 未命中任何手柄 */
    const val NONE = -1

    /** 整体平移：拖动手柄即把整个区域按位移平移 */
    const val MOVE = 0

    /** 整体旋转：拖动手柄即把整个区域绕其中心旋转 */
    const val ROTATE = 1

    /** 横向尺寸（宽）：拖动手柄只改沿 x 的尺寸，另一轴不受影响 */
    const val WIDTH = 2

    /** 纵向尺寸（高）：拖动手柄只改沿 y 的尺寸，另一轴不受影响 */
    const val HEIGHT = 3
}

/**
 * 区域顶点拖动处理器（地图引擎在触摸手势中回调，宿主实现具体顶点逻辑）。
 *
 * 除逐顶点拖动外，还支持「整体操作手柄」（见 [SbAreaHandle]）：
 * 按下时先做顶点命中（[hitTest]），未命中顶点才做手柄命中（[hitTestHandle]），
 * 因此手柄不会抢走顶点的拖动。不支持手柄的引擎/宿主可保持默认空实现。
 */
interface SbVertexDragHandler {
    /** 按下时命中测试：返回命中的顶点下标，-1 表示未命中（手势交还地图） */
    fun hitTest(worldX: Double, worldY: Double): Int

    /** 拖动中：把 [index] 顶点移动到 (worldX, worldY) */
    fun onMove(index: Int, worldX: Double, worldY: Double)

    /**
     * 拖动结束。
     * @param moved true 表示本次手势确实拖动过（顶点已移动）；false 表示只是点击该顶点
     */
    fun onDrop(index: Int, moved: Boolean)

    /**
     * 按下时命中「整体操作手柄」测试，返回 [SbAreaHandle] 之一（[SbAreaHandle.NONE] 表示未命中）。
     * 仅在 [hitTest] 未命中顶点后调用。
     */
    fun hitTestHandle(worldX: Double, worldY: Double): Int = SbAreaHandle.NONE

    /** 手柄拖动中：按手柄语义整体变换区域（[handle] 为 [SbAreaHandle] 之一） */
    fun onHandleMove(handle: Int, worldX: Double, worldY: Double) {}

    /**
     * 手柄拖动结束。
     * @param moved true 表示本次手势确实拖动过；false 表示只是点击该手柄
     */
    fun onHandleDrop(handle: Int, moved: Boolean) {}

    /**
     * 绘制模式下地图缩放结束（双指捏合）。
     *
     * 手柄/边中点等临显示的标记位置可能按屏幕像素换算成世界坐标（见
     * [com.subei.ros2grindmaster.widget.sbMapCommon.ui.MapAreaEditor] 的 32dp 手柄间隙），
     * 缩放后需重建才能保持屏幕间隙恒定。不支持缩放的引擎可保持默认空实现。
     */
    fun onViewZoomed() {}
}

/**
 * 矩形框选处理器（地图引擎在拖拽手势中回调，宿主按对角点生成 4 个顶点）。
 *
 * 与 [SbVertexDragHandler] 的优先级：按下命中已有顶点时优先拖动顶点，
 * 未命中顶点才进入矩形框选，因此矩形生成后仍可按住角点微调。
 */
interface SbRectDrawHandler {
    /**
     * 框选进行中：(x1, y1) 为按下点，(x2, y2) 为当前拖动点（世界坐标），用于实时预览。
     * 仅在位移超过触摸阈值后才会回调。
     */
    fun onRectMove(x1: Double, y1: Double, x2: Double, y2: Double)

    /**
     * 框选结束。
     * @param moved true 表示本次手势确实拖出了矩形；false 表示位移过小（视为点击，不生成矩形）
     */
    fun onRectDone(x1: Double, y1: Double, x2: Double, y2: Double, moved: Boolean)
}
