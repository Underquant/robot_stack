package com.subei.ros2grindmaster.widget.sbMapCommon.render

import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapArea
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapMarker
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbNavExecRange
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbThemeColors

/**
 * 覆盖层/机器人渲染所需的数据源。
 *
 * [SbMapView] 实现本接口，使 [OverlayRenderer] / [RobotRenderer] 不耦合具体 View，
 * 一份绘制代码同时服务 2D/3D 场景。
 */
interface MapRenderSource {
    val theme: SbThemeColors
    val markers: List<SbMapMarker>
    val areas: List<SbMapArea>
    val robotTrail: List<Pair<Double, Double>>
    val showRobot: Boolean
    val robotX: Double
    val robotY: Double
    val robotAngle: Double
    val navGoalX: Double?
    val navGoalY: Double?
    val navOriginX: Double?
    val navOriginY: Double?
    val navPath: List<Pair<Double, Double>>

    /**
     * 导航路径的着色区间（点索引，含端点，0-based）：本次要执行的点区间 `[from, to]` 中，
     * [SbNavExecRange.doneTo] 之前画"已走完"完成色、之后画主题强调色，区间外画灰（"本次不扫"）；
     * null = 整条都用强调色（现状）。
     *
     * 默认 null：Canvas 引擎（建图页 SbMapCanvas3dView）不参与分段区分，无需改动。
     */
    val navSegExec: SbNavExecRange? get() = null

    val showNavGoal: Boolean
    val showNavPath: Boolean
    val showNavOrigin: Boolean
}

/**
 * 世界坐标 → 屏幕坐标投影（无分配版本，复用 [out] 缓冲）。
 *
 * 写入约定：
 * - [out][off]     = 屏幕 x（像素）
 * - [out][off + 1] = 屏幕 y（像素）
 * - [out][off + 2] = 保留（深度/缩放）
 */
fun interface MapProjector {
    fun project(wx: Float, wy: Float, wz: Float, out: FloatArray, off: Int)
}
