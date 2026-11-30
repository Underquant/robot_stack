package com.subei.ros2grindmaster.widget.sbMapCommon.engine.sbMapGl

import com.subei.ros2grindmaster.data.model.LandmarkItem
import com.subei.ros2grindmaster.widget.sbMapCommon.api.SbMapOverlayHost
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapMarker
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapArea
import com.subei.ros2grindmaster.widget.sbMapCommon.model.landmarkTypeToMarkerType
import com.subei.ros2grindmaster.widget.sbMapCommon.utils.MapAreaUtils

/**
 * 地图标注点/区域渲染工具。
 *
 * 将后端原始数据 [LandmarkItem] / [Map<String, Any>] 转换为地图组件的
 * [SbMapMarker] / [SbMapArea] 并清空旧数据、批量注入。
 */
object MapRendererUtils {

    /**
     * 将标注点列表渲染到地图上。
     *
     * - 先清空已有标注点
     * - 将每个 [LandmarkItem] 转为 [SbMapMarker]（含类型颜色/方向角）
     * - 刷新 [view]
     */
    fun renderLandmarks(view: SbMapOverlayHost, items: List<LandmarkItem>) {
        view.clearMarkers()
        for (item in items) {
            val markerType = landmarkTypeToMarkerType(item.landmarkType)
            view.addMarker(
                SbMapMarker(
                    id = item.id.toString(),
                    name = item.name,
                    x = item.x,
                    y = item.y,
                    type = markerType,
                    color = SbMapMarker.defaultColorForType(markerType),
                    angle = item.theta,
                    label = item.name
                )
            )
        }
    }

    /**
     * 将区域列表渲染到地图上。
     *
     * - 先清空已有区域
     * - 解析每个区域的坐标点、类型、颜色
     * - 最少 3 个点才会添加
     * - 刷新 [view]
     */
    fun renderAreas(view: SbMapOverlayHost, areas: List<Map<String, Any>>) {
        view.clearAreas()
        for (area in areas) {
            val areaId = area["id"]?.toString() ?: "area_${System.currentTimeMillis()}"
            val areaName = area["name"]?.toString() ?: "未命名"
            val areaType = MapAreaUtils.normalizeAreaType(area["type"])
            val colors = MapAreaUtils.getAreaColors(areaType)
            val points = MapAreaUtils.parseAreaPoints(area["points"] as? List<*>)
            if (points.size >= 3) {
                view.addArea(
                    SbMapArea(
                        id = areaId,
                        name = areaName,
                        points = points,
                        type = areaType,
                        color = colors[0],
                        fillColor = colors[1]
                    )
                )
            }
        }
    }
}