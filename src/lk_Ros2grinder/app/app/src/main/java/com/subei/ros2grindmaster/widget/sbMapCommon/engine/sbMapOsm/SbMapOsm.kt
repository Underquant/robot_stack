package com.subei.ros2grindmaster.widget.sbMapCommon.engine.sbMapOsm

// ── 容器 ──
import com.subei.ros2grindmaster.widget.sbMapCommon.engine.sbMapOsm.container.SbMapOsmContainer

// ── 视图 ──
import com.subei.ros2grindmaster.widget.sbMapCommon.engine.sbMapOsm.view.SbMapOsmView

// ── 模型（已上移至 sbMapCommon/model/SbMapOsmModel.kt）──
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapOsmCoordinateConverter
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbOsmTileSource

/**
 * sbMapOsm — 双层地图组件（OSM OpenStreetMap 底图 + 透明 OpenGL 覆盖层）
 *
 * 架构：
 *   SbMapOsmContainer                         — 外层容器（带底部工具栏）
 *   └─ SbMapOsmView                           — 双层地图核心
 *      ├─ MapView (osmdroid)                  — OSM 瓦片底图（底）
 *      └─ SbMapView (透明 GLSurfaceView)      — 标记/机器人/轨迹/区域（上）
 *
 * 对外 API（统一通过 container 调用）：
 *
 * 地图数据：
 *   container.setMapData(grid)                — 全量地图纹理
 *   container.applyFullDiff(data, w, h)       — 全量差分
 *   container.applyMapDiff(changed)           — 增量差分
 *   container.clearMap()                      — 清除地图纹理
 *
 * 标记：
 *   container.addMarker(marker)               — 添加标注点
 *   container.removeMarker(id)                — 删除标注点
 *   container.clearMarkers()                  — 清除所有标注点
 *   container.setMarkers(list)                — 批量替换标注点
 *
 * 区域：
 *   container.addArea(area)                   — 添加区域
 *   container.removeArea(name)                — 删除区域
 *   container.clearAreas()                    — 清除所有区域
 *   container.setAreas(list)                  — 批量替换区域
 *
 * 机器人：
 *   container.updateRobot(x, y, angle)        — 更新机器人位置
 *   container.addTrailPoint(x, y)             — 添加轨迹点
 *   container.clearTrail()                    — 清除轨迹
 *
 * 导航：
 *   container.setNavGoal(x, y)                — 设置导航目标
 *   container.setNavPath(list)                — 设置导航路径
 *   container.clearNav()                      — 清除导航
 *
 * 人性化：
 *   container.followMode = true/false         — 跟随模式开关
 *   container.followRobot()                   — 居中到机器人
 *   container.zoomToFit()                     — 自适应缩放
 *
 * 相机控制（通过 proView）：
 *   container.proView.setMapCenter(lat, lng, zoom)  — 设置 OSM 地图中心
 *   container.proView.osmZoom                       — OSM 缩放级别
 *   container.proView.setGlCameraTarget(x, z)       — GL 相机目标
 *   container.proView.setGlCameraDistance(dist)     — GL 相机距离
 *
 * 生命周期：
 *   container.onResume() / onPause() / onDestroy()
 *
 * 工具栏：
 *   container.showToolbar                      — 显示/隐藏底部工具栏
 *   container.onZoomInClick / onZoomOutClick   — 自定义缩放行为
 *   container.onRecenterClick / onFollowClick  — 自定义居中/跟随
 *
 * 坐标转换（通过 proView.coordinateConverter）：
 *   converter.originLat / originLng            — 栅格地图原点经纬度
 *   converter.resolution                       — 栅格地图分辨率
 *   converter.gridToLatLng(x, y)               — 栅格坐标 → 经纬度
 *   converter.latLngToGrid(lat, lng)           — 经纬度 → 栅格坐标
 */
// 确保 import 有效
@Suppress("UNUSED_IMPORT")
private typealias _ensureImports =
    SbMapOsmContainer

// 类型别名
typealias MapProContainer = SbMapOsmContainer
typealias MapProView = SbMapOsmView
typealias ProCoordinateConverter = SbMapOsmCoordinateConverter
typealias ProTileSource = SbOsmTileSource
