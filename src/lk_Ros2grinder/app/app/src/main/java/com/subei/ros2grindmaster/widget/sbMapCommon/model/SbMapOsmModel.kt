package com.subei.ros2grindmaster.widget.sbMapCommon.model

import kotlin.math.cos
import kotlin.math.ln
import kotlin.math.pow

/**
 * 坐标转换器：在栅格地图 XY（OpenGL 世界空间）和经纬度（OSM 底图）之间转换。
 *
 * 使用 WGS-84 近似将经纬度换算为本地平面坐标：
 *   1° latitude  ≈ 111320 m
 *   1° longitude ≈ 111320 × cos(originLat) m（在同一纬度带内近似）
 */
data class SbMapOsmCoordinateConverter(
    /** 栅格地图原点对应的纬度 */
    var originLat: Double = 31.2304,
    /** 栅格地图原点对应的经度 */
    var originLng: Double = 121.4737,
    /** 栅格地图分辨率（m/像素） */
    var resolution: Double = 0.05,
    /**
     * OSM 瓦片 DPI 缩放因子（对应 MapView.isTilesScaledToDpi=true 时的 density）。
     *
     * osmdroid 在 isTilesScaledToDpi=true 时，瓦片按屏幕密度放大显示，
     * 实际显示 mpp = 理论 mpp / densityScale。
     * GL 正交投影 mpp 必须与 OSM 实际显示 mpp 一致，否则拖动时
     * 标注与底图错位（手指移动 1px，底图移动 1px，标注移动 1/densityScale px，
     * 持续拖动"越来越远"）。
     *
     * 默认 1.0（未启用 DPI 缩放）；SbMapOsmView 初始化时设置为屏幕 density。
     */
    var densityScale: Float = 1f,
) {
    companion object {
        const val METERS_PER_DEG = 111320.0
    }

    /** 栅格地图 XY（世界坐标） → 经纬度 */
    fun gridToLatLng(x: Double, y: Double): Pair<Double, Double> {
        val lat = originLat + y * resolution / METERS_PER_DEG
        val lng = originLng + x * resolution / (METERS_PER_DEG * cos(Math.toRadians(originLat)))
        return Pair(lat, lng)
    }

    /** 经纬度 → 栅格地图 XY（世界坐标） */
    fun latLngToGrid(lat: Double, lng: Double): Pair<Double, Double> {
        val y = (lat - originLat) * METERS_PER_DEG / resolution
        val x = (lng - originLng) * (METERS_PER_DEG * cos(Math.toRadians(originLat))) / resolution
        return Pair(x, y)
    }

    /**
     * OSM 缩放级别 → GL 相机距离
     *
     * 保证 GL 世界空间的米数与 OSM 底图实际显示对齐。
     *
     * - OSM 理论 mpp = 156543.03 * cos(lat) / 2^zoom
     * - isTilesScaledToDpi=true 时实际显示 mpp = 理论 mpp / densityScale
     * - GL 正交投影 mpp = 2 * dist / viewHeight
     * - 匹配条件：dist = 实际mpp * viewHeight / 2
     *
     * 上限 2500m 与渲染器正交投影 far 裁剪面（3000）配套。
     */
    fun osmZoomToGlDistance(zoom: Double, viewHeight: Int = 1000): Float {
        val mpp = 156543.03 * cos(Math.toRadians(originLat)) / 2.0.pow(zoom)
        val actualMpp = mpp / densityScale
        val dist = (actualMpp * viewHeight.toFloat() / 2f).toFloat()
        return dist.coerceIn(2f, 2500f)
    }

    /** GL 相机距离 → OSM 缩放级别（正交投影逆运算，考虑 DPI 缩放） */
    fun glDistanceToOsmZoom(dist: Float, viewHeight: Int = 1000): Double {
        val actualMpp = dist * 2f / viewHeight.toFloat()
        val theoreticalMpp = actualMpp * densityScale
        if (theoreticalMpp <= 0) return 18.0
        val zoom = ln(156543.03 * cos(Math.toRadians(originLat)) / theoreticalMpp) / ln(2.0)
        return zoom.coerceIn(10.0, 21.0)
    }
}

/**
 * sbMapOsm 可用的 OSM 瓦片图源配置。
 *
 * 上移至 sbMapCommon/model，供 SbMapHostContainer（container 包）直接引用，
 * 避免 Host 反向依赖 engine 内部类型。
 */
enum class SbOsmTileSource(val displayName: String, val osmdroidAlias: String) {
    MAPNIK("标准地图", "MAPNIK"),
    USGS_SAT("卫星图", "USGS_SAT"),
    OPEN_TOPO_MAP("地形图", "OPEN_TOPO_MAP"),
}
