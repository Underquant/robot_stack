package com.subei.ros2grindmaster.widget.sbMapCommon.engine.sbMapOsm.tilesource

import org.osmdroid.tileprovider.tilesource.OnlineTileSourceBase
import org.osmdroid.util.MapTileIndex

/**
 * 天地图（Tianditu）osmdroid 图源封装。
 *
 * 天地图瓦片端点（新版 WMTS 接口，旧 DataServer 接口已停用，请求会返回 403）：
 * https://t{0-7}.tianditu.gov.cn/{layer}_w/wmts?SERVICE=WMTS&REQUEST=GetTile&VERSION=1.0.0
 *   &LAYER={layer}&STYLE=default&TILEMATRIXSET=w&FORMAT=tiles&TILEMATRIX={z}&TILEROW={y}&TILECOL={x}&tk={key}
 * - vec_w：矢量底图（WGS-84 / CGCS2000，与 OSM 坐标系兼容，无需偏移转换）
 * - img_w：卫星影像
 * - cva_w：矢量注记（中文地名/道路名，配合卫星图使用）
 *
 * ⚠️ URL 拼接注意：osmdroid 6.1.18 的 [XYTileSource] **不支持** {x}/{y}/{z} 占位符，
 * 其 getTileURLString() 固定拼接 baseUrl + zoom + "/" + x + "/" + y（见反编译实现），
 * 把带占位符的 WMTS 模板交给它会产生
 * "…&TILECOL={x}&LAYER=vec&tk=KEY18/219527/107112" 这类非法 URL（服务端返回 400/418，
 * 日志表现为 "Problem downloading MapTile … Bad Request"）。
 * 因此这里改用自定义 [OnlineTileSourceBase] 子类自行替换占位符。
 *
 * 坐标系说明：天地图使用 CGCS2000 国家大地坐标系，与 WGS-84 差异在米级以下，
 * 与 osmdroid 默认 OSM 坐标系可直接对接，无需 GCJ-02 偏移（比高德/腾讯省事）。
 *
 * 申请地址：https://console.tianditu.gov.cn/
 * key 未配置或无效时，SbMapOsmView 会自动回退到 ArcGIS 卫星底图（WGS-84，无需 key）。
 */
object TianDiTuTileSource {

    /** 天地图瓦片服务器（t0~t7 负载均衡） */
    private val BASE_URLS = arrayOf(
        "https://t0.tianditu.gov.cn/vec_w/wmts",
        "https://t1.tianditu.gov.cn/vec_w/wmts",
        "https://t2.tianditu.gov.cn/vec_w/wmts",
        "https://t3.tianditu.gov.cn/vec_w/wmts",
        "https://t4.tianditu.gov.cn/vec_w/wmts",
        "https://t5.tianditu.gov.cn/vec_w/wmts",
        "https://t6.tianditu.gov.cn/vec_w/wmts",
        "https://t7.tianditu.gov.cn/vec_w/wmts"
    )

    /** WMTS 通用查询参数（由 [TemplateTileSource] 替换 {z}/{y}/{x}） */
    private const val WMTS_QUERY =
        "?SERVICE=WMTS&REQUEST=GetTile&VERSION=1.0.0&STYLE=default&TILEMATRIXSET=w&FORMAT=tiles" +
            "&TILEMATRIX={z}&TILEROW={y}&TILECOL={x}"

    /** 天地图 WMTS 缩放范围 */
    private const val MIN_ZOOM = 1
    private const val MAX_ZOOM = 18

    /** 把完整 WMTS URL 模板（含占位符）拼进 baseUrl */
    private fun wmtsTileSource(
        name: String, layer: String, baseUrls: Array<String>, tk: String
    ): OnlineTileSourceBase {
        val urls = baseUrls.map { "$it$WMTS_QUERY&LAYER=$layer&tk=$tk" }.toTypedArray()
        return TemplateTileSource(name, MIN_ZOOM, MAX_ZOOM, urls)
    }

    /**
     * 支持 {x}/{y}/{z} 占位符的图源。
     *
     * osmdroid 的 [XYTileSource] 只会把 "/z/x/y" 追加到 baseUrl 之后，不做占位符替换，
     * 因此带 query 参数的 WMTS / ArcGIS 模板必须用本类，由 [getTileURLString] 自行替换。
     */
    private class TemplateTileSource(
        name: String, minZoom: Int, maxZoom: Int, urls: Array<String>
    ) : OnlineTileSourceBase(name, minZoom, maxZoom, 256, "", urls) {

        override fun getTileURLString(pMapTileIndex: Long): String =
            getBaseUrl()
                .replace("{z}", MapTileIndex.getZoom(pMapTileIndex).toString())
                .replace("{y}", MapTileIndex.getY(pMapTileIndex).toString())
                .replace("{x}", MapTileIndex.getX(pMapTileIndex).toString())
    }

    /**
     * 创建天地图矢量底图图源（vec_w）。
     *
     * @param tk 天地图 API key（控制台申请的 32 位 tk）
     */
    fun createVector(tk: String): OnlineTileSourceBase =
        wmtsTileSource("TianDiTu-Vec", "vec", BASE_URLS, tk)

    /**
     * 创建天地图卫星影像图源（img_w）。
     *
     * @param tk 天地图 API key
     */
    fun createSatellite(tk: String): OnlineTileSourceBase =
        wmtsTileSource(
            "TianDiTu-Img", "img",
            BASE_URLS.map { it.replace("/vec_w/wmts", "/img_w/wmts") }.toTypedArray(), tk
        )

    /**
     * 创建天地图矢量注记图源（cva_w，配合卫星图使用显示中文地名）。
     *
     * @param tk 天地图 API key
     */
    fun createAnnotation(tk: String): OnlineTileSourceBase =
        wmtsTileSource(
            "TianDiTu-Cva", "cva",
            BASE_URLS.map { it.replace("/vec_w/wmts", "/cva_w/wmts") }.toTypedArray(), tk
        )

    /**
     * ArcGIS World Imagery 卫星底图（WGS-84，无需 key）。
     *
     * 用于天地图 key 无效 / 设备无法访问 OSM 时的自动回退：
     * 坐标系与栅格地图（WGS-84）一致可直接叠加，国内可访问，Ros1 版也在用。
     */
    fun createArcGisSatellite(): OnlineTileSourceBase {
        val url = "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}"
        return TemplateTileSource("ArcGIS-Sat", MIN_ZOOM, MAX_ZOOM, arrayOf(url))
    }
}
