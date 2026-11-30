package com.subei.ros2grindmaster.widget.sbMapCommon.utils

import android.graphics.Bitmap
import android.graphics.Color
import android.view.MotionEvent
import android.view.View
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.manager.mapThemeColors
import com.subei.ros2grindmaster.widget.sbMapCommon.model.TEMP_AREA_EDGE_MARKER_ID_PREFIX
import com.subei.ros2grindmaster.widget.sbMapCommon.model.TEMP_AREA_MARKER_ID_PREFIX
import com.subei.ros2grindmaster.widget.sbMapCommon.model.TEMP_AREA_HEIGHT_HANDLE_ID
import com.subei.ros2grindmaster.widget.sbMapCommon.model.TEMP_AREA_MOVE_HANDLE_ID
import com.subei.ros2grindmaster.widget.sbMapCommon.model.TEMP_AREA_ROTATE_HANDLE_ID
import com.subei.ros2grindmaster.widget.sbMapCommon.model.TEMP_AREA_WIDTH_HANDLE_ID

/**
 * 区域相关工具（颜色/类型归一化/点解析/点在多边形内判定）。
 * 共享组件：地图引擎容器与渲染器均引用此实现。
 */
object MapAreaUtils {

    /**
     * 取区域绘制中的临时顶点标记，并按顶点序号排序。
     *
     * 拖动顶点时采用「删除该顶点标记 + 重新添加」，宿主标记列表顺序会变，
     * 直接按列表顺序连多边形会出现顶点乱序，因此渲染前必须先按序号排序。
     *
     * 泛型参数以同时适配模型层 SbMapMarker 与渲染层 SbMarker（两者都有 id）。
     */
    fun <T> tempAreaMarkersOrdered(markers: List<T>, idOf: (T) -> String): List<T> =
        markers.filter { idOf(it).startsWith(TEMP_AREA_MARKER_ID_PREFIX) }
            .sortedBy { idOf(it).removePrefix(TEMP_AREA_MARKER_ID_PREFIX).toIntOrNull() ?: Int.MAX_VALUE }

    /**
     * 是否为区域编辑期临时标记（顶点标记 + 边中点标记 + 整体移动/旋转/宽高手柄）。
     * 编辑结束/重建时据此清理，不影响业务标记点。
     */
    fun isTempAreaMarkerId(id: String): Boolean =
        id.startsWith(TEMP_AREA_MARKER_ID_PREFIX) ||
            id.startsWith(TEMP_AREA_EDGE_MARKER_ID_PREFIX) ||
            id == TEMP_AREA_MOVE_HANDLE_ID ||
            id == TEMP_AREA_ROTATE_HANDLE_ID ||
            id == TEMP_AREA_WIDTH_HANDLE_ID ||
            id == TEMP_AREA_HEIGHT_HANDLE_ID

    /**
     * 语义色跟随主题明暗调整：深色皮肤提亮（提升亮度/饱和度），
     * 浅色皮肤压暗，保证区域描边在两种背景下都有足够对比度。
     * 以 HSL 亮度 ±14% 为基准，避免 RGB 乘法的过曝/欠曝。
     */
    fun adjustSemanticColorForTheme(color: Int): Int {
        val delta = if (ThemeManager.isDarkMode) 0.14f else -0.14f
        val hsv = FloatArray(3)
        Color.colorToHSV(color, hsv)
        // 浅色模式下暗色区域（如蓝色）提饱和，深色模式压暗高亮色防刺眼
        hsv[1] = (hsv[1] + (if (delta > 0) 0.06f else -0.06f)).coerceIn(0f, 1f)
        hsv[2] = (hsv[2] + delta).coerceIn(0f, 1f)
        return Color.HSVToColor(hsv)
    }

    /** 同 [adjustSemanticColorForTheme]，同时应用透明度。 */
    fun adjustSemanticColorForTheme(color: Int, alpha: Int): Int {
        val adjusted = adjustSemanticColorForTheme(color)
        return Color.argb(alpha, Color.red(adjusted), Color.green(adjusted), Color.blue(adjusted))
    }

    /**
     * 把 SLAM 地图缩略图按当前主题重新着色，让静态缩略图配色也跟随主题。
     *
     * 后端 thumb.png 为 3 色调色板索引图：空闲≈近白 RGB(240)、未知≈中灰 RGB(160)、
     * 障碍≈深灰 RGB(40)。按亮度分类映射到当前主题的 mapFree/mapUnknown/mapOccupied。
     *
     * @param src 原始缩略图（不被修改）
     */
    fun recolorThumbForTheme(src: Bitmap): Bitmap {
        val w = src.width
        val h = src.height
        val out = Bitmap.createBitmap(w, h, Bitmap.Config.ARGB_8888)
        val px = IntArray(w * h)
        src.getPixels(px, 0, w, 0, 0, w, h)
        // 与主地图统一（仅两色，跟随深浅主题）：直接复用 mapThemeColors()，
        // 避免与主地图的两色常量各写一份导致不一致。
        val mapColors = mapThemeColors()
        val bg = mapColors.bg
        val occ = mapColors.occupied
        for (i in px.indices) {
            val lum = (Color.red(px[i]) * 299 + Color.green(px[i]) * 587 + Color.blue(px[i]) * 114) / 1000
            px[i] = if (lum < 90) occ else bg
        }
        out.setPixels(px, 0, w, 0, 0, w, h)
        return out
    }

    // 基础语义色（跟随主题明暗微调，保持色系一致）
    private val areaColorMap = mapOf(
        "FORBIDDEN" to intArrayOf(Color.rgb(239, 68, 68), Color.argb(80, 239, 68, 68)),
        "WORKING" to intArrayOf(Color.rgb(6, 182, 212), Color.argb(80, 6, 182, 212)),
        "CHARGING" to intArrayOf(Color.rgb(34, 197, 94), Color.argb(80, 34, 197, 94)),
        "PARKING" to intArrayOf(Color.rgb(251, 146, 60), Color.argb(80, 251, 146, 60)),
        "CUSTOM" to intArrayOf(Color.rgb(100, 200, 255), Color.argb(60, 100, 200, 255))
    )

    fun getAreaColors(type: String): IntArray {
        val base = areaColorMap[type.uppercase()] ?: areaColorMap["CUSTOM"]!!
        // 基础语义色（存储层不随主题变化；主题明暗调整在推送渲染器时统一处理）
        return intArrayOf(base[0], base[1])
    }

    fun normalizeAreaType(typeRaw: Any?): String {
        return when (typeRaw) {
            is Number -> listOf("CUSTOM", "FORBIDDEN", "WORKING", "CHARGING", "PARKING")
                .getOrNull(typeRaw.toInt().coerceIn(0, 4)) ?: "CUSTOM"
            is String -> typeRaw.uppercase()
            else -> "CUSTOM"
        }
    }

    fun getAreaTypeLabel(type: String): String {
        return when (type.uppercase()) {
            "FORBIDDEN" -> "禁区"
            "WORKING" -> "工作区"
            "CHARGING" -> "充电区"
            "PARKING" -> "停车区"
            else -> "自定义"
        }
    }

    fun parseAreaPoints(pointsRaw: List<*>?): List<Pair<Double, Double>> {
        if (pointsRaw == null) return emptyList()
        return pointsRaw.mapNotNull { p ->
            val pl = p as? List<*>
            val px = (pl?.get(0) as? Number)?.toDouble()
            val py = (pl?.get(1) as? Number)?.toDouble()
            if (px != null && py != null) Pair(px, py) else null
        }
    }

    /**
     * 多边形面积（鞋带公式取绝对值，单位与输入坐标一致；地图坐标为米则结果为 m²）。
     * 顶点数 < 3 视为无效，返回 0。
     */
    fun polygonArea(points: List<Pair<Double, Double>>): Double {
        if (points.size < 3) return 0.0
        var sum = 0.0
        for (i in points.indices) {
            val (x1, y1) = points[i]
            val (x2, y2) = points[(i + 1) % points.size]
            sum += x1 * y2 - x2 * y1
        }
        return kotlin.math.abs(sum) / 2.0
    }

    /** 后端原始点列表（[[x,y],...]）的多边形面积，解析失败按 0 处理 */
    fun polygonAreaOf(pointsRaw: List<*>?): Double = polygonArea(parseAreaPoints(pointsRaw))

    fun pointInPolygon(x: Double, y: Double, polygon: List<Pair<Double, Double>>): Boolean {
        var inside = false
        val n = polygon.size
        var j = n - 1
        for (i in 0 until n) {
            val xi = polygon[i].first
            val yi = polygon[i].second
            val xj = polygon[j].first
            val yj = polygon[j].second
            if ((yi > y) != (yj > y) && x < (xj - xi) * (y - yi) / (yj - yi) + xi) {
                inside = !inside
            }
            j = i
        }
        return inside
    }

    /**
     * 两个多边形是否有重叠（用于筛「作业区域内的禁区」）。
     *
     * 判据按代价从低到高：任一顶点落在对方内部 → 相交；否则任两条边相交 → 相交。
     * 「一个完全包住另一个」「部分交叠」「只有边穿过、顶点都在外面」三种情形都能覆盖。
     * 只给布尔结果，不做精确裁剪。
     */
    fun polygonsOverlap(a: List<Pair<Double, Double>>, b: List<Pair<Double, Double>>): Boolean {
        if (a.size < 3 || b.size < 3) return false
        if (a.any { pointInPolygon(it.first, it.second, b) }) return true
        if (b.any { pointInPolygon(it.first, it.second, a) }) return true
        for (i in a.indices) {
            val a1 = a[i]
            val a2 = a[(i + 1) % a.size]
            for (j in b.indices) {
                if (segmentsCross(a1, a2, b[j], b[(j + 1) % b.size])) return true
            }
        }
        return false
    }

    /** 线段 p1p2 与 p3p4 是否相交（含共线重叠与端点相接） */
    private fun segmentsCross(
        p1: Pair<Double, Double>, p2: Pair<Double, Double>,
        p3: Pair<Double, Double>, p4: Pair<Double, Double>
    ): Boolean {
        val d1 = cross(p3, p4, p1)
        val d2 = cross(p3, p4, p2)
        val d3 = cross(p1, p2, p3)
        val d4 = cross(p1, p2, p4)
        // 两条线段把彼此端点分在两侧 ⇒ 真交叉
        if (((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) &&
            ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0))
        ) {
            return true
        }
        // 共线情形：端点落在另一条线段上（用 eps 容忍浮点误差）
        val eps = 1e-9
        return (kotlin.math.abs(d1) < eps && onSegment(p3, p4, p1)) ||
            (kotlin.math.abs(d2) < eps && onSegment(p3, p4, p2)) ||
            (kotlin.math.abs(d3) < eps && onSegment(p1, p2, p3)) ||
            (kotlin.math.abs(d4) < eps && onSegment(p1, p2, p4))
    }

    /** p 是否落在线段 ab 的包围盒内（调用前已判定 p 与 ab 共线） */
    private fun onSegment(
        a: Pair<Double, Double>, b: Pair<Double, Double>, p: Pair<Double, Double>
    ): Boolean {
        val eps = 1e-9
        return p.first >= minOf(a.first, b.first) - eps && p.first <= maxOf(a.first, b.first) + eps &&
            p.second >= minOf(a.second, b.second) - eps && p.second <= maxOf(a.second, b.second) + eps
    }

    /** 叉积 (b-a)×(c-a)，符号即 c 在 ab 的哪一侧 */
    private fun cross(
        a: Pair<Double, Double>, b: Pair<Double, Double>, c: Pair<Double, Double>
    ): Double = (b.first - a.first) * (c.second - a.second) -
        (b.second - a.second) * (c.first - a.first)

    fun findAreaAtPoint(
        x: Double, y: Double,
        areas: List<Map<String, Any>>
    ): Map<String, Any>? {
        return areas.firstOrNull { area ->
            val pts = area["points"] as? List<*> ?: return@firstOrNull false
            val floatPts = parseAreaPoints(pts)
            pointInPolygon(x, y, floatPts)
        }
    }
}

// ==================== UI 交互辅助（顶层扩展函数） ====================

/**
 * 为按钮添加按压缩放动画效果（不拦截点击事件）。
 * 用法：`btnZoomIn.applyPressScale()`
 */
fun View.applyPressScale() {
    setOnTouchListener { v, event ->
        when (event.actionMasked) {
            MotionEvent.ACTION_DOWN -> {
                v.animate().scaleX(0.88f).scaleY(0.88f)
                    .setDuration(80).withLayer().start()
                false
            }
            MotionEvent.ACTION_UP, MotionEvent.ACTION_CANCEL -> {
                v.animate().scaleX(1f).scaleY(1f)
                    .setDuration(120).withLayer().start()
                false
            }
            else -> false
        }
    }
}