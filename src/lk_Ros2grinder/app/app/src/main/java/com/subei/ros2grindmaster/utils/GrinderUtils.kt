package com.subei.ros2grindmaster.utils

import com.subei.ros2grindmaster.config.Config
import com.subei.ros2grindmaster.data.model.NdtConfidenceData
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import kotlin.math.abs
import kotlin.math.hypot

/**
 * 研磨机业务工具函数：
 * 1. NDT Lightning 置信度转换 (raw_score → percent / level)
 * 2. 8 种路径方案的文字描述
 */
object GrinderUtils {

    // ───────────────────────────────────────────────
    // NDT Lightning 置信度
    // ───────────────────────────────────────────────

    /**
     * 原始分 → 0-100 置信度百分比
     *
     * 对齐后端 lightning_ndt_bridge.py 约定：
     * - rawScore < 1.6 → 不可启动导航（置信度低）
     * - rawScore 1.6 ~ 2.0 → 可启动导航区间 (60% ~ 85%)
     * - rawScore 2.0+  → 高置信 (85% ~ 100%)
     * - rawScore 0.5  → 20% 等最低档
     */
    fun calcConfidencePercent(rawScore: Float): Int {
        if (rawScore <= 0f) return 0
        if (rawScore >= 3.0f) return 100
        val minInitRaw = 0.4f
        val startNav = Config.Grinder.NDT_RAW_START_NAV  // 1.6
        val good = 2.0f
        val pct = when {
            rawScore < startNav -> {
                // 0.4→20%  1.6→60%
                val t = (rawScore - minInitRaw) / (startNav - minInitRaw)
                20f + 40f * t.coerceIn(0f, 1f)
            }
            rawScore < good -> {
                // 1.6→60%  2.0→85%
                val t = (rawScore - startNav) / (good - startNav)
                60f + 25f * t.coerceIn(0f, 1f)
            }
            else -> {
                // 2.0→85%  3.0→100%
                val t = (rawScore - good) / 1.0f
                85f + 15f * t.coerceIn(0f, 1f)
            }
        }
        return pct.toInt().coerceIn(0, 100)
    }

    /**
     * 返回（等级文字, 文字颜色）
     */
    fun ndtLevel(pct: Int): Pair<String, Int> {
        // 颜色取全局主题语义色，切换皮肤时置信度标签同步变化
        val c = ThemeManager.currentColors
        return when {
            pct >= 85 -> "高置信度" to c.success
            pct >= 60 -> "可导航" to c.info
            pct >= 30 -> "一般" to c.warning
            pct >= 15 -> "较低" to c.warning
            else -> "丢失" to c.error
        }
    }

    /** NDT 置信度统一展示数据：百分比 / 等级文字 / 颜色 */
    data class NdtDisplay(val percent: Int, val level: String, val color: Int)

    /**
     * 有效置信度百分比；数据缺失或无可信分时返回 null（调用方显示"待定位"）。
     * 优先取后端已给的 confidence_percent，否则由 raw_score 折算。
     */
    fun confidencePercent(conf: NdtConfidenceData?): Int? {
        if (conf == null) return null
        if (conf.confidencePercent > 0) return conf.confidencePercent
        return calcConfidencePercent(conf.rawScore).takeIf { it > 0 }
    }

    /**
     * 统一的 NDT 置信度展示计算（顶栏 / 系统页共用）：
     * 无有效数据返回 null → 调用方显示"待定位"。
     */
    fun ndtDisplay(conf: NdtConfidenceData?): NdtDisplay? {
        val pct = confidencePercent(conf) ?: return null
        val (level, color) = ndtLevel(pct)
        return NdtDisplay(pct, level, color)
    }

    // ───────────────────────────────────────────────
    // 24 种路径方案（对齐后端 grinder_utils.py _VARIANT_NAMES）
    // 前端方案编号 1~24 ↔ 后端 variant 0~23：
    //   1~7   → 1~7；8 → 0（左下横）；9~16 → 8~15（螺旋）
    //   17~24 → 16~23（错位交错光栅，N-1）
    // ───────────────────────────────────────────────

    private val VARIANT_DESC = mapOf(
        1 to "右下起点·横向扫描", 2 to "右上起点·横向扫描",
        3 to "左上起点·横向扫描", 4 to "左下起点·纵向扫描",
        5 to "右下起点·纵向扫描", 6 to "右上起点·纵向扫描",
        7 to "左上起点·纵向扫描", 8 to "左下起点·横向扫描",
        9 to "左下起点·外圈→内圈", 10 to "右下起点·外圈→内圈",
        11 to "右上起点·外圈→内圈", 12 to "左上起点·外圈→内圈",
        13 to "左下终点·内圈→外圈", 14 to "右下终点·内圈→外圈",
        15 to "右上终点·内圈→外圈", 16 to "左上终点·内圈→外圈",
        17 to "左下起点·错位光栅横向", 18 to "右下起点·错位光栅横向",
        19 to "右上起点·错位光栅横向", 20 to "左上起点·错位光栅横向",
        21 to "左下起点·错位光栅纵向", 22 to "右下起点·错位光栅纵向",
        23 to "右上起点·错位光栅纵向", 24 to "左上起点·错位光栅纵向",
    )

    fun describePathVariant(variant: Int): String =
        VARIANT_DESC[variant] ?: ""

    /** 前端方案编号(1~24) → 后端 variant(0~23) */
    fun variantToBackend(n: Int): Int = when {
        n in 1..7 -> n
        n == 8 -> 0
        n in 9..24 -> n - 1
        else -> 1
    }

    /** 后端 variant(0~23) → 前端方案编号(1~24) */
    fun variantFromBackend(v: Int): Int = when {
        v in 1..7 -> v
        v == 0 -> 8
        v in 8..23 -> v + 1
        else -> 1
    }

    // ───────────────────────────────────────────────
    // 作业路径点解析
    // ───────────────────────────────────────────────

    /**
     * 过滤后端 segment_planner 推送的 null 分段哨兵，提取有效坐标对 (x, y)。
     * 展示层应展示纯几何规划的完整折线——是否绕障是执行时的事，不该在显示层断开。
     */
    fun extractPathPoints(pts: List<List<Double>?>?): List<Pair<Double, Double>> =
        pts?.mapNotNull { p -> if (p != null && p.size >= 2) p[0] to p[1] else null } ?: emptyList()

    /**
     * 从 set-variant 响应里解析 full_path_pts（Gson 解析为 LinkedTreeMap 嵌套 List）。
     *
     * 返回值保留后端插在段间的 null 哨兵（规划时路径被障碍截断会裁成多段），位置信息不丢；
     * 但绘制层不按它分段：调用方（如 MapManagerFragment.syncNavPath）都是先过
     * [extractPathPoints] 把 null 滤掉、把各段连成一条连续折线 —— 展示层只画纯几何规划的
     * 完整路径，是否绕障是执行时的事（见 extractPathPoints 注释）。
     */
    @Suppress("UNCHECKED_CAST")
    fun parseFullPathPts(data: Any?): List<List<Double>?>? {
        val map = data as? Map<*, *> ?: return null
        val pts = map["full_path_pts"] as? List<*> ?: return null
        return pts.map { pt ->
            if (pt == null) {
                null  // 段边界哨兵
            } else {
                val p = pt as? List<*> ?: return@map null
                if (p.size < 2) return@map null
                val x = (p[0] as? Number)?.toDouble()
                val y = (p[1] as? Number)?.toDouble()
                if (x != null && y != null) listOf(x, y) else null
            }
        }.takeIf { it.isNotEmpty() }
    }

    /**
     * Douglas-Peucker 简化：取出折线的真拐点（含首尾），供地图上的拐点圆点标记使用。
     *
     * 放在这里而不是各自的渲染器里：GL 与 Canvas 两套 OverlayRenderer 画的是同一条路径，
     * 拐点口径必须一致，否则同一份路径在两种引擎下珠子的位置/数量会不同。
     *
     * App 收到的 /full_path 是后端按段内线性插值密化的折线（步长 = path_point_density =
     * 0.1m，坐标取整到 1cm、上限 2000 点）。段内点严格共线、取整只带来 ≤0.7cm 垂距抖动。
     *
     * 容差不能取地图分辨率 0.05m：绕行"斜移"折角的最小抬升量就是栅格一步 = 5cm
     * （禁区膨胀掩码把覆盖行顶掉一格，路径只能上/下让一格再回来），垂距恰好 0.05m，
     * `bestD > eps` 不成立 ⟹ 整个绕行凸起被简化成一条直线、拐点不显示，现场表现为
     * "图上明明有绕行凸起、却没有圆点"。取 0.02m：仍远大于取整抖动，又能保住单格绕行。
     *
     * @param eps    垂距容差（m），见上
     * @param minGap 相邻拐点最小间距（m），只做抽稀不做合并，见 [thinByGap]
     */
    fun pathCorners(
        path: List<Pair<Double, Double>>,
        eps: Double = 0.02,
        minGap: Double = MIN_CORNER_GAP_M,
    ): List<Pair<Double, Double>> {
        if (path.size < 3) return path
        val keep = BooleanArray(path.size)
        keep[0] = true
        keep[path.size - 1] = true
        val stack = ArrayDeque<IntArray>()
        stack.addLast(intArrayOf(0, path.size - 1))
        while (stack.isNotEmpty()) {
            val seg = stack.removeLast()
            val a = seg[0]
            val b = seg[1]
            if (b <= a + 1) continue
            val ax = path[a].first
            val ay = path[a].second
            val dx = path[b].first - ax
            val dy = path[b].second - ay
            val len = hypot(dx, dy)
            var bestD = -1.0
            var bestI = -1
            for (i in a + 1 until b) {
                val px = path[i].first - ax
                val py = path[i].second - ay
                // 点到弦的垂距；弦长为 0（重合点）时退化为到端点的距离
                val d = if (len < 1e-9) hypot(px, py) else abs(dx * py - dy * px) / len
                if (d > bestD) {
                    bestD = d
                    bestI = i
                }
            }
            if (bestD > eps) {
                keep[bestI] = true
                stack.addLast(intArrayOf(a, bestI))
                stack.addLast(intArrayOf(bestI, b))
            }
        }
        val out = ArrayList<Pair<Double, Double>>()
        for (i in path.indices) if (keep[i]) out.add(path[i])
        return thinByGap(out, minGap)
    }

    /** 相邻拐点最小间距（m）：贴边 A* 的栅格台阶间距 = 1 格 = 0.05m，不抽稀会画成一串密点 */
    private const val MIN_CORNER_GAP_M = 0.15

    /**
     * 拐点抽稀：链式保留间距 ≥ minGap 的点，首尾必留（不合并、不改位置）。
     *
     * RDP 只管"离弦够不够远"，不管拐点疏密：A* 贴障碍爬行时每过一格就拐一次（间距 =
     * 栅格 0.05m），eps=0.02 会把这些台阶全部留下、画成一串密珠。弓字形行末拐角间距 =
     * 行距、绕行"上-移-回"折点间距通常也在 0.2m 以上，都远大于 0.15m，不受影响。
     *
     * 用"上一个保留点"而不是"上一个原始点"作参照 ⟹ 一长串密集台阶被抽成间距均匀的
     * 稀疏点，而不是整串塌成一个点（后者会丢掉绕行走到哪儿的视觉信息）。
     */
    private fun thinByGap(
        corners: List<Pair<Double, Double>>,
        minGap: Double,
    ): List<Pair<Double, Double>> {
        if (corners.size < 3 || minGap <= 0.0) return corners
        val out = ArrayList<Pair<Double, Double>>(corners.size)
        out.add(corners.first())
        for (i in 1 until corners.size - 1) {
            val p = corners[i]
            val last = out[out.size - 1]
            if (hypot(p.first - last.first, p.second - last.second) >= minGap) out.add(p)
        }
        out.add(corners.last())
        return out
    }

    // ───────────────────────────────────────────────
    // 段进度解析，兼容后端三种格式：
    //   "2/5"              → (2,5,40)
    //   "2/5:42%"          → (2,5,42)
    //   "3/12 已完成 25%"  → (3,12,25)
    //   "42%"              → (0,0,42)
    // ───────────────────────────────────────────────

    data class SegmentInfo(val current: Int = 0, val total: Int = 0, val percent: Int = 0)

    fun parseSegmentProgress(raw: String?): SegmentInfo {
        if (raw.isNullOrBlank()) return SegmentInfo()
        val slashIdx = raw.indexOf('/')
        val cur: Int
        val total: Int
        if (slashIdx > 0) {
            cur = raw.substring(0, slashIdx).trim().toIntOrNull() ?: 0
            // 分母取紧跟 '/' 后的连续数字（忽略后面的中文/百分号等）
            val afterSlash = raw.substring(slashIdx + 1)
            total = Regex("""^\s*(\d+)""").find(afterSlash)
                ?.groupValues?.get(1)?.toIntOrNull() ?: 0
        } else {
            cur = 0
            total = 0
        }
        // 百分比：优先取 "NN%"；其次取 ":" 后内容；最后按 已/总 折算
        val pctFromStr = Regex("""(\d+)\s*%""").find(raw)?.groupValues?.get(1)?.toIntOrNull()
        val pct = pctFromStr
            ?: if (total > 0) cur * 100 / total else raw.trim().trimEnd('%').toIntOrNull() ?: 0
        return SegmentInfo(cur, total, pct.coerceIn(0, 100))
    }
}
