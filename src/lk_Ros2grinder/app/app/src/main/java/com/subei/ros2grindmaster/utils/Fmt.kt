package com.subei.ros2grindmaster.utils

import java.util.Locale

/**
 * 数值 → 展示字符串统一格式化工具。
 *
 * 解决各页面反复内联 `String.format("%.1f V", ...)` 导致的重复与不一致：
 * - 统一小数位数与单位文案（电压/电流/温度/转速/速度/压力等）；
 * - 入参为 null 时统一返回 "--"，调用方无需再写 `?: "--"`；
 * - 固定使用 Locale.US，避免部分地区系统小数点显示为逗号导致 UI 异常。
 * - 版本号统一只展示 semver 主体（见 [version]）。
 */
object Fmt {

    private const val DASH = "--"

    /** 浮点模板：null → "--" */
    private fun f(pattern: String, v: Number?): String =
        v?.let { String.format(Locale.US, pattern, it.toDouble()) } ?: DASH

    /**
     * 通用 Locale.US 格式化 — 替代裸 `String.format(...)`，
     * 避免部分地区系统小数点显示为逗号导致 UI 异常。
     */
    fun fmt(pattern: String, vararg args: Any?): String =
        String.format(Locale.US, pattern, *args)

    /**
     * 距离智能展示（米）：
     * - null → "--"
     * - ≥1000m → "x.x km"
     * - ≥1m    → "x m"（整数）
     * - <1m    → "x.x m"
     */
    fun distanceMeters(meters: Number?): String {
        val m = meters?.toDouble() ?: return DASH
        return when {
            m >= 1000.0 -> String.format(Locale.US, "%.1f km", m / 1000.0)
            m >= 1.0 -> String.format(Locale.US, "%.0f m", m)
            else -> String.format(Locale.US, "%.1f m", m)
        }
    }

    // ───────────────────────────────────────────────
    // 带单位（含空格规范："24.5 V"，空档位显示 "--"）
    // ───────────────────────────────────────────────
    /** "%.1f V" — 电压 */
    fun volt(v: Number?): String = f("%.1f V", v)

    /** "%.1f A" — 电流 */
    fun amp(v: Number?): String = f("%.1f A", v)

    /** "%.1f Ah" — 电池容量 */
    fun ah(v: Number?): String = f("%.1f Ah", v)

    /** "%.1f °C" — 温度 */
    fun temp(v: Number?): String = f("%.1f °C", v)

    /** "%.1f / %.1f °C" — 低温 / 高温 组合 */
    fun tempPair(low: Number?, high: Number?): String =
        if (low == null || high == null) DASH
        else String.format(Locale.US, "%.1f / %.1f °C", low.toDouble(), high.toDouble())

    /** "%.1f°" — 角度（航向/转向） */
    fun degree(v: Number?): String = f("%.1f°", v)

    /** "%.0f°" — 角度（整数） */
    fun degree0(v: Number?): String = f("%.0f°", v)

    /** "%.3f m/s" — 线速度 */
    fun vel(v: Number?): String = f("%.3f m/s", v)

    /** "%.2f m/s" — 线速度（2 位） */
    fun vel2(v: Number?): String = f("%.2f m/s", v)

    /** "%.1f m" — 距离 */
    fun dist(v: Number?): String = f("%.1f m", v)

    /** "%.0f rpm" — 转速 */
    fun rpm(v: Number?): String = f("%.0f rpm", v)

    /** "%.0f N" — 压力/推力 */
    fun force(v: Number?): String = f("%.0f N", v)

    /** "%.0f min" — 持续时长 */
    fun minute(v: Number?): String = f("%.0f min", v)

    /** "%.1f Hz" — 频率 */
    fun hz(v: Number?): String = f("%.1f Hz", v)

    /** "%.1f kW" — 功率 */
    fun kw(v: Number?): String = f("%.1f kW", v)

    /** "%.2f m" — 坐标/距离（2 位） */
    fun dist2(v: Number?): String = f("%.2f m", v)

    /** "%.2f m²" — 面积 */
    fun area(v: Number?): String = f("%.2f m²", v)

    /** "%.1f m²" — 面积（1 位） */
    fun area1(v: Number?): String = f("%.1f m²", v)

    /** "%.0f%%" — 整数百分比 */
    fun percent0(v: Number?): String = f("%.0f%%", v)

    /** "%.1f%%" — 一位小数百分比 */
    fun percent1(v: Number?): String = f("%.1f%%", v)

    // ───────────────────────────────────────────────
    // 纯数值
    // ───────────────────────────────────────────────
    fun n0(v: Number?): String = f("%.0f", v)
    fun n1(v: Number?): String = f("%.1f", v)
    fun n2(v: Number?): String = f("%.2f", v)
    fun n3(v: Number?): String = f("%.3f", v)

    /** 紧凑刻度：≥100 直接取整（截断小数），否则保留 1 位小数 */
    fun axisLabel(v: Number): String {
        val d = v.toDouble()
        return if (d >= 100) d.toInt().toString() else String.format(Locale.US, "%.1f", d)
    }

    /** 时分秒 "HH:mm:ss"（uptime 等，入参为整段不补零前缀以外的部分） */
    fun hms(hours: Int, minutes: Int, seconds: Int): String =
        String.format(Locale.US, "%02d:%02d:%02d", hours, minutes, seconds)

    /** 坐标点 "(x, y)"，各保留 2 位小数 */
    fun point2(x: Number, y: Number): String = "(${n2(x)}, ${n2(y)})"

    /** 坐标点 "x, y"，各保留 1 位小数 */
    fun pair1(x: Number, y: Number): String = "${n1(x)}, ${n1(y)}"

    // ───────────────────────────────────────────────
    // 版本号
    // ───────────────────────────────────────────────
    /**
     * 版本号展示 — 只保留 semver 主体，去掉 `-grinder-s1` 这类构建后缀。
     *
     * 后端 `APP_VERSION` 形如 `2.0.159-grinder-s1`（后缀标识机型/板型），
     * 而平台按 semver 解析、认的版本就是 `2.0.159`，故 UI 统一按同一口径展示。
     * null / 空串 → ""，便于调用方 `ifEmpty { ... }` 兜底。
     */
    fun version(v: String?): String = v?.substringBefore('-')?.trim().orEmpty()

    // ───────────────────────────────────────────────
    // 机型
    // ───────────────────────────────────────────────
    /**
     * 机型展示 — 把 `robot_type` 转成中文头数（取值见车机 config/models/<robot_type>.yaml，可远程配置）。
     *
     * 未知机型原样返回，便于现场看出后端到底报了什么。
     */
    fun robotType(v: String?): String = when (v?.trim().orEmpty()) {
        "robot_grinder_1h" -> "单头"
        "robot_grinder_2h" -> "双头"
        "robot_grinder_3h" -> "三头"
        else -> v?.trim().orEmpty()
    }
}
