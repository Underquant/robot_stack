package com.subei.ros2grindmaster.utils

import android.content.Context
import com.subei.ros2grindmaster.config.Config
import org.json.JSONArray

/**
 * 自动页「上次作业区域选择」的本地记忆（从 AutoFragment 抽出）。
 *
 * 按地图名隔离：不同地图的选区坐标不通用。只负责 SharedPreferences 读写与
 * 多边形 JSON 编解码，不持有 Fragment/View，便于复用与单测。
 */
class AutoRegionStore(context: Context) {

    private val appContext = context.applicationContext

    /** 记住的框选区域；[name] 为已有分区名，手绘区域为 null */
    data class Saved(val points: List<List<Double>>, val name: String?)

    fun save(mapName: String?, whole: Boolean, points: List<List<Double>>?, name: String?) {
        val json = if (whole || points.isNullOrEmpty()) "" else JSONArray(points as Collection<*>).toString()
        prefs().edit()
            .putString(key(Config.KEY_LAST_REGION_MODE, mapName), if (whole) "whole" else "area")
            .putString(key(Config.KEY_LAST_REGION_NAME, mapName), name ?: "")
            .putString(key(Config.KEY_LAST_REGION_POINTS, mapName), json)
            .apply()
    }

    /** @return 记忆的框选区域；未记忆或记忆无效（不足 3 点）时返回 null（= 全图模式） */
    fun load(mapName: String?): Saved? {
        val p = prefs()
        if (p.getString(key(Config.KEY_LAST_REGION_MODE, mapName), "whole") != "area") return null
        val points = parsePoints(p.getString(key(Config.KEY_LAST_REGION_POINTS, mapName), ""))
        if (points.size < 3) return null
        val name = p.getString(key(Config.KEY_LAST_REGION_NAME, mapName), "").orEmpty().ifBlank { null }
        return Saved(points, name)
    }

    private fun prefs() = appContext.getSharedPreferences(Config.PREFS_NAME, Context.MODE_PRIVATE)

    private fun key(base: String, mapName: String?) = "$base:${mapName ?: ""}"

    private fun parsePoints(raw: String?): List<List<Double>> {
        if (raw.isNullOrBlank()) return emptyList()
        return runCatching {
            val arr = JSONArray(raw)
            (0 until arr.length()).mapNotNull { i ->
                val pair = arr.optJSONArray(i) ?: return@mapNotNull null
                if (pair.length() < 2) return@mapNotNull null
                listOf(pair.getDouble(0), pair.getDouble(1))
            }
        }.getOrDefault(emptyList())
    }
}
