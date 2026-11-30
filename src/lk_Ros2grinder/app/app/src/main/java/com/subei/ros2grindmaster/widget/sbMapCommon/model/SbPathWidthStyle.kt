package com.subei.ros2grindmaster.widget.sbMapCommon.model

import android.content.Context
import com.subei.ros2grindmaster.config.Config

/** 作业路径线宽（屏幕像素）。所有 GL / Canvas 地图统一读取该内存值。 */
object PathWidthPref {
    const val MIN_PX = 1
    const val MAX_PX = 3
    const val DEFAULT_PX = 2

    @Volatile
    var widthPx: Int = DEFAULT_PX
        private set

    private var appContext: Context? = null

    fun initFromStore(context: Context) {
        appContext = context.applicationContext
        widthPx = context.getSharedPreferences(Config.PREFS_NAME, Context.MODE_PRIVATE)
            .getInt(Config.KEY_PATH_WIDTH_PX, DEFAULT_PX)
            .coerceIn(MIN_PX, MAX_PX)
    }

    fun setWidthPx(value: Float) {
        widthPx = value.toInt().coerceIn(MIN_PX, MAX_PX)
        appContext?.getSharedPreferences(Config.PREFS_NAME, Context.MODE_PRIVATE)
            ?.edit()?.putInt(Config.KEY_PATH_WIDTH_PX, widthPx)?.apply()
    }
}
