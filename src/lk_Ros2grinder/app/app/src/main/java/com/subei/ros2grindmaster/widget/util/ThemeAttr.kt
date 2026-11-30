package com.subei.ros2grindmaster.widget.util

import android.content.Context
import android.graphics.Color

/**
 * 主题属性取色 — 从当前主题解析 ?attr/sb_* 颜色值。
 * 原实现散落在 BaseActivity / ControlFragment / RecordFragment 等页面。
 */

/** 解析主题属性颜色；属性未定义时返回 [defaultColor] */
fun Context.themeAttrColor(attrRes: Int, defaultColor: Int = Color.TRANSPARENT): Int {
    val a = theme.obtainStyledAttributes(intArrayOf(attrRes))
    val color = a.getColor(0, defaultColor)
    a.recycle()
    return color
}
