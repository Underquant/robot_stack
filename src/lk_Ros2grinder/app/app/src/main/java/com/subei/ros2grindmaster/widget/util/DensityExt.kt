package com.subei.ros2grindmaster.widget.util

import android.content.Context
import android.util.TypedValue
import android.view.View
import androidx.fragment.app.Fragment

/** dp → px（Int）：Context 场景（Activity 内可直接 this.dp(x)） */
fun Context.dp(value: Int): Int = (value * resources.displayMetrics.density).toInt()

/** dp → px（Float）：Context 场景 */
fun Context.dp(value: Float): Float = value * resources.displayMetrics.density

/** dp → px（Int）：自定义 View 内可直接 dp(x) */
fun View.dp(value: Int): Int = (value * resources.displayMetrics.density).toInt()

/** dp → px（Float）：自定义 View 内可直接 dp(x) */
fun View.dp(value: Float): Float = value * resources.displayMetrics.density

/** dp → px（Int）：Fragment 内可直接 dp(x) */
fun Fragment.dp(value: Int): Int = (value * resources.displayMetrics.density).toInt()

/** dp → px（Float）：Fragment 内可直接 dp(x) */
fun Fragment.dp(value: Float): Float = value * resources.displayMetrics.density

/**
 * sp → px（Float）：字号专用。
 *
 * Canvas 绘制文字时须用 sp 而非 dp——dp 只随屏幕密度缩放，不随系统字体大小变化，
 * 用户放大字体后自绘文字（图表、HUD、浮层）不会跟着变大。
 */
fun Context.sp(value: Float): Float =
    TypedValue.applyDimension(TypedValue.COMPLEX_UNIT_SP, value, resources.displayMetrics)

/** sp → px（Float）：自定义 View 内可直接 sp(x) */
fun View.sp(value: Float): Float =
    TypedValue.applyDimension(TypedValue.COMPLEX_UNIT_SP, value, resources.displayMetrics)

/** sp → px（Float）：Fragment 内可直接 sp(x) */
fun Fragment.sp(value: Float): Float =
    TypedValue.applyDimension(TypedValue.COMPLEX_UNIT_SP, value, resources.displayMetrics)
