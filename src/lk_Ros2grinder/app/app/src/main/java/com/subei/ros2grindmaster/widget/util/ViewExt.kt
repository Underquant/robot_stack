package com.subei.ros2grindmaster.widget.util

import android.graphics.Rect
import android.view.TouchDelegate
import android.view.View
import androidx.core.view.doOnLayout

/**
 * View 通用扩展 — 收敛各页面反复出现的可见性三元表达式。
 */

/** 条件显示：true → VISIBLE，false → GONE（不占位） */
fun View.visibleIf(show: Boolean) {
    visibility = if (show) View.VISIBLE else View.GONE
}

/** 条件隐藏：true → INVISIBLE（保留占位），false → VISIBLE */
fun View.invisibleIf(hide: Boolean) {
    visibility = if (hide) View.INVISIBLE else View.VISIBLE
}

/** 隐藏且不占位（GONE） */
fun View.gone() {
    visibility = View.GONE
}

/**
 * 扩大控件点击热区（外观不变）。参数为各方向额外扩展的 dp 值。
 * 仅在父容器有富余空间时生效，不会超出父容器边界。
 * 注意：一个父容器只能持有一个 TouchDelegate，请勿对同一父容器下的多个子控件调用本函数。
 */
fun View.expandTouchTarget(startDp: Int = 0, topDp: Int = 0, endDp: Int = 0, bottomDp: Int = 0) {
    if (startDp == 0 && topDp == 0 && endDp == 0 && bottomDp == 0) return
    val parentView = parent as? View ?: return
    doOnLayout { view ->
        val rect = Rect()
        view.getHitRect(rect)
        val density = resources.displayMetrics.density
        // 扩展量用父容器剩余空间夹取，避免超出父容器边界
        val expandLeft = (startDp * density).toInt().coerceAtMost(rect.left).coerceAtLeast(0)
        val expandTop = (topDp * density).toInt().coerceAtMost(rect.top).coerceAtLeast(0)
        val expandRight =
            (endDp * density).toInt().coerceAtMost(parentView.width - rect.right).coerceAtLeast(0)
        val expandBottom =
            (bottomDp * density).toInt().coerceAtMost(parentView.height - rect.bottom).coerceAtLeast(0)
        rect.set(
            rect.left - expandLeft,
            rect.top - expandTop,
            rect.right + expandRight,
            rect.bottom + expandBottom
        )
        parentView.touchDelegate = TouchDelegate(rect, view)
    }
}
