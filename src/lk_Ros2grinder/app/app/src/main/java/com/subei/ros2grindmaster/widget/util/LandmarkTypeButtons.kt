package com.subei.ros2grindmaster.widget.util

import android.app.Activity
import android.widget.TextView
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.widget.dialog.common.resolveThemeColor

/** 地标类型码 → 主题色属性（码位与 SbMapTypes 的 1/2/4/3 一致） */
private val LANDMARK_TYPE_TINT_ATTR = mapOf(
    1 to R.attr.sb_accent_orange,
    2 to R.attr.sb_accent_green,
    4 to R.attr.sb_accent_red,
    3 to R.attr.sb_accent_cyan,
)

/**
 * 绑定布局内 4 个地标类型按钮（充电桩 / 取货点 / 卸货点 / 路点），并选中 [initialType]。
 *
 * 「添加标点」与「编辑标点」两个页面原先各写了一份逐行相同的实现（colorMap、typeButtons
 * 列表、updateSelection 闭包全同，布局里的 4 个 ID 也各自定义了一遍），唯一差别只是初始
 * 选中项：添加页固定选「路点」，编辑页按已有标点类型反查。收敛到 [initialType] 一个参数
 * 即可覆盖两者（路点码位是 3，而它在按钮列表里正好也是第 4 个，故两种写法等价）。
 *
 * [initialType] 不在 4 个类型码里时退回第一项（充电桩），与原编辑页
 * `indexOfFirst { ... }.coerceAtLeast(0)` 的行为一致。
 *
 * 选中项变化通过 [onSelected] 回调给出类型码（首次绑定也会回调一次），调用方据此维护自己
 * 的 selectedType 字段 —— 这里不持有该状态。
 */
fun Activity.setupLandmarkTypeButtons(initialType: Int, onSelected: (Int) -> Unit) {
    val views = listOf(
        findViewById<TextView>(R.id.btnTypeCharger) to 1,
        findViewById<TextView>(R.id.btnTypePickup) to 2,
        findViewById<TextView>(R.id.btnTypeDropoff) to 4,
        findViewById<TextView>(R.id.btnTypeWaypoint) to 3,
    )
    val tints = LANDMARK_TYPE_TINT_ATTR.mapValues { (_, attr) -> resolveThemeColor(this, attr) }
    val radius = dp(8f)
    val strokeW = dp(1.5f).toInt()

    fun updateSelection(selectedIndex: Int) {
        views.forEachIndexed { index, (view, typeCode) ->
            val color = tints.getValue(typeCode)
            val isSelected = index == selectedIndex
            view.apply {
                background = chipRippleBackground(color, isSelected, radius, strokeW)
                setTextColor(if (isSelected) color.onColor() else color)
                alpha = if (isSelected) 1.0f else 0.75f
                setOnClickListener { updateSelection(index) }
            }
            if (isSelected) onSelected(typeCode)
        }
    }

    updateSelection(views.indexOfFirst { it.second == initialType }.coerceAtLeast(0))
}
