package com.subei.ros2grindmaster.widget.common

import android.content.Context
import android.graphics.Color
import android.graphics.drawable.GradientDrawable
import android.view.LayoutInflater
import android.view.View
import android.view.ViewGroup
import android.widget.LinearLayout
import android.widget.TextView
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.widget.dialog.CommonDialog
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.sbMapCommon.model.MarkerIconStylePref
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMarkerIconStyle
import com.subei.ros2grindmaster.widget.util.dp

/**
 * 站点标点样式选择框（“通用设置 → 站点标点样式”）。
 *
 * 弹出带实时预览的两列网格，点击某项立即切换（渲染线程即时生效），
 * 可来回对比后由右上角 ✕ / 点外部关闭。
 */
object SbMarkerIconPicker {

    /** 刷新「当前样式」行内小预览与名称 */
    fun bindRow(preview: SbMarkerIconPreviewView, name: TextView) {
        val style = MarkerIconStylePref.current
        preview.style = style
        preview.accentColor = ThemeManager.currentColors.accentColor
        name.text = style.label
    }

    /** @param onPicked 切换后的回调，供调用方刷新自己的预览行 */
    fun show(context: Context, onPicked: () -> Unit = {}) {
        val styles = SbMarkerIconStyle.entries
        val colors = ThemeManager.currentColors
        val accent = colors.accentColor
        var activeStyle = MarkerIconStylePref.current
        val items = mutableListOf<Pair<View, SbMarkerIconStyle>>()

        fun itemBg(isActive: Boolean): GradientDrawable = GradientDrawable().apply {
            shape = GradientDrawable.RECTANGLE
            cornerRadius = context.dp(10).toFloat()
            if (isActive) {
                setColor(Color.argb(36, Color.red(accent), Color.green(accent), Color.blue(accent)))
                setStroke(context.dp(2), accent)
            } else {
                setColor(colors.surfaceVariant)
                setStroke(context.dp(1), colors.outline)
            }
        }

        fun refreshItems() {
            items.forEach { (root, s) -> root.background = itemBg(s == activeStyle) }
        }

        val pickerContent = LinearLayout(context).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(context.dp(4), 0, context.dp(4), 0)
        }

        styles.chunked(2).forEach { rowStyles ->
            pickerContent.addView(LinearLayout(context).apply {
                orientation = LinearLayout.HORIZONTAL
                layoutParams = LinearLayout.LayoutParams(
                    ViewGroup.LayoutParams.MATCH_PARENT,
                    ViewGroup.LayoutParams.WRAP_CONTENT
                )
                rowStyles.forEach { style ->
                    val cell = LayoutInflater.from(context)
                        .inflate(R.layout.item_marker_icon_pick, this, false)
                    val preview = cell.findViewById<SbMarkerIconPreviewView>(R.id.markerItemPreview)
                    cell.findViewById<TextView>(R.id.markerItemName).text = style.label
                    preview.style = style
                    preview.accentColor = accent
                    cell.layoutParams = LinearLayout.LayoutParams(
                        0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f
                    ).apply {
                        setMargins(context.dp(4), context.dp(4), context.dp(4), context.dp(4))
                    }
                    cell.setOnClickListener {
                        if (style != MarkerIconStylePref.current) {
                            MarkerIconStylePref.set(style)
                            activeStyle = style
                            refreshItems()
                            onPicked()
                        }
                    }
                    items.add(cell to style)
                    addView(cell)
                }
            })
        }
        refreshItems()

        CommonDialog.show(context) {
            title = "站点标点样式"
            subtitle = "点击预览切换，打开地图界面即可看到新样式"
            content = pickerContent
            showClose = true
            // 两列图标预览需要较宽对话框（默认 45% 屏宽在竖屏手机上偏窄）
            widthOverride = context.dp(340)
                .coerceAtMost(context.resources.displayMetrics.widthPixels - context.dp(20))
        }
    }
}
