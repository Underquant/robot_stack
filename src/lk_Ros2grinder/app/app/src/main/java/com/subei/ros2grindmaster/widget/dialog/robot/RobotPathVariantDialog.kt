package com.subei.ros2grindmaster.widget.dialog.robot

import android.content.Context
import android.graphics.Color
import android.graphics.drawable.GradientDrawable
import android.view.Gravity
import android.view.View
import android.view.ViewGroup
import android.widget.FrameLayout
import android.widget.LinearLayout
import android.widget.ScrollView
import android.widget.TextView
import com.subei.ros2grindmaster.widget.common.SbSwitchView
import com.subei.ros2grindmaster.widget.dialog.CommonDialog
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.util.dp
import com.subei.ros2grindmaster.widget.util.roundedRectDrawable

/**
 * 路径方案选择对话框（研磨机自动页）
 *
 * 自定义界面：24 个方案以 4 列卡片网格展示（弓字 8 + 螺旋 8 + 错位交错光栅 8），
 * 网格几何与选中态由 [VariantGridView] 提供（与地图页 [PathPlanDialog] 共用同一套实现）。
 * 底部含"贴边补扫"开关（主路径完成后沿边界补扫一圈，解决墙角漏磨）。
 * 宽度自适应（屏宽 72% 纯百分比，无固定上限），内容超高自动滚动，主题切换实时刷新配色。
 */
object RobotPathVariantDialog {

    private var selectedVariant: Int = 1
    private var selectedEdgeSweep: Boolean = false
    private var currentListener: ((Int, Boolean) -> Unit)? = null

    /**
     * @param current    当前路径方案编号（1~24）
     * @param edgeSweep  当前贴边补扫开关状态
     * @param onConfirm  确认回调，参数为（选中方案编号, 贴边补扫开关）
     */
    fun show(
        context: Context,
        current: Int,
        edgeSweep: Boolean = false,
        keepParent: Boolean = false,
        onConfirm: (Int, Boolean) -> Unit,
    ) {
        // 从作业设置进入时保留父框；其它入口继续用新选择框替换旧弹框。
        if (!keepParent && CommonDialog.isShowing) {
            CommonDialog.dismiss()
        }
        selectedVariant = current.coerceIn(1, 24)
        selectedEdgeSweep = edgeSweep
        currentListener = onConfirm

        val dm = context.resources.displayMetrics

        // ── 自适应宽度：纯百分比（屏宽 72%），不留固定上限，仅保留最小边距 ──
        val marginPx = context.dp(36)
        val widthPx = minOf((dm.widthPixels * 0.72f).toInt(), dm.widthPixels - marginPx)

        // ── 内容：24 方案网格（共用控件） ──
        val gridView = VariantGridView(context, widthPx, selectedVariant)
        val grid = gridView.view as LinearLayout

        // 贴边补扫开关行（辅助路径，可搭配任意主路径）
        val edgeDesc = TextView(context).apply {
            text = "贴边补扫（主路径完成后沿边界补扫，解决墙角漏磨）"
            textSize = 12f
            setTextColor(ThemeManager.currentColors.textPrimary)
        }
        val edgeSwitch = SbSwitchView(context).apply {
            isChecked = selectedEdgeSweep
            setOnCheckedChangeListener { checked -> selectedEdgeSweep = checked }
        }
        val edgeRow = LinearLayout(context).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
            setPadding(context.dp(12), context.dp(10), context.dp(12), context.dp(10))
            background = roundedRectDrawable(Color.TRANSPARENT, context.dp(10f))
        }

        // 主题色刷新（网格卡片 + 贴边开关行）
        fun applyTheme() {
            gridView.refreshTheme()
            val colors = ThemeManager.currentColors
            (edgeRow.background as GradientDrawable).setColor(colors.surfaceVariant)
            edgeSwitch.refreshTheme()
            edgeDesc.setTextColor(colors.textPrimary)
        }
        applyTheme()

        edgeRow.addView(edgeDesc, LinearLayout.LayoutParams(
            0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f
        ))
        edgeRow.addView(edgeSwitch, LinearLayout.LayoutParams(
            ViewGroup.LayoutParams.WRAP_CONTENT,
            ViewGroup.LayoutParams.WRAP_CONTENT
        ))
        grid.addView(edgeRow, LinearLayout.LayoutParams(
            LinearLayout.LayoutParams.MATCH_PARENT,
            LinearLayout.LayoutParams.WRAP_CONTENT
        ).apply { topMargin = context.dp(8) })

        // 内容区：ScrollView 包裹，超高时（小屏）可滚动，避免底部按钮被挤出屏幕。
        // ⚠️ CommonDialog.addView 会用 MATCH_PARENT × WRAP_CONTENT 覆盖传入 View 的 layoutParams，
        //    ScrollView 在 WRAP_CONTENT 下不滚动而是展开全部内容，会把底部确定按钮挤出屏幕。
        //    因此把固定高度直接设到 ScrollView 自身的 layoutParams 上，
        //    并用 maxHeight 限制（屏高 62%），保证按钮始终可见。
        val contentW = widthPx - context.dp(16) * 2
        val maxH = (dm.heightPixels * 0.62f).toInt()
        val scroll = ScrollView(context)
        scroll.addView(grid, ViewGroup.LayoutParams(
            ViewGroup.LayoutParams.MATCH_PARENT,
            ViewGroup.LayoutParams.WRAP_CONTENT
        ))
        scroll.measure(
            View.MeasureSpec.makeMeasureSpec(contentW, View.MeasureSpec.EXACTLY),
            View.MeasureSpec.makeMeasureSpec(0, View.MeasureSpec.UNSPECIFIED)
        )
        // 内容超高时给 ScrollView 设固定高度，触发其内部滚动而非撑开对话框
        val scrollH = if (scroll.measuredHeight > maxH) maxH else ViewGroup.LayoutParams.WRAP_CONTENT
        val scrollWrap = FrameLayout(context)
        // 高度设在 addView 的 layoutParams 上，避免被后续覆盖
        scrollWrap.addView(scroll, FrameLayout.LayoutParams(
            ViewGroup.LayoutParams.MATCH_PARENT, scrollH
        ))

        // 主题切换实时刷新（应用切主题不重建 Activity，需监听）
        val themeListener = { applyTheme() }
        ThemeManager.addChangeListener(themeListener)

        val shown = CommonDialog.show(context, keepPrevious = keepParent) {
            this.title = "选择路径方案"
            this.confirmText = "确定"
            this.confirmColor = ThemeManager.currentColors.accentCyan
            this.content = scrollWrap
            this.widthOverride = widthPx
            this.onConfirm = {
                // 先关闭选择框再启动下发：onDismiss 会清空 currentListener，
                // 且 loading 框不能覆盖在残留的选择框上。
                val listener = currentListener
                val variant = gridView.selectedVariant
                CommonDialog.dismiss()
                listener?.invoke(variant, selectedEdgeSweep)
            }
            this.onDismiss = {
                ThemeManager.removeChangeListener(themeListener)
                this@RobotPathVariantDialog.currentListener = null
            }
        }
        if (!shown) {
            ThemeManager.removeChangeListener(themeListener)
            currentListener = null
        }
    }
}
