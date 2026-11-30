package com.subei.ros2grindmaster.widget.dialog.robot

import android.content.Context
import android.graphics.Color
import android.graphics.Typeface
import android.graphics.drawable.GradientDrawable
import android.view.Gravity
import android.view.View
import android.view.ViewGroup
import android.widget.FrameLayout
import android.widget.LinearLayout
import android.widget.TextView
import com.subei.ros2grindmaster.config.Config
import com.subei.ros2grindmaster.utils.GrinderUtils
import com.subei.ros2grindmaster.widget.custom.RobotVariantPreviewView
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.util.dp
import com.subei.ros2grindmaster.widget.util.invisibleIf
import com.subei.ros2grindmaster.widget.util.roundedRectDrawable
import com.subei.ros2grindmaster.widget.util.selectionTint

/**
 * 路径方案 4 列卡片网格（24 方案：弓字 8 + 螺旋 8 + 错位交错光栅 8）。
 *
 * 每张卡片 = 扫描路径缩略预览 + 方案编号 + 方案说明，选中卡片主题色高亮 + 右上角对勾。
 * 抽成独立控件供 [RobotPathVariantDialog] 与 [PathPlanDialog] 共用，
 * 避免"单独选方案"与"选区域+选方案合并"两处重复维护同一套几何与配色。
 *
 * 方案说明与后端 grinder_utils.py _VARIANT_NAMES（variant 0~23）语义对齐：
 *   前端方案 N(1~24) → 后端 variant：
 *     1~7 → N；8 → 0；9~16 → N-1（8~15）；17~24 → N-1（16~23 错位交错光栅）
 */
internal class VariantGridView(
    private val context: Context,
    widthPx: Int,
    initialVariant: Int,
) {

    /** 当前选中的前端方案编号（1~24） */
    var selectedVariant: Int = initialVariant.coerceIn(1, 24)
        private set

    /** 网格根视图（纵向 LinearLayout：分组标题 + 4 列卡片行） */
    val view: View

    private val order = Config.Grinder.PATH_VARIANT_ORDER
    private val cards = mutableListOf<FrameLayout>()
    private val cardBgs = mutableListOf<GradientDrawable>()
    private val titleTvs = mutableListOf<TextView>()
    private val descTvs = mutableListOf<TextView>()
    private val checkTvs = mutableListOf<TextView>()
    private val previews = mutableListOf<RobotVariantPreviewView>()

    init {
        // 卡片宽度 = (弹窗宽度 - 弹窗内边距 - 卡片间距) / 4 列
        val dialogPad = context.dp(16)      // dialog_base 内容水平内边距 spacing_lg
        val cardMargin = context.dp(4)      // 卡片左右间距
        val cardW = (widthPx - dialogPad * 2 - cardMargin * 8) / 4
        // 缩略图高度按卡片宽度百分比（34%），随弹窗变大等比放大
        val previewH = (cardW * 0.34f).toInt()

        val grid = LinearLayout(context).apply { orientation = LinearLayout.VERTICAL }
        var spiralHeaderAdded = false
        var staggerHeaderAdded = false
        for (i in order.indices step 4) {
            if (!spiralHeaderAdded && order[i] in 9..16) {
                grid.addView(sectionHeader("螺旋路径（外圈↔内圈）"), headerParams())
                spiralHeaderAdded = true
            }
            if (!staggerHeaderAdded && order[i] >= 17) {
                grid.addView(sectionHeader("错位交错光栅（消除磨纹）"), headerParams())
                staggerHeaderAdded = true
            }
            val row = LinearLayout(context).apply { orientation = LinearLayout.HORIZONTAL }
            for (j in 0 until 4) {
                val idx = i + j
                if (idx >= order.size) break
                row.addView(buildCard(order[idx], previewH), LinearLayout.LayoutParams(
                    0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f
                ).apply {
                    marginStart = context.dp(4)
                    marginEnd = context.dp(4)
                })
            }
            grid.addView(row, LinearLayout.LayoutParams(
                LinearLayout.LayoutParams.MATCH_PARENT,
                LinearLayout.LayoutParams.WRAP_CONTENT
            ).apply { topMargin = context.dp(4) })
        }
        view = grid
        cards.indices.forEach { applyCardState(it) }
    }

    /** 主题切换后刷新卡片配色与缩略图（不重建视图） */
    fun refreshTheme() {
        cards.indices.forEach { applyCardState(it) }
        previews.forEach { it.invalidate() }
    }

    // ───────────────────────────────────────────────
    // 内部构建
    // ───────────────────────────────────────────────

    private fun sectionHeader(text: String) = TextView(context).apply {
        this.text = text
        textSize = 12f
        setTextColor(ThemeManager.currentColors.accentCyan)
        setTypeface(null, Typeface.BOLD)
    }

    private fun headerParams() = LinearLayout.LayoutParams(
        LinearLayout.LayoutParams.WRAP_CONTENT,
        LinearLayout.LayoutParams.WRAP_CONTENT
    ).apply {
        topMargin = context.dp(12)
        bottomMargin = context.dp(2)
    }

    /** 每次读取最新主题色，主题切换时立即生效 */
    private fun applyCardState(index: Int) {
        val colors = ThemeManager.currentColors
        val isSelected = order[index] == selectedVariant
        // 选中底色用语义色叠色 + 主文字色：不透明的 accentCyanDim 与 accentCyan 文字同色系，
        // 叠加后对比度不足 1.5:1，选中卡片标题几乎看不见
        cardBgs[index].setColor(if (isSelected) selectionTint(colors.accentCyan) else Color.TRANSPARENT)
        cardBgs[index].setStroke(
            if (isSelected) context.dp(1.5f).toInt() else maxOf(1, context.dp(0.8f).toInt()),
            if (isSelected) colors.accentCyan else colors.cardBorder
        )
        titleTvs[index].setTextColor(colors.textPrimary)
        titleTvs[index].setTypeface(if (isSelected) Typeface.DEFAULT_BOLD else Typeface.DEFAULT)
        descTvs[index].setTextColor(colors.textSecondary)
        checkTvs[index].setTextColor(colors.accentCyan)
        checkTvs[index].invisibleIf(!isSelected)
    }

    private fun buildCard(v: Int, previewH: Int): FrameLayout {
        val inner = LinearLayout(context).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(context.dp(12), context.dp(10), context.dp(12), context.dp(10))
        }

        // 扫描路径缩略预览
        val preview = RobotVariantPreviewView(context).apply { this.variant = v }
        previews.add(preview)
        inner.addView(preview, LinearLayout.LayoutParams(
            ViewGroup.LayoutParams.MATCH_PARENT, previewH
        ))

        // 方案编号
        val titleTv = TextView(context).apply {
            text = "方案$v"
            textSize = 15f
            setTextColor(ThemeManager.currentColors.textPrimary)
            setTypeface(null, Typeface.BOLD)
        }
        inner.addView(titleTv, LinearLayout.LayoutParams(
            ViewGroup.LayoutParams.WRAP_CONTENT,
            ViewGroup.LayoutParams.WRAP_CONTENT
        ).apply { topMargin = context.dp(8) })

        // 方案说明
        val descTv = TextView(context).apply {
            text = GrinderUtils.describePathVariant(v)
            textSize = 11f
            setTextColor(ThemeManager.currentColors.textSecondary)
            isSingleLine = true
            ellipsize = android.text.TextUtils.TruncateAt.END
        }
        inner.addView(descTv, LinearLayout.LayoutParams(
            ViewGroup.LayoutParams.WRAP_CONTENT,
            ViewGroup.LayoutParams.WRAP_CONTENT
        ).apply { topMargin = context.dp(4) })

        // 卡片容器（FrameLayout 承载右上角对勾）
        val card = FrameLayout(context).apply {
            background = roundedRectDrawable(Color.TRANSPARENT, context.dp(10f))
            setOnClickListener {
                selectedVariant = v
                cards.indices.forEach { applyCardState(it) }
            }
        }
        cardBgs.add(card.background as GradientDrawable)
        card.addView(inner, FrameLayout.LayoutParams(
            ViewGroup.LayoutParams.MATCH_PARENT,
            ViewGroup.LayoutParams.WRAP_CONTENT
        ))

        // 选中对勾（右上角）
        val checkTv = TextView(context).apply {
            text = "✓"
            textSize = 18f
            setTextColor(ThemeManager.currentColors.accentCyan)
            setTypeface(null, Typeface.BOLD)
            visibility = View.INVISIBLE
        }
        card.addView(checkTv, FrameLayout.LayoutParams(
            FrameLayout.LayoutParams.WRAP_CONTENT,
            FrameLayout.LayoutParams.WRAP_CONTENT
        ).apply {
            gravity = Gravity.TOP or Gravity.END
            topMargin = context.dp(8)
            rightMargin = context.dp(8)
        })

        cards.add(card)
        titleTvs.add(titleTv)
        descTvs.add(descTv)
        checkTvs.add(checkTv)
        return card
    }
}
