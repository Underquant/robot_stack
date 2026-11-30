package com.subei.ros2grindmaster.widget.dialog

import android.content.Context
import android.graphics.Color
import android.view.Gravity
import android.view.View
import android.view.ViewGroup
import android.widget.LinearLayout
import android.widget.RelativeLayout
import android.widget.ScrollView
import android.widget.TextView
import com.subei.ros2grindmaster.data.model.LandmarkItem
import com.subei.ros2grindmaster.utils.Fmt
import com.subei.ros2grindmaster.widget.sbMapCommon.model.landmarkTypeLabel
import com.subei.ros2grindmaster.widget.dialog.common.resolveThemeColor
import com.subei.ros2grindmaster.widget.util.dp
import com.subei.ros2grindmaster.widget.util.onColor
import com.subei.ros2grindmaster.widget.util.ovalDrawable
import com.subei.ros2grindmaster.widget.util.rippleRoundBackground
import com.subei.ros2grindmaster.widget.util.roundedRectDrawable
import com.subei.ros2grindmaster.widget.util.withAlpha

/**
 * 标点选择对话框
 *
 * 基于 [CommonDialog] 构建，显示地图所有可用标点，
 * 每项包含序号、名称、坐标/偏航、类型标签，以及一个动作按钮（默认「导航」，
 * 可由 [buttonLabel] 改为「定位」等，供标原点选标点定位复用）。
 */
object MapLandmarkPickerDialog {

    fun show(
        context: Context,
        items: List<LandmarkItem>,
        buttonLabel: String = "导航",
        onNavigate: (LandmarkItem) -> Unit
    ) {
        val accent = resolveThemeColor(context, android.R.attr.colorAccent)
        val textPrimary = resolveThemeColor(context, com.subei.ros2grindmaster.R.attr.sb_text_primary)
        val textSecondary = resolveThemeColor(context, com.subei.ros2grindmaster.R.attr.sb_text_secondary)
        val bgColor = resolveThemeColor(context, com.subei.ros2grindmaster.R.attr.sb_surface)
        val outlineColor = resolveThemeColor(context, com.subei.ros2grindmaster.R.attr.sb_outline)
        val themeRed = resolveThemeColor(context, com.subei.ros2grindmaster.R.attr.sb_accent_red)
        val themeGreen = resolveThemeColor(context, com.subei.ros2grindmaster.R.attr.sb_accent_green)
        val themeOrange = resolveThemeColor(context, com.subei.ros2grindmaster.R.attr.sb_accent_orange)
        val themeCyan = resolveThemeColor(context, com.subei.ros2grindmaster.R.attr.sb_accent_cyan)

        // ── 构建内容视图 ──
        val outer = LinearLayout(context).apply {
            orientation = LinearLayout.VERTICAL
            layoutParams = LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT,
                ViewGroup.LayoutParams.WRAP_CONTENT
            )
        }

        // 副标题：显示标点总数
        val countText = "共 ${items.size} 个"

        // 可滚动的标点列表
        val listContainer = LinearLayout(context).apply {
            orientation = LinearLayout.VERTICAL
            layoutParams = LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT,
                ViewGroup.LayoutParams.WRAP_CONTENT
            )
        }
        outer.addView(ScrollView(context).apply {
            layoutParams = LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT,
                ViewGroup.LayoutParams.WRAP_CONTENT
            )
            addView(listContainer, ViewGroup.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT,
                ViewGroup.LayoutParams.WRAP_CONTENT
            ))
            isVerticalScrollBarEnabled = true
            overScrollMode = View.OVER_SCROLL_NEVER
        })

        // ── 工具函数：创建填充按钮 ──
        fun makeFilledButton(label: String, bgColor: Int, textColor: Int): TextView {
            return TextView(context).apply {
                text = label
                textSize = 12f
                gravity = Gravity.CENTER
                typeface = android.graphics.Typeface.DEFAULT_BOLD
                setTextColor(textColor)
                minWidth = dp(56)
                minHeight = dp(48)
                setPadding(dp(14), dp(8), dp(14), dp(8))
                background = rippleRoundBackground(
                    bgColor, dp(6f), Color.argb(40, 255, 255, 255)
                )
                isClickable = true
                isFocusable = true
            }
        }

        items.forEachIndexed { index, lm ->
            val typeStr = landmarkTypeLabel(lm.landmarkType)
            val typeColor = when (lm.landmarkType) {
                1 -> themeOrange
                2 -> themeGreen
                4 -> themeRed
                else -> themeCyan
            }
            val deg = (lm.theta * 180.0 / Math.PI).let {
                ((it % 360) + 360) % 360
            }

            // ── 卡片容器（RelativeLayout 精确控制圆形徽章与右侧内容的垂直对齐）──
            val cardView = RelativeLayout(context).apply {
                layoutParams = LinearLayout.LayoutParams(
                    ViewGroup.LayoutParams.MATCH_PARENT,
                    ViewGroup.LayoutParams.WRAP_CONTENT
                ).apply { setMargins(0, 0, 0, context.dp(6)) }
                setPadding(dp(12), dp(8), dp(12), dp(8))
                background = roundedRectDrawable(
                    bgColor, dp(10f),
                    strokeColor = outlineColor.withAlpha(30),
                    strokeWidthPx = dp(1)
                )
            }

            // ── 序号圆圈（垂直居中于卡片）──
            val circleView = TextView(context).apply {
                id = View.generateViewId()
                text = "${index + 1}"
                textSize = 12f
                typeface = android.graphics.Typeface.DEFAULT_BOLD
                gravity = Gravity.CENTER
                setTextColor(accent.onColor())
                background = ovalDrawable(accent)
            }
            val circleSize = context.dp(28)
            cardView.addView(circleView, RelativeLayout.LayoutParams(circleSize, circleSize).apply {
                addRule(RelativeLayout.CENTER_VERTICAL)
                addRule(RelativeLayout.ALIGN_PARENT_START)
            })

            // ── 右侧内容（居于圆圈右侧，垂直居中）──
            val rightCol = LinearLayout(context).apply {
                id = View.generateViewId()
                orientation = LinearLayout.VERTICAL
            }
            cardView.addView(rightCol, RelativeLayout.LayoutParams(
                ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT
            ).apply {
                addRule(RelativeLayout.END_OF, circleView.id)
                addRule(RelativeLayout.CENTER_VERTICAL)
                setMargins(context.dp(8), 0, context.dp(8), 0)
            })

            // ── 第一行：名称 ──
            rightCol.addView(TextView(context).apply {
                text = lm.name
                textSize = 15f
                setTextColor(textPrimary)
                typeface = android.graphics.Typeface.DEFAULT_BOLD
                layoutParams = LinearLayout.LayoutParams(
                    ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT)
            })

            // ── 第二行：类型标签 + 坐标偏航 ──
            rightCol.addView(LinearLayout(context).apply {
                layoutParams = LinearLayout.LayoutParams(
                    ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT
                ).apply { topMargin = context.dp(3) }
                orientation = LinearLayout.HORIZONTAL
                gravity = Gravity.CENTER_VERTICAL

                addView(TextView(context).apply {
                    text = typeStr
                    textSize = 10f
                    gravity = Gravity.CENTER
                    typeface = android.graphics.Typeface.DEFAULT_BOLD
                    setTextColor(typeColor.onColor())
                    setPadding(dp(8), dp(2), dp(8), dp(2))
                    background = roundedRectDrawable(typeColor, dp(4f))
                    layoutParams = LinearLayout.LayoutParams(
                        ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT
                    ).apply { setMargins(0, 0, context.dp(8), 0) }
                })

                addView(TextView(context).apply {
                    text = Fmt.fmt("X %.1f · Y %.1f  %.1f°", lm.x, lm.y, deg)
                    textSize = 12f
                    setTextColor(textSecondary)
                    layoutParams = LinearLayout.LayoutParams(
                        0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f)
                })
            })

            // ── 导航按钮行：单独放在卡片中，与圆形徽章同水平中线居中 ──
            val buttonRow = LinearLayout(context).apply {
                id = View.generateViewId()
                orientation = LinearLayout.HORIZONTAL
                gravity = Gravity.CENTER_VERTICAL
            }
            cardView.addView(buttonRow, RelativeLayout.LayoutParams(
                ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT
            ).apply {
                addRule(RelativeLayout.CENTER_VERTICAL)
                addRule(RelativeLayout.ALIGN_PARENT_END)
            })

            buttonRow.addView(makeFilledButton(buttonLabel, accent, accent.onColor()).apply {
                layoutParams = LinearLayout.LayoutParams(
                    ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT
                )
                setOnClickListener { CommonDialog.dismiss(); onNavigate(lm) }
            })



            listContainer.addView(cardView)
        }

        // ── 基于 CommonDialog 展示 ──
        CommonDialog.show(context) {
            title = "选择标点"
            subtitle = countText
            content = outer
        }
    }
}
