package com.subei.ros2grindmaster.widget.dialog.robot

import android.content.Context
import android.content.res.ColorStateList
import android.graphics.Color
import android.graphics.Typeface
import android.graphics.drawable.GradientDrawable
import android.graphics.drawable.RippleDrawable
import android.view.Gravity
import android.view.View
import android.view.ViewGroup
import android.widget.FrameLayout
import android.widget.LinearLayout
import android.widget.ScrollView
import android.widget.TextView
import android.widget.Toast
import com.subei.ros2grindmaster.widget.common.SbSwitchView
import com.subei.ros2grindmaster.widget.dialog.CommonDialog
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.util.chipRippleColor
import com.subei.ros2grindmaster.widget.util.dp
import com.subei.ros2grindmaster.widget.util.onColor
import com.subei.ros2grindmaster.widget.util.roundedRectDrawable
import com.subei.ros2grindmaster.widget.util.selectionTint
import com.subei.ros2grindmaster.widget.util.withAlphaFraction

/**
 * 路径规划对话框（地图页 / 自动页共用）
 *
 * 一个自定义界面同时完成「选作业区域 + 选路径方案」：
 *   ① 作业区域：全部地图（不框选）/ 在地图上绘制区域 / 选择已有分区（列表内联展开）
 *   ② 路径方案：4 列卡片网格（[VariantGridView]）+ 贴边补扫开关
 * 确认后一次性回传 [Result]，替代"先弹系统 AlertDialog 选区域、再弹方案对话框"的两段式操作。
 */
object PathPlanDialog {

    /** 作业区域选择结果 */
    sealed class Region {
        /** 全部地图：后端发布空多边形 = 对整张已探明地图生成路径 */
        object WholeMap : Region()

        /** 用户刚刚在地图上绘制的区域（宿主已提交后端，此处仅保留顶点用于展示/重提） */
        data class Drawn(val points: List<List<Double>>) : Region()

        /** 已有分区：直接引用分区对象（含 points） */
        data class Existing(val area: Map<String, Any>) : Region()
    }

    /** 确认结果：区域 + 前端方案号（1~24）+ 贴边补扫 */
    data class Result(val region: Region, val variant: Int, val edgeSweep: Boolean)

    private val TYPE_LABELS = mapOf(
        "FORBIDDEN" to "禁区", "WORKING" to "工作区",
        "CHARGING" to "充电区", "PARKING" to "停车区", "CUSTOM" to "自定义"
    )

    /**
     * @param mapName       当前地图名（仅用于副标题展示）
     * @param areas         当前地图已保存的分区列表
     * @param initialRegion 打开时的区域状态；null 表示尚未选择（确定时会提示）
     * @param currentVariant 当前路径方案编号（1~24）
     * @param onDrawRegion  选择"在地图上绘制"时回调（对话框已关闭，宿主应进入绘制模式）
     * @param onConfirm     确认回调（区域 + 方案 + 贴边）
     */
    fun show(
        context: Context,
        mapName: String,
        areas: List<Map<String, Any>>,
        initialRegion: Region?,
        currentVariant: Int,
        edgeSweep: Boolean = false,
        onDrawRegion: () -> Unit,
        onConfirm: (Result) -> Unit,
    ) {
        if (CommonDialog.isShowing) CommonDialog.dismiss()

        var selectedRegion: Region? = initialRegion
        var selectedEdgeSweep = edgeSweep

        val dm = context.resources.displayMetrics
        val marginPx = context.dp(36)
        val widthPx = minOf((dm.widthPixels * 0.72f).toInt(), dm.widthPixels - marginPx)

        val root = LinearLayout(context).apply { orientation = LinearLayout.VERTICAL }

        // ───────────────────────────────────────────────
        // ① 作业区域
        // ───────────────────────────────────────────────
        root.addView(sectionTitle(context, "① 作业区域"))

        val chipWhole = regionChip(context, "全部地图")
        val chipDraw = regionChip(context, "在地图上绘制")
        val chipAreas = regionChip(context, "已有分区（${areas.size}）")
        val chipRow = LinearLayout(context).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
        }
        chipRow.addView(chipWhole, LinearLayout.LayoutParams(
            ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT
        ))
        chipRow.addView(chipDraw, LinearLayout.LayoutParams(
            ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT
        ).apply { marginStart = context.dp(8) })
        if (areas.isNotEmpty()) {
            chipRow.addView(chipAreas, LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT
            ).apply { marginStart = context.dp(8) })
        }
        root.addView(chipRow, LinearLayout.LayoutParams(
            LinearLayout.LayoutParams.WRAP_CONTENT,
            LinearLayout.LayoutParams.WRAP_CONTENT
        ).apply { topMargin = context.dp(8) })

        // 当前区域提示行
        val regionHint = TextView(context).apply {
            textSize = 12f
            setTextColor(ThemeManager.currentColors.textSecondary)
        }
        root.addView(regionHint, LinearLayout.LayoutParams(
            LinearLayout.LayoutParams.MATCH_PARENT,
            LinearLayout.LayoutParams.WRAP_CONTENT
        ).apply { topMargin = context.dp(6) })

        // 已有分区列表（点"已有分区"内联展开，避免再弹一层对话框）
        val areaList = LinearLayout(context).apply {
            orientation = LinearLayout.VERTICAL
            visibility = View.GONE
        }
        val areaRowBgs = mutableListOf<GradientDrawable>()
        val areaNameTvs = mutableListOf<TextView>()

        fun applyChip(tv: TextView, selected: Boolean) {
            val c = ThemeManager.currentColors
            // 与列表行/卡片选中态统一：叠色底 + 语义色描边 + 主文字色。
            // 原实现为实心 accentCyan + 白字，文字对比度仅约 3.7:1
            val shape = roundedRectDrawable(
                if (selected) selectionTint(c.accentCyan) else Color.TRANSPARENT,
                context.dp(8f),
                if (selected) c.accentCyan else c.accentCyan.withAlphaFraction(0.4f),
                if (selected) maxOf(1, context.dp(1.5f).toInt()) else maxOf(1, context.dp(1f).toInt())
            )
            tv.background = RippleDrawable(
                ColorStateList.valueOf(chipRippleColor(c.accentCyan)),
                shape,
                roundedRectDrawable(Color.WHITE, context.dp(8f))
            )
            tv.setTextColor(c.textPrimary)
        }

        /** 区域 chip 选中态 + 提示行文案（选择变化 / 主题切换后调用） */
        fun refreshRegionUi() {
            val region = selectedRegion
            applyChip(chipWhole, region is Region.WholeMap)
            applyChip(chipDraw, region is Region.Drawn)
            applyChip(chipAreas, region is Region.Existing)
            chipDraw.text = when (region) {
                is Region.Drawn -> "绘制区域（${region.points.size} 顶点）"
                else -> "在地图上绘制"
            }
            regionHint.text = when (region) {
                is Region.WholeMap -> "对整张已探明地图生成路径"
                is Region.Drawn -> "对绘制的区域生成路径（${region.points.size} 个顶点）"
                is Region.Existing -> "对「${region.area["name"]}」生成路径"
                null -> "尚未选择区域，请先选择作业区域"
            }
        }

        fun applyAreaRowState(index: Int) {
            val c = ThemeManager.currentColors
            val cur = selectedRegion
            val isSelected = cur is Region.Existing && cur.area == areas[index]
            // 选中底色用语义色叠色 + 主文字色：不透明的 accentCyanDim 与 accentCyan 文字同色系，
            // 叠加后对比度不足 1.5:1，选中项文字几乎看不见
            areaRowBgs[index].setColor(if (isSelected) selectionTint(c.accentCyan) else c.surfaceVariant)
            areaRowBgs[index].setStroke(
                if (isSelected) context.dp(1.5f).toInt() else maxOf(1, context.dp(0.8f).toInt()),
                if (isSelected) c.accentCyan else c.cardBorder
            )
            areaNameTvs[index].setTextColor(c.textPrimary)
        }

        areas.forEachIndexed { index, area ->
            val colors = ThemeManager.currentColors
            val name = area["name"]?.toString() ?: "未命名"
            val type = areaTypeOf(area)
            // 禁区是规划时要绕开的不可通行区, 不能当作业区域:
            // 否则区域被自身障碍覆盖, 后端避障裁剪后路径为空
            val forbidden = type == "FORBIDDEN"
            val typeLabel = TYPE_LABELS[type] ?: "自定义"
            val typeColor = when (type) {
                "FORBIDDEN" -> colors.accentRed
                "WORKING" -> colors.accentCyan
                "CHARGING" -> colors.accentGreen
                "PARKING" -> colors.accentOrange
                else -> colors.accentPurple
            }
            val pts = (area["points"] as? List<*>) ?: emptyList<Any>()

            val nameTv = TextView(context).apply {
                text = name
                textSize = 14f
                setTextColor(colors.textPrimary)
                setTypeface(null, Typeface.BOLD)
            }
            val typeTv = TextView(context).apply {
                text = typeLabel
                textSize = 11f
                setTextColor(typeColor.onColor())
                gravity = Gravity.CENTER
                setPadding(context.dp(8), context.dp(2), context.dp(8), context.dp(2))
                background = roundedRectDrawable(typeColor, context.dp(4f))
            }
            val infoTv = TextView(context).apply {
                text = if (forbidden) "${pts.size} 顶点 · 不可选" else "${pts.size} 顶点"
                textSize = 12f
                setTextColor(colors.textSecondary)
            }

            val row = LinearLayout(context).apply {
                orientation = LinearLayout.HORIZONTAL
                gravity = Gravity.CENTER_VERTICAL
                setPadding(context.dp(12), context.dp(9), context.dp(12), context.dp(9))
                background = roundedRectDrawable(colors.surfaceVariant, context.dp(8f))
                if (forbidden) {
                    // 置灰且不绑点击: isEnabled=false 后 View 不会再派发 click
                    isEnabled = false
                    alpha = 0.45f
                } else {
                    setOnClickListener {
                        selectedRegion = Region.Existing(area)
                        areas.indices.forEach { applyAreaRowState(it) }
                        refreshRegionUi()
                    }
                }
            }
            areaRowBgs.add(row.background as GradientDrawable)
            areaNameTvs.add(nameTv)

            row.addView(nameTv, LinearLayout.LayoutParams(
                0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f
            ))
            row.addView(typeTv, LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.WRAP_CONTENT,
                ViewGroup.LayoutParams.WRAP_CONTENT
            ).apply { marginStart = context.dp(8) })
            row.addView(infoTv, LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.WRAP_CONTENT,
                ViewGroup.LayoutParams.WRAP_CONTENT
            ).apply { marginStart = context.dp(10) })

            areaList.addView(row, LinearLayout.LayoutParams(
                LinearLayout.LayoutParams.MATCH_PARENT,
                LinearLayout.LayoutParams.WRAP_CONTENT
            ).apply { topMargin = context.dp(6) })
        }
        root.addView(areaList, LinearLayout.LayoutParams(
            LinearLayout.LayoutParams.MATCH_PARENT,
            LinearLayout.LayoutParams.WRAP_CONTENT
        ))

        // ───────────────────────────────────────────────
        // ② 路径方案
        // ───────────────────────────────────────────────
        root.addView(sectionTitle(context, "② 路径方案").apply {
            layoutParams = LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.WRAP_CONTENT,
                ViewGroup.LayoutParams.WRAP_CONTENT
            ).apply { topMargin = context.dp(14) }
        })

        val variantGrid = VariantGridView(context, widthPx, currentVariant)
        root.addView(variantGrid.view, LinearLayout.LayoutParams(
            LinearLayout.LayoutParams.MATCH_PARENT,
            LinearLayout.LayoutParams.WRAP_CONTENT
        ))

        // 贴边补扫开关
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
        edgeRow.addView(edgeDesc, LinearLayout.LayoutParams(
            0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f
        ))
        edgeRow.addView(edgeSwitch, LinearLayout.LayoutParams(
            ViewGroup.LayoutParams.WRAP_CONTENT,
            ViewGroup.LayoutParams.WRAP_CONTENT
        ))
        root.addView(edgeRow, LinearLayout.LayoutParams(
            LinearLayout.LayoutParams.MATCH_PARENT,
            LinearLayout.LayoutParams.WRAP_CONTENT
        ).apply { topMargin = context.dp(8) })

        // ───────────────────────────────────────────────
        // 交互
        // ───────────────────────────────────────────────

        chipWhole.setOnClickListener {
            selectedRegion = Region.WholeMap
            areaList.visibility = View.GONE
            refreshRegionUi()
        }
        chipDraw.setOnClickListener {
            // 绘制需回到地图上进行，先关对话框（onDismiss 中清理主题监听）
            CommonDialog.dismiss()
            onDrawRegion()
        }
        chipAreas.setOnClickListener {
            val expand = areaList.visibility != View.VISIBLE
            areaList.visibility = if (expand) View.VISIBLE else View.GONE
            if (expand && selectedRegion !is Region.Existing) {
                // 默认选中第一个可选分区(禁区不可作作业区域, 全为禁区时保持未选)
                areas.firstOrNull { areaTypeOf(it) != "FORBIDDEN" }?.let {
                    selectedRegion = Region.Existing(it)
                    areas.indices.forEach { applyAreaRowState(it) }
                }
            }
            refreshRegionUi()
        }

        fun applyTheme() {
            variantGrid.refreshTheme()
            val c = ThemeManager.currentColors
            (edgeRow.background as GradientDrawable).setColor(c.surfaceVariant)
            edgeSwitch.refreshTheme()
            edgeDesc.setTextColor(c.textPrimary)
            regionHint.setTextColor(c.textSecondary)
            areas.indices.forEach { applyAreaRowState(it) }
            refreshRegionUi()
        }
        applyTheme()

        // ───────────────────────────────────────────────
        // 内容区：超高可滚动（与 RobotPathVariantDialog 同一套处理）
        // ───────────────────────────────────────────────
        val contentW = widthPx - context.dp(16) * 2
        val maxH = (dm.heightPixels * 0.66f).toInt()
        val scroll = ScrollView(context)
        scroll.addView(root, ViewGroup.LayoutParams(
            ViewGroup.LayoutParams.MATCH_PARENT,
            ViewGroup.LayoutParams.WRAP_CONTENT
        ))
        scroll.measure(
            View.MeasureSpec.makeMeasureSpec(contentW, View.MeasureSpec.EXACTLY),
            View.MeasureSpec.makeMeasureSpec(0, View.MeasureSpec.UNSPECIFIED)
        )
        val scrollH = if (scroll.measuredHeight > maxH) maxH else ViewGroup.LayoutParams.WRAP_CONTENT
        val scrollWrap = FrameLayout(context)
        scrollWrap.addView(scroll, FrameLayout.LayoutParams(
            ViewGroup.LayoutParams.MATCH_PARENT, scrollH
        ))

        val themeListener = { applyTheme() }
        ThemeManager.addChangeListener(themeListener)

        CommonDialog.show(context) {
            this.title = "路径规划"
            this.subtitle = "地图: $mapName"
            this.confirmText = "确定"
            this.confirmColor = ThemeManager.currentColors.accentCyan
            this.content = scrollWrap
            this.widthOverride = widthPx
            this.onConfirm = {
                val region = selectedRegion
                if (region == null) {
                    Toast.makeText(context, "请先选择作业区域", Toast.LENGTH_SHORT).show()
                } else {
                    val result = Result(region, variantGrid.selectedVariant, selectedEdgeSweep)
                    CommonDialog.dismiss()
                    onConfirm(result)
                }
            }
            this.onDismiss = {
                ThemeManager.removeChangeListener(themeListener)
            }
        }
    }

    // ───────────────────────────────────────────────
    // 小部件工厂
    // ───────────────────────────────────────────────

    private fun sectionTitle(context: Context, text: String) = TextView(context).apply {
        this.text = text
        textSize = 13f
        setTextColor(ThemeManager.currentColors.accentCyan)
        setTypeface(null, Typeface.BOLD)
    }

    private fun regionChip(context: Context, text: String) = TextView(context).apply {
        this.text = text
        textSize = 13f
        gravity = Gravity.CENTER
        setPadding(context.dp(14), context.dp(8), context.dp(14), context.dp(8))
        isClickable = true
        isFocusable = true
    }

    /** 分区类型（后端可能是字符串枚举或数字索引） */
    private fun areaTypeOf(area: Map<String, Any>): String = when (val raw = area["type"]) {
        is String -> raw.uppercase()
        is Number -> listOf("CUSTOM", "FORBIDDEN", "WORKING", "CHARGING", "PARKING")
            .getOrNull(raw.toInt().coerceIn(0, 4)) ?: "CUSTOM"
        else -> "CUSTOM"
    }
}
