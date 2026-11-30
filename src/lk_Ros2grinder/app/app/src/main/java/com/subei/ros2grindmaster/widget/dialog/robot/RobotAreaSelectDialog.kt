package com.subei.ros2grindmaster.widget.dialog.robot

import android.content.Context
import android.graphics.Color
import android.graphics.Typeface
import android.view.Gravity
import android.view.View
import android.view.ViewGroup
import android.widget.FrameLayout
import android.widget.LinearLayout
import android.widget.ScrollView
import android.widget.TextView
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.utils.Fmt
import com.subei.ros2grindmaster.widget.dialog.CommonDialog
import com.subei.ros2grindmaster.widget.manager.ThemeColors
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.sbMapCommon.utils.MapAreaUtils
import com.subei.ros2grindmaster.widget.util.dp
import com.subei.ros2grindmaster.widget.util.onColor
import com.subei.ros2grindmaster.widget.util.rippleRoundBackground
import com.subei.ros2grindmaster.widget.util.roundedRectDrawable
import com.subei.ros2grindmaster.widget.util.selectionTint

/**
 * 作业区域选择面板（自动页）—— 一步式，选择动作统一放在底部。
 *
 * 面板结构：已有分区平铺列表（不分组，按名称排序，类型以行内标签区分）+
 * 底部「选择全图 / 选择分区」两个操作按钮。
 * 点选某个分区行会在地图上实时高亮其轮廓；「选择分区」按钮在未选中分区时置灰。
 *
 * 分区列表由调用方异步拉取后通过 [setAreas] 回填（面板先以「正在加载分区…」占位），
 * 保证打开面板不被网络请求阻塞。宽度屏宽 72%，列表超高自动滚动，主题切换实时刷新。
 */
object RobotAreaSelectDialog {

    private var selectedArea: Map<String, Any>? = null

    private var areas: List<Map<String, Any>> = emptyList()
    private var loading = true
    private var loadError: String? = null
    private var pendingInitialAreaName: String? = null

    private var listHost: LinearLayout? = null
    private var btnWhole: TextView? = null
    private var btnArea: TextView? = null
    private var onPreviewCb: ((Map<String, Any>?) -> Unit)? = null
    private var themeListener: (() -> Unit)? = null
    /** 分区列表区固定高度（px）：面板总高 88% 屏高减去标题栏/分割线/按钮条后的余量 */
    private var listHeightPx = 0

    /**
     * 打开选择面板。
     *
     * @param initialAreaName 上次选择的分区名（分区列表加载完成后自动选中并回填）
     * @param onPreview       分区选中预览回调，传 null 表示取消高亮
     * @param onWholeMap      点击「选择全图」
     * @param onSelectArea    点击「选择分区」（当前选中的分区）
     */
    fun show(
        context: Context,
        mapName: String,
        initialAreaName: String? = null,
        onPreview: (Map<String, Any>?) -> Unit = {},
        onWholeMap: () -> Unit,
        onSelectArea: (Map<String, Any>) -> Unit,
        keepParent: Boolean = false,
    ) {
        // 从作业设置进入时保留父框；其它入口继续用新选择框替换旧弹框。
        if (!keepParent && CommonDialog.isShowing) CommonDialog.dismiss()

        selectedArea = null
        areas = emptyList()
        loading = true
        loadError = null
        pendingInitialAreaName = initialAreaName
        onPreviewCb = onPreview

        val dm = context.resources.displayMetrics
        val widthPx = minOf((dm.widthPixels * 0.72f).toInt(), dm.widthPixels - context.dp(36))
        // 面板总高固定为屏高 88%：扣掉外壳（标题栏 52dp + 装饰线 3dp + 分隔线）与内容自带的分割线/按钮条，
        // 余量全部给列表区，行数超出即内部滚动
        val chromePx = context.dp(52) + context.dp(3) +
            dimPx(context, R.dimen.border_normal, 1f) +
            2 * dimPx(context, R.dimen.spacing_md, 12f)
        val bottomBarPx = context.dp(1) + context.dp(12) * 2 + context.dp(42)
        listHeightPx = ((dm.heightPixels * 0.88f).toInt() - chromePx - bottomBarPx)
            .coerceAtLeast(context.dp(160))

        val root = LinearLayout(context).apply { orientation = LinearLayout.VERTICAL }

        // ── 分区列表（固定高度，行数多时内部滚动并显示滚动条）──
        val host = LinearLayout(context).apply { orientation = LinearLayout.VERTICAL }
        listHost = host
        val scroll = ScrollView(context).apply {
            isVerticalScrollBarEnabled = true
            isFillViewport = true
        }
        scroll.addView(host, ViewGroup.LayoutParams(
            ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT
        ))
        val wrap = FrameLayout(context)
        wrap.addView(scroll, FrameLayout.LayoutParams(
            ViewGroup.LayoutParams.MATCH_PARENT, FrameLayout.LayoutParams.MATCH_PARENT
        ))
        root.addView(wrap, LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, listHeightPx))

        // ── 分割线 ──
        root.addView(View(context).apply {
            background = roundedRectDrawable(ThemeManager.currentColors.cardBorder, 0f)
        }, LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, context.dp(1)).apply {
            topMargin = context.dp(12)
            bottomMargin = context.dp(12)
        })

        // ── 底部操作条：选择全图 / 选择分区 ──
        // 点这两个按钮表示"选区交给调用方了"：关闭时不能再回调 onPreview(null)，
        // 否则地图上刚选中的分区会被紧接着的关闭回调抹掉（onDismiss 是主线程异步回调，
        // 会排在 onSelectArea/onWholeMap 之后执行）。
        var selectionHandled = false
        val wholeBtn = buildActionButton(context, "选择全图")
        wholeBtn.setOnClickListener {
            selectionHandled = true
            CommonDialog.dismiss()
            onWholeMap()
        }
        val areaBtn = buildActionButton(context, "选择分区")
        areaBtn.setOnClickListener {
            val area = selectedArea ?: return@setOnClickListener
            selectionHandled = true
            CommonDialog.dismiss()
            onSelectArea(area)
        }
        val bar = LinearLayout(context).apply { orientation = LinearLayout.HORIZONTAL }
        bar.addView(wholeBtn, LinearLayout.LayoutParams(0, context.dp(42), 1f).apply {
            marginEnd = context.dp(10)
        })
        bar.addView(areaBtn, LinearLayout.LayoutParams(0, context.dp(42), 1f))
        root.addView(bar)
        btnWhole = wholeBtn
        btnArea = areaBtn

        // 主题切换实时刷新
        val listener = {
            styleButtons()
            rebuildList()
        }
        themeListener = listener

        styleButtons()
        rebuildList()

        // 底部按钮由内容区自带，外壳不再渲染确认按钮
        val shown = CommonDialog.show(context, keepPrevious = keepParent) {
            this.title = "选择作业区域"
            this.subtitle = "地图: $mapName"
            this.content = root
            this.widthOverride = widthPx
            this.onDismiss = {
                themeListener?.let { ThemeManager.removeChangeListener(it) }
                themeListener = null
                if (!selectionHandled) onPreviewCb?.invoke(null)
                onPreviewCb = null
                listHost = null
                btnWhole = null
                btnArea = null
                selectedArea = null
                pendingInitialAreaName = null
            }
        }

        // 仅在对话框真正展示后注册主题监听，避免 show 被忽略时监听器无法注销
        if (shown) {
            ThemeManager.addChangeListener(listener)
        } else {
            ThemeManager.removeChangeListener(listener)
            onPreviewCb = null
        }
    }

    /**
     * 回填分区列表（由调用方异步拉取后调用）。
     *
     * @param error 非空表示拉取失败，列表区展示错误文案
     */
    fun setAreas(areas: List<Map<String, Any>>, error: String? = null) {
        this.areas = areas
        this.loadError = error
        this.loading = false
        // 上次选择的分区：列表到位后自动回填选中态，并让地图画出这一个分区
        // （分区默认不显示，只有本面板选中时才显示）
        val initial = pendingInitialAreaName
        if (initial != null && selectedArea == null && error == null) {
            areas.firstOrNull { it["name"]?.toString() == initial && !isForbiddenArea(it) }?.let {
                selectedArea = it
                onPreviewCb?.invoke(it)
            }
        }
        rebuildList()
        updateAreaButton()
    }

    // ───────────────────────────────────────────────
    // 选中态 / 按钮
    // ───────────────────────────────────────────────
    private fun pickArea(area: Map<String, Any>) {
        selectedArea = area
        rebuildList()
        updateAreaButton()
        onPreviewCb?.invoke(area)
    }

    private fun styleButtons() {
        val c = ThemeManager.currentColors
        btnWhole?.apply {
            background = rippleRoundBackground(c.surfaceVariant, context.dp(8f))
            setTextColor(c.textPrimary)
        }
        btnArea?.apply {
            background = rippleRoundBackground(c.accentCyan, context.dp(8f))
            setTextColor(c.accentCyan.onColor())
        }
        updateAreaButton()
    }

    /** 未选中分区时「选择分区」置灰不可点，避免误触 */
    private fun updateAreaButton() {
        val enabled = selectedArea != null
        btnArea?.apply {
            isEnabled = enabled
            alpha = if (enabled) 1f else 0.45f
        }
    }

    // ───────────────────────────────────────────────
    // 列表构建
    // ───────────────────────────────────────────────
    private fun rebuildList() {
        val host = listHost ?: return
        val ctx = host.context
        val c = ThemeManager.currentColors
        host.removeAllViews()

        if (loading) {
            host.addView(hintRow(ctx, "正在加载分区…", c.textDim))
            return
        }
        if (loadError != null) {
            host.addView(hintRow(ctx, "分区加载失败：$loadError", c.accentRed))
            return
        }
        if (areas.isEmpty()) {
            host.addView(hintRow(ctx, "当前地图没有已保存的分区", c.textDim))
            return
        }
        // 平铺列表：不分组，按名称排序；分区类型由每行的行内标签体现
        areas.sortedBy { it["name"]?.toString() ?: "" }
            .forEach { host.addView(buildAreaRow(ctx, it), lpBottom(ctx, 8)) }
    }

    private fun buildAreaRow(context: Context, area: Map<String, Any>): LinearLayout {
        val c = ThemeManager.currentColors
        val type = MapAreaUtils.normalizeAreaType(area["type"])
        // 禁区是规划时要绕开的不可通行区, 不能当作业区域:
        // 否则区域被自身障碍覆盖, 后端避障裁剪后路径为空
        val forbidden = type == "FORBIDDEN"
        val accent = adjust(typeColor(c, type))
        val pts = MapAreaUtils.parseAreaPoints(area["points"] as? List<*>)
        val areaM2 = MapAreaUtils.polygonArea(pts)
        val isSelected = area == selectedArea

        val row = LinearLayout(context).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
            setPadding(context.dp(12), context.dp(10), context.dp(12), context.dp(10))
            // 选中底色用语义色低透明度叠色，而非不透明的 accentCyanDim：
            // 后者与文字色 accentCyan 同色系，叠上去对比度不足 1.5:1，文字几乎看不见
            background = roundedRectDrawable(
                if (isSelected) selectionTint(c.accentCyan) else c.cardBg,
                context.dp(10f),
                if (isSelected) c.accentCyan else c.cardBorder,
                if (isSelected) context.dp(1.5f).toInt() else context.dp(0.8f).toInt()
            )
            if (forbidden) {
                // 置灰且不绑点击: isEnabled=false 后 View 不会再派发 click
                isEnabled = false
                alpha = 0.45f
            } else {
                setOnClickListener { pickArea(area) }
            }
        }

        val nameTv = TextView(context).apply {
            text = area["name"]?.toString() ?: "未命名"
            textSize = 15f
            setTypeface(null, Typeface.BOLD)
            // 正文始终保持主文字色，选中态由描边 + 叠色底表达，保证任何主题下都清晰
            setTextColor(c.textPrimary)
            maxLines = 1
            ellipsize = android.text.TextUtils.TruncateAt.END
        }
        // 类型标签：半透明底 + 语义色文字（比纯色实底更耐看，深浅主题都清晰）
        val typeTv = TextView(context).apply {
            text = MapAreaUtils.getAreaTypeLabel(type)
            textSize = 11f
            setTextColor(accent)
            gravity = Gravity.CENTER
            setPadding(context.dp(8), context.dp(3), context.dp(8), context.dp(3))
            background = roundedRectDrawable(
                Color.argb(34, Color.red(accent), Color.green(accent), Color.blue(accent)),
                context.dp(6f),
                Color.argb(90, Color.red(accent), Color.green(accent), Color.blue(accent)),
                context.dp(0.8f).toInt()
            )
        }
        val infoTv = TextView(context).apply {
            val size = if (areaM2 > 0) "${Fmt.area1(areaM2)} · ${pts.size}顶点" else "${pts.size} 顶点"
            text = if (forbidden) "$size · 不可选" else size
            textSize = 12f
            setTextColor(if (isSelected) c.textSecondary else c.textDim)
        }

        row.addView(nameTv, LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f))
        row.addView(typeTv, LinearLayout.LayoutParams(
            ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT
        ).apply { marginStart = context.dp(8) })
        row.addView(infoTv, LinearLayout.LayoutParams(
            ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT
        ).apply { marginStart = context.dp(10) })
        return row
    }

    private fun buildActionButton(context: Context, text: String): TextView =
        TextView(context).apply {
            this.text = text
            textSize = 14f
            setTypeface(null, Typeface.BOLD)
            gravity = Gravity.CENTER
            isClickable = true
            isFocusable = true
        }

    private fun hintRow(context: Context, text: String, color: Int): TextView =
        TextView(context).apply {
            this.text = text
            textSize = 13f
            setTextColor(color)
            gravity = Gravity.CENTER
            setPadding(context.dp(4), context.dp(16), context.dp(4), context.dp(16))
        }

    /** 禁区(FORBIDDEN)= 规划时要绕开的不可通行区，不能作为作业区域 */
    private fun isForbiddenArea(area: Map<String, Any>): Boolean =
        MapAreaUtils.normalizeAreaType(area["type"]) == "FORBIDDEN"

    /** 分区类型语义色（与地图区域配色一致，工作区=青、禁区=红、充电=绿、停车=橙） */
    private fun typeColor(c: ThemeColors, type: String): Int =
        when (type) {
            "FORBIDDEN" -> c.accentRed
            "WORKING" -> c.accentCyan
            "CHARGING" -> c.accentGreen
            "PARKING" -> c.accentOrange
            else -> c.accentPurple
        }

    /** 语义色跟随主题明暗微调，保证标签在深浅背景下都有足够对比度 */
    private fun adjust(color: Int): Int = MapAreaUtils.adjustSemanticColorForTheme(color)

    /** 读取尺寸资源，缺失时回退到默认 dp，避免因资源改名导致面板高度异常 */
    private fun dimPx(context: Context, resId: Int, defDp: Float): Int =
        try {
            context.resources.getDimensionPixelSize(resId)
        } catch (_: Exception) {
            context.dp(defDp).toInt()
        }

    private fun lpBottom(context: Context, bottomDp: Int): LinearLayout.LayoutParams =
        LinearLayout.LayoutParams(
            LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT
        ).apply { bottomMargin = context.dp(bottomDp) }
}
