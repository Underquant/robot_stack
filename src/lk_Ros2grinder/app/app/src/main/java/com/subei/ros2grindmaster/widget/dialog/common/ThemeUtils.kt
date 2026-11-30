package com.subei.ros2grindmaster.widget.dialog.common

import android.app.Dialog
import android.content.Context
import android.content.res.ColorStateList
import android.content.res.TypedArray
import android.graphics.Typeface
import android.view.Gravity
import android.view.View
import android.view.WindowManager
import android.widget.TextView
import androidx.core.view.WindowCompat
import androidx.core.view.WindowInsetsCompat
import androidx.core.view.WindowInsetsControllerCompat
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.widget.util.dp
import com.subei.ros2grindmaster.widget.util.roundedRectDrawable

/**
 * 对话框主题工具 — 统一取色、窗口配置、图标头、背景、单位换算
 *
 * 所有方法均读取当前主题属性，自动适配深色/浅色模式。
 */

/** 遮罩透明度默认值（与 [configureDialogWindow] 一致，供调用方引用以免再散落魔数） */
const val DIALOG_DIM_AMOUNT = 0.6f

/** 从主题属性读取颜色值 */
fun resolveThemeColor(context: Context, attrRes: Int): Int {
    val a: TypedArray = context.theme.obtainStyledAttributes(intArrayOf(attrRes))
    val color = a.getColor(0, 0xFF151528.toInt())
    a.recycle()
    return color
}

/**
 * 计算对话框最大宽度：屏宽 45%（最大 480dp），且不超过屏宽减去边距，
 * 防止横屏下对话框过宽占满屏幕。
 */
fun computeDialogMaxWidth(context: Context): Int {
    val dm = context.resources.displayMetrics
    val maxW = context.dp(480)
    val targetW = (dm.widthPixels * 0.45f).toInt()
    val marginPx = context.dp(36)
    return minOf(targetW, maxW, dm.widthPixels - marginPx)
}

/** 给对话框视图设置主题圆角卡片背景（含描边 + 悬浮阴影） */
fun applyDialogBackground(view: View, context: Context) {
    val bgColor = resolveThemeColor(context, R.attr.sb_surface)
    val strokeColor = resolveThemeColor(context, R.attr.sb_outline)
    val radius = try {
        context.resources.getDimension(R.dimen.dialog_corner_radius)
    } catch (_: Exception) {
        context.dp(10f)
    }
    view.background = roundedRectDrawable(bgColor, radius, strokeColor, context.dp(0.5f).toInt())
    // L3 浮层阴影：GradientDrawable 自带 outline，elevation 阴影自动贴合圆角
    view.elevation = context.dp(14f)
}

/**
 * 对话框窗口统一配置：透明窗口背景 + 遮罩 + 对齐 + 宽度。
 *
 * 原先 BaseDialog / CommonDialog / createLoadingDialog / GlobalAlertWatcher 各自手写这四项，
 * 宽度口径与遮罩数值散落四处，改动时容易只改一处、留下不一致（CommonDialog 的 0.55 与
 * 其余 0.6 就是这么来的）。这里收敛成一次调用，各调用方只需按需覆盖参数。
 *
 * **必须在 setContentView 之后调用**：Material Dialog 主题会在设置内容视图时重置
 * window attributes，宽度写在前面会被覆盖回去。
 *
 * @param dimAmount 遮罩透明度，默认 [DIALOG_DIM_AMOUNT]
 * @param widthPx   窗口宽度（px），默认「屏宽 45% / 上限 480dp」
 * @param gravity   窗口对齐方式，默认居中
 */
fun configureDialogWindow(
    dialog: Dialog,
    context: Context,
    dimAmount: Float = DIALOG_DIM_AMOUNT,
    widthPx: Int = computeDialogMaxWidth(context),
    gravity: Int = Gravity.CENTER,
) {
    dialog.window?.apply {
        setBackgroundDrawableResource(android.R.color.transparent)
        setDimAmount(dimAmount)
        setGravity(gravity)
        setLayout(widthPx, WindowManager.LayoutParams.WRAP_CONTENT)

        // 对话框是独立 Window，不继承宿主 Activity 的沉浸式设置：不处理的话，弹框一出现
        // 系统就会把状态栏/导航栏放回来（截图上顶部的"1:38"就是这么来的），关掉弹框也不一定
        // 收回。这里在同一 Window 上再隐藏一次，弹框存续期间与宿主保持一致。
        WindowCompat.getInsetsController(this, decorView).apply {
            systemBarsBehavior = WindowInsetsControllerCompat.BEHAVIOR_SHOW_TRANSIENT_BARS_BY_SWIPE
            hide(WindowInsetsCompat.Type.systemBars())
        }
    }
}

/**
 * 对话框入场动画：0.95 缩放 + 淡入（120ms 缓出）。
 * 直接弹出很生硬，短暂微缩放既有"浮起"感又不拖沓（工业场景操作节奏快，宁快勿慢）。
 * 所有 Dialog 创建处统一调用。
 */
fun animateDialogIn(view: View) {
    view.scaleX = 0.95f
    view.scaleY = 0.95f
    view.alpha = 0f
    view.animate()
        .scaleX(1f).scaleY(1f).alpha(1f)
        .setDuration(120)
        .setInterpolator(android.view.animation.DecelerateInterpolator())
        .start()
}

/**
 * 填充统一对话框图标头（[R.layout.dialog_icon_header]）：圆底图标 + 居中标题 + 可选副标题。
 *
 * 逐弹框不同的只有图标字符 / 着色 / 标题 / 副标题，这几项由调用方传入；而头部的图标尺寸、
 * 圆圈形状、间距、字号只在 dialog_icon_header.xml 里定义一处 —— 调整头部样式时不会漏改某个弹框
 * （原先五个 dialog_*.xml 各抄一份，且已经出现 64dp 与 72dp 两种图标尺寸）。
 *
 * @param tintAttr 圆底色与图标字符色的主题属性（如 R.attr.sb_success）；null 时圆底用
 *                 circle_bg 默认色、图标字符用布局默认色（信息类弹框）
 * @param iconBold 图标字符是否加粗（"!" 这类非 emoji 字符需要，emoji 字体无粗体效果）
 */
fun bindDialogHeader(
    root: View,
    icon: CharSequence,
    title: CharSequence,
    subtitle: CharSequence? = null,
    tintAttr: Int? = null,
    iconBold: Boolean = false,
) {
    val context = root.context
    root.findViewById<TextView>(R.id.hdrTitle).text = title
    root.findViewById<TextView>(R.id.hdrSubtitle).apply {
        text = subtitle ?: ""
        visibility = if (subtitle.isNullOrBlank()) View.GONE else View.VISIBLE
    }
    root.findViewById<TextView>(R.id.hdrIcon).apply {
        text = icon
        if (iconBold) setTypeface(null, Typeface.BOLD)
        if (tintAttr != null) setTextColor(resolveThemeColor(context, tintAttr))
    }
    if (tintAttr != null) {
        // 圆底用 ~18% 透明度淡染（实心色圆过重；过淡则圆底在浅色主题下不可见）
        val color = resolveThemeColor(context, tintAttr)
        val soft = (color and 0x00FFFFFF) or 0x2E000000
        root.findViewById<View>(R.id.hdrIconCircle).backgroundTintList =
            ColorStateList.valueOf(soft)
    }
}
