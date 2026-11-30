package com.subei.ros2grindmaster.widget.dialog

import android.app.Activity
import android.app.Dialog
import android.content.Context
import android.view.Gravity
import android.view.LayoutInflater
import android.view.View
import android.view.animation.DecelerateInterpolator
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.widget.dialog.common.DIALOG_DIM_AMOUNT
import com.subei.ros2grindmaster.widget.dialog.common.animateDialogIn
import com.subei.ros2grindmaster.widget.dialog.common.applyDialogBackground
import com.subei.ros2grindmaster.widget.dialog.common.computeDialogMaxWidth
import com.subei.ros2grindmaster.widget.dialog.common.configureDialogWindow

/**
 * 对话框基类
 *
 * 封装所有 robot 对话框的通用模板：
 * - 单例管理（dialog 字段 + isShowing + dismiss）
 * - Activity 销毁检测
 * - 统一 window 配置（透明背景、遮罩、居中、宽度）
 *   —— 实现收敛在 common.configureDialogWindow，本类只做参数透传
 * - dialog.show() 异常保护
 *
 * 子类继承为 Kotlin object，调用 [showDialog] 即可：
 * ```kotlin
 * object MyDialog : BaseDialog() {
 *     fun show(context: Context, ...) {
 *         showDialog(context, R.layout.my_layout) { view ->
 *             // 初始化控件
 *         }
 *     }
 * }
 * ```
 */
open class BaseDialog {

    protected var dialog: Dialog? = null

    open val isShowing: Boolean get() = dialog != null

    /**
     * 创建并显示对话框。
     *
     * @param context          上下文（Activity 时自动检测销毁状态）
     * @param layoutRes        对话框内容布局
     * @param cancelable       是否可返回键关闭
     * @param canceledOnTouchOutside 是否可点击外部关闭
     * @param dimAmount        遮罩透明度（默认 [DIALOG_DIM_AMOUNT]）
     * @param gravity          窗口对齐方式（默认居中）
     * @param widthPx          窗口宽度（px）；null = 默认「屏宽 45% / 上限 480dp」。
     *                         带示意图/长表格的弹框可传更大宽度，避免正文被压成窄条。
     * @param onDismiss        关闭回调（确认/取消/返回键/点外部都会触发；默认无）
     * @param init             内容布局 inflate 后的初始化回调
     * @return true=成功显示, false=已显示/Activity 已销毁/show 异常
     *
     * 注意 onDismiss 刻意排在 [init] **之前**：多个调用点用尾随 lambda 语法传 init
     * （如 `showDialog(ctx, R.layout.x) { ... }`），参数一旦排在 init 之后就会被尾随
     * lambda 抢占。
     */
    protected fun showDialog(
        context: Context,
        layoutRes: Int,
        cancelable: Boolean = false,
        canceledOnTouchOutside: Boolean = false,
        dimAmount: Float = DIALOG_DIM_AMOUNT,
        gravity: Int = Gravity.CENTER,
        widthPx: Int? = null,
        onDismiss: (() -> Unit)? = null,
        init: View.() -> Unit = {}
    ): Boolean {
        // 已有对话框正在显示
        if (dialog != null) return false

        // Activity 已销毁，跳过
        if (context is Activity && (context.isFinishing || context.isDestroyed)) return false

        val view = LayoutInflater.from(context).inflate(layoutRes, null)
        applyDialogBackground(view, context)
        view.init()

        dialog = Dialog(context, R.style.ThemeOverlay_App_Dialog).apply {
            setContentView(view)
            setCancelable(cancelable)
            setCanceledOnTouchOutside(canceledOnTouchOutside)
            configureDialogWindow(
                this,
                context,
                dimAmount,
                widthPx = widthPx ?: computeDialogMaxWidth(context),
                gravity = gravity
            )
            setOnDismissListener {
                dialog = null
                onDismiss?.invoke()
            }
            try {
                show()
                animateDialogIn(view)
            } catch (_: Exception) {
                dialog = null
            }
        }
        return dialog != null
    }

    /** 入场动画收敛在 common.animateDialogIn（其他裸 Dialog 创建处共用） */
    private fun animateDialogIn(view: View) = com.subei.ros2grindmaster.widget.dialog.common.animateDialogIn(view)

    open fun dismiss() {
        val d = dialog ?: return
        dialog = null  // 先置空防止动画期间重复触发
        val view = d.findViewById<View>(android.R.id.content)
        if (view != null) {
            view.animate()
                .alpha(0f).scaleX(0.97f).scaleY(0.97f)
                .setDuration(90)
                .setInterpolator(DecelerateInterpolator())
                .withEndAction {
                    try { d.dismiss() } catch (_: Exception) {}
                }
                .start()
        } else {
            try { d.dismiss() } catch (_: Exception) {}
        }
    }
}
