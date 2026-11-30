package com.subei.ros2grindmaster.widget.dialog

import android.app.Dialog
import android.content.Context
import android.view.LayoutInflater
import android.view.View
import android.view.ViewGroup
import android.widget.FrameLayout
import android.widget.LinearLayout
import android.widget.TextView
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.widget.dialog.common.animateDialogIn
import com.subei.ros2grindmaster.widget.dialog.common.applyDialogBackground
import com.subei.ros2grindmaster.widget.dialog.common.computeDialogMaxWidth
import com.subei.ros2grindmaster.widget.dialog.common.configureDialogWindow
import com.subei.ros2grindmaster.widget.dialog.common.resolveThemeColor
import com.subei.ros2grindmaster.widget.util.dp
import com.subei.ros2grindmaster.widget.util.onColor
import com.subei.ros2grindmaster.widget.util.rippleRoundBackground

/**
 * 通用对话框外壳
 *
 * 提供通用外壳：标题 + 关闭 + 内容区 + 底部确认按钮（可选）。
 * 子对话框只需构建内容 View，调用 [show] 传入即可。
 */
object CommonDialog {

    private const val TAG = "CommonDialog"

    private data class Entry(
        val dialog: Dialog,
        val subtitleView: TextView?,
    )

    /** 后打开的弹框位于栈顶；关闭时只收掉栈顶，父弹框继续保留。 */
    private val stack = mutableListOf<Entry>()
    private var subtitleView: TextView? = null

    val isShowing: Boolean get() = stack.isNotEmpty()

    class Config {
        var title: String = ""
        var subtitle: String? = null
        var content: View? = null
        var confirmText: String = "Confirm"
        var confirmColor: Int? = null
        var onConfirm: (() -> Unit)? = null
        var onDismiss: (() -> Unit)? = null
        var cancelable: Boolean = true
        var canceledOnTouchOutside: Boolean = true
        var showClose: Boolean = true
        /** 对话框宽度覆盖（px），null 时使用默认自适应宽度（45% 屏宽，最大 480dp） */
        var widthOverride: Int? = null
    }

    fun show(
        context: Context,
        keepPrevious: Boolean = false,
        config: Config.() -> Unit,
    ): Boolean {
        val cfg = Config().apply(config)
        if (stack.isNotEmpty() && !keepPrevious) {
            android.util.Log.e("CommonDialog", "Dialog already showing, ignoring show() call")
            return false
        }
        if (context is android.app.Activity && (context.isFinishing || context.isDestroyed)) {
            android.util.Log.w("CommonDialog", "Activity is finishing or destroyed, ignoring show()")
            return false
        }
        val title = cfg.title
        val content = cfg.content ?: return false
        val confirmText = cfg.confirmText
        val onConfirm = cfg.onConfirm
        val onDismiss = cfg.onDismiss
        val dialogWidth = cfg.widthOverride ?: computeDialogMaxWidth(context)

        val view = LayoutInflater.from(context).inflate(R.layout.dialog_base, null)
        applyDialogBackground(view, context)

        // 标题 + 关闭
        view.findViewById<TextView>(R.id.baseTitle).text = title
        val closeBtn = view.findViewById<View>(R.id.baseClose)
        if (cfg.showClose) {
            closeBtn.setOnClickListener {
                android.util.Log.d(TAG, "Close button clicked")
                dismiss()
            }
        } else {
            closeBtn.visibility = View.GONE
        }

        // 副标题（可选）
        val subtitle = cfg.subtitle
        val subtitleTv = view.findViewById<TextView>(R.id.baseSubtitle)
        if (!subtitle.isNullOrBlank()) {
            subtitleTv.text = subtitle
            subtitleTv.visibility = View.VISIBLE
        } else {
            subtitleTv.visibility = View.GONE
        }
        val entrySubtitleView = subtitleTv.takeIf { !subtitle.isNullOrBlank() }

        // 内容区
        view.findViewById<FrameLayout>(R.id.baseContent).apply {
            addView(content, ViewGroup.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT,
                ViewGroup.LayoutParams.WRAP_CONTENT
            ))
        }

        // 底部确认按钮
        val divider = view.findViewById<View>(R.id.baseDivider)
        val confirmLayout = view.findViewById<LinearLayout>(R.id.baseConfirmLayout)
        val confirmBtn = view.findViewById<TextView>(R.id.baseConfirm)
        if (onConfirm != null) {
            val buttonColor = cfg.confirmColor ?: resolveThemeColor(context, android.R.attr.colorAccent)
            confirmBtn.text = confirmText
            // 前景色按填充色亮度自动取白/深墨：深蓝皮肤强调色上白字对比度仅约 2.7:1
            confirmBtn.setTextColor(buttonColor.onColor())
            confirmBtn.background = rippleRoundBackground(buttonColor, context.dp(8f))
            divider.visibility = View.VISIBLE
            confirmLayout.visibility = View.VISIBLE
            confirmBtn.setOnClickListener { onConfirm() }
        }

        val newDialog = Dialog(context, R.style.ThemeOverlay_App_Dialog)
        newDialog.setContentView(view)
        newDialog.setCancelable(cfg.cancelable)
        newDialog.setCanceledOnTouchOutside(cfg.canceledOnTouchOutside)
        // 遮罩比其它弹框略淡（0.55）：本壳的内容多为可滚动长列表，浅遮罩让背景仍可辨
        configureDialogWindow(newDialog, context, dimAmount = 0.55f, widthPx = dialogWidth)
        newDialog.setOnDismissListener {
            stack.removeAll { it.dialog === newDialog }
            subtitleView = stack.lastOrNull()?.subtitleView
            onDismiss?.invoke()
        }

        // 先登记再 show：入场动画或窗口配置即使异常，dismiss() 仍能关闭同一个实例。
        stack.add(Entry(newDialog, entrySubtitleView))
        subtitleView = entrySubtitleView
        try {
            newDialog.show()
            animateDialogIn(view)
            android.util.Log.d(TAG, "Dialog created and shown successfully, title: $title")
            return true
        } catch (e: Exception) {
            android.util.Log.e(TAG, "Failed to show dialog: ${e.message}", e)
            stack.removeAll { it.dialog === newDialog }
            subtitleView = stack.lastOrNull()?.subtitleView
            try {
                if (newDialog.isShowing) newDialog.dismiss()
            } catch (_: Exception) {
                // Activity 可能已在异常链中收掉窗口
            }
            return false
        }
    }

    fun dismiss() {
        if (stack.isEmpty()) {
            android.util.Log.d(TAG, "dismiss requested, stack is empty")
            return
        }
        val current = stack.removeAt(stack.lastIndex)
        subtitleView = stack.lastOrNull()?.subtitleView
        android.util.Log.d(TAG, "dismiss requested, showing=${current.dialog.isShowing}, depth=${stack.size + 1}")
        try {
            current.dialog.dismiss()
        } catch (e: Exception) {
            android.util.Log.e(TAG, "Failed to dismiss dialog: ${e.message}", e)
        }
    }

    /**
     * 实时更新对话框标题栏副标题。
     * 若当前没有对话框或副标题占位未渲染则忽略。
     */
    fun setSubtitle(text: String?) {
        val tv = subtitleView ?: return
        if (text.isNullOrBlank()) {
            tv.visibility = View.GONE
        } else {
            tv.text = text
            tv.visibility = View.VISIBLE
        }
    }
}
