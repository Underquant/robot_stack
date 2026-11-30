package com.subei.ros2grindmaster.widget.dialog

import android.app.Activity
import android.app.Dialog
import android.content.Context
import android.os.Handler
import android.os.Looper
import android.view.LayoutInflater
import android.view.View
import android.widget.ProgressBar
import android.widget.TextView
import androidx.fragment.app.Fragment
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.widget.dialog.common.animateDialogIn
import com.subei.ros2grindmaster.widget.dialog.common.applyDialogBackground
import com.subei.ros2grindmaster.widget.dialog.common.configureDialogWindow
import com.subei.ros2grindmaster.widget.dialog.common.resolveThemeColor
import kotlinx.coroutines.delay
import java.util.WeakHashMap

private const val MIN_DISPLAY_MS = 800L
private const val RESULT_DISPLAY_MS = 2000L

/** 记录每个对话框的创建时间，用于控制最短显示时长 */
private val _dialogStartTimes = WeakHashMap<Dialog, Long>()

/**
 * 创建加载中对话框
 * 背景色 / 文字色跟随主题，自动适配深色/浅色模式
 */
fun createLoadingDialog(context: Context, message: String = "加载中..."): Dialog {
    val view = LayoutInflater.from(context).inflate(R.layout.dialog_loading, null)
    val textColor = resolveThemeColor(context, R.attr.sb_text_primary)

    // 文字颜色跟随主题
    view.findViewById<TextView>(R.id.loadingText).apply {
        text = message
        setTextColor(textColor)
    }

    // 方形直角卡片背景
    applyDialogBackground(view, context)

    val dialog = Dialog(context, R.style.ThemeOverlay_App_Dialog).apply {
        setContentView(view)
        setCancelable(false)
        setCanceledOnTouchOutside(false)
        configureDialogWindow(this, context)
        setOnShowListener { animateDialogIn(view) }
    }
    _dialogStartTimes[dialog] = System.currentTimeMillis()
    return dialog
}

/**
 * 将加载对话框切换为结果展示
 * - 隐藏进度条
 * - 更新文字为结果消息
 * - 2秒后自动关闭
 */
fun Dialog.showResult(message: CharSequence) {
    val rootView = findViewById<View>(android.R.id.content) ?: return
    val progressBar = rootView.findViewById<ProgressBar>(R.id.loadingProgress)
    val textView = rootView.findViewById<TextView>(R.id.loadingText)
    progressBar?.visibility = View.GONE
    textView?.text = message
    Handler(Looper.getMainLooper()).postDelayed({
        if (isShowing) dismissWithMinDuration()
    }, RESULT_DISPLAY_MS)
}

/**
 * 关闭加载对话框，若显示时间不足 [MIN_DISPLAY_MS] 则延迟后关闭
 */
fun Dialog.dismissWithMinDuration() {
    val startMs = _dialogStartTimes.remove(this) ?: System.currentTimeMillis()
    val elapsed = System.currentTimeMillis() - startMs
    if (elapsed < MIN_DISPLAY_MS) {
        val remain = MIN_DISPLAY_MS - elapsed
        Handler(Looper.getMainLooper())
            .postDelayed({
                if (isShowing) safeDismiss()
            }, remain)
    } else {
        safeDismiss()
    }
}

/**
 * 安全关闭对话框，避免 Activity 已销毁时抛出 IllegalArgumentException
 */
private fun Dialog.safeDismiss() {
    try {
        dismiss()
    } catch (_: IllegalArgumentException) {
        // Activity 已销毁，忽略
    }
}

/**
 * 在 Fragment 中显示加载对话框，执行 [block] 后自动关闭
 * 保证至少显示 800ms，避免一闪而过
 */
suspend fun Fragment.withLoading(message: String = "加载中...", block: suspend () -> Unit) {
    val dialog = createLoadingDialog(requireContext(), message)
    val startMs = System.currentTimeMillis()
    try {
        dialog.show()
    } catch (_: Exception) {
        return
    }
    try {
        block()
    } finally {
        val elapsed = System.currentTimeMillis() - startMs
        if (elapsed < MIN_DISPLAY_MS) {
            delay(MIN_DISPLAY_MS - elapsed)
        }
        dialog.safeDismiss()
    }
}

/**
 * 在 Activity 中显示加载对话框，执行 [block] 后自动关闭
 * 保证至少显示 800ms，避免一闪而过
 */
suspend fun Activity.withLoading(message: String = "加载中...", block: suspend () -> Unit) {
    val dialog = createLoadingDialog(this, message)
    val startMs = System.currentTimeMillis()
    try {
        dialog.show()
    } catch (_: Exception) {
        return
    }
    try {
        block()
    } finally {
        val elapsed = System.currentTimeMillis() - startMs
        if (elapsed < MIN_DISPLAY_MS) {
            delay(MIN_DISPLAY_MS - elapsed)
        }
        dialog.safeDismiss()
    }
}
