package com.subei.ros2grindmaster.widget.dialog.common

import android.content.Context
import android.os.Build
import android.os.Handler
import android.os.Looper
import android.view.Gravity
import android.widget.TextView
import android.widget.Toast
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.widget.util.dp
import com.subei.ros2grindmaster.widget.util.roundedRectDrawable

object CommonToast {

    private var toast: Toast? = null
    private var _isShowing: Boolean = false
    private val handler = Handler(Looper.getMainLooper())
    private val dismissTask = Runnable { dismiss() }

    val isShowing: Boolean get() = _isShowing

    fun show(context: Context, message: CharSequence) {
        show(context, message, durationMs = 2500L)
    }

    fun show(context: Context, message: CharSequence, durationMs: Long) {
        dismiss()

        if (context is android.app.Activity && (context.isFinishing || context.isDestroyed)) {
            return
        }

        val appContext = context.applicationContext

        // Android 11（API 30）起系统会忽略自定义 Toast 视图，只渲染 setText 的纯文本；
        // 因此必须走 makeText/setText，否则会变成"空 Toast"（调用方以为提示了，用户却看不到）。
        toast = Toast.makeText(appContext, message, Toast.LENGTH_SHORT).apply {
            if (Build.VERSION.SDK_INT < Build.VERSION_CODES.R) {
                // 低版本仍保留深色圆角样式与贴底位置（取色用 Activity 主题，保证跟随皮肤）
                view = buildStyledView(context, message)
                setGravity(Gravity.BOTTOM or Gravity.CENTER_HORIZONTAL, 0, context.dp(160))
            }
            show()
            _isShowing = true
        }

        if (_isShowing) {
            handler.postDelayed(dismissTask, durationMs)
        }
    }

    /** 深色圆角 Toast 自定义视图（仅 Android 11 以下生效；配色取当前主题遮罩色/遮罩前景色） */
    private fun buildStyledView(context: Context, message: CharSequence): TextView = TextView(context).apply {
        text = message
        textSize = 12f
        setTextColor(resolveThemeColor(context, R.attr.sb_on_overlay))
        gravity = Gravity.CENTER
        setPadding(context.dp(16), context.dp(8), context.dp(16), context.dp(8))
        minWidth = context.dp(60)
        maxWidth = context.dp(240)
        background = roundedRectDrawable(resolveThemeColor(context, R.attr.sb_overlay_bg), context.dp(12f))
    }

    fun dismiss() {
        handler.removeCallbacks(dismissTask)
        toast?.cancel()
        toast = null
        _isShowing = false
    }
}