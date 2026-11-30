package com.subei.ros2grindmaster.widget.dialog

import android.content.Context
import android.view.View
import android.widget.TextView
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.widget.dialog.common.bindDialogHeader

/**
 * 统一确认对话框 — 取代系统 AlertDialog.Builder(标题/正文/确定/取消)
 *
 * 过去项目里大量确认弹框用的是 Material 原生 AlertDialog：标题字号/按钮排布/
 * 圆角都不在本项目的设计体系内，跟其它自定义弹框（作业/连接/升级）混用时观感割裂。
 * 本组件与其它 Sb 弹框同一套外壳（居中图标头 + 正文 + 双按钮），并自带：
 * - 入场/退场动画、悬浮阴影、主题描边（继承 BaseDialog + applyDialogBackground）
 * - 危险操作支持：确认按钮转主题红 + 头部红色感叹号
 *
 * 用法：
 * ```
 * SbConfirmDialog.show(this, title = "重启主控", message = "约 30 秒…",
 *                      confirmText = "重启", danger = true) { doRestart() }
 * ```
 */
object SbConfirmDialog : BaseDialog() {

    @Suppress("LongParameterList")
    fun show(
        context: Context,
        title: CharSequence,
        message: CharSequence,
        confirmText: String = "确定",
        cancelText: String = "取消",
        danger: Boolean = false,
        icon: String? = null,
        hideCancel: Boolean = false,
        onCancel: (() -> Unit)? = null,
        /** 关闭回调（确认/取消/返回键/点外部都触发）。必须排在 onConfirm 之前 —— 大量
         *  调用点用尾随 lambda 传 onConfirm，排在它后面会被尾随 lambda 抢占。 */
        onDismiss: (() -> Unit)? = null,
        onConfirm: () -> Unit,
    ): Boolean {
        // 与原系统 AlertDialog 行为一致：返回键与点外部均可关闭
        return showDialog(
            context = context,
            layoutRes = R.layout.dialog_confirm,
            cancelable = true,
            canceledOnTouchOutside = true,
            onDismiss = onDismiss
        ) {
            // 头部：默认按语义给图标（危险=红色感叹号，普通=主色问号）；icon=null 时无图标
            if (icon.isNullOrEmpty()) {
                bindDialogHeader(
                    this,
                    if (danger) "!" else "?",
                    title,
                    tintAttr = if (danger) R.attr.sb_error else R.attr.sb_accent_cyan,
                    iconBold = true
                )
            } else {
                bindDialogHeader(this, icon, title)
            }

            findViewById<TextView>(R.id.cfmMessage).text = message

            val confirmBtn = findViewById<TextView>(R.id.cfmConfirm)
            val cancelBtn = findViewById<TextView>(R.id.cfmCancel)

            confirmBtn.text = confirmText
            if (danger) {
                confirmBtn.setBackgroundResource(R.drawable.bg_button_danger)
                confirmBtn.setTextColor(
                    com.subei.ros2grindmaster.widget.dialog.common.resolveThemeColor(
                        context, R.attr.sb_text_on_primary
                    )
                )
            }
            confirmBtn.setOnClickListener {
                dismiss()
                onConfirm()
            }

            if (hideCancel) {
                cancelBtn.visibility = View.GONE
                confirmBtn.layoutParams =
                    (confirmBtn.layoutParams as android.widget.LinearLayout.LayoutParams).apply {
                        marginStart = 0
                    }
            } else {
                cancelBtn.text = cancelText
                cancelBtn.setOnClickListener {
                    dismiss()
                    onCancel?.invoke()
                }
            }
        }
    }
}
