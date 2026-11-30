package com.subei.ros2grindmaster.widget.dialog

import android.content.Context
import android.view.View
import android.widget.TextView
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.widget.dialog.common.bindDialogHeader

/**
 * 通用"操作失败"对话框 — 展示失败原因，必须手动点击"关闭"消失，确保用户看清。
 *
 * 用于导航/标点/删除/刷新等各类操作失败：失败信息需要用户阅读并决定下一步，
 * toast 一闪而过容易漏看，统一改用需手动关闭的对话框。
 */
object ActionFailDialog : BaseDialog() {

    fun show(context: Context, message: String?, title: String = "操作失败") {
        val msg = message?.trim().orEmpty().ifBlank { "操作失败，请重试" }
        showDialog(context, R.layout.dialog_map_locate_fail) {
            // "!" 加粗 + 语义红淡染圆底（⚠️ emoji 自带彩色，与主题体系冲突）
            bindDialogHeader(this, "!", title, tintAttr = R.attr.sb_error, iconBold = true)
            findViewById<TextView>(R.id.tvFailMsg).text = msg
            findViewById<View>(R.id.btnClose).setOnClickListener { dismiss() }
        }
    }
}
