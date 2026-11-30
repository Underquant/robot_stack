package com.subei.ros2grindmaster.widget.dialog.robot

import android.content.Context
import android.view.View
import android.widget.TextView
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.widget.dialog.BaseDialog
import com.subei.ros2grindmaster.widget.dialog.common.bindDialogHeader

/**
 * 作业进行中提示对话框 — 平板重开 App 连上机器人时，若机器人已在作业中，
 * 提示当前有作业并询问「是否进入自动界面」。
 *
 * 针对"作业仍在正常进行中"的场景，机器人无需用户干预，只是提醒用户当前有作业、
 * 是否切去自动界面查看路径与进度。
 *
 * 两个出口：
 * - 稍后 → 关闭，留在当前页；用户之后手动切到自动页也会自动回显作业信息
 * - 进入自动界面 → 关闭并切到自动页
 */
object JobInProgressDialog : BaseDialog() {

    /**
     * @param statusText   当前作业状态文案（如 "作业中" / "已暂停"），为空时显示 "--"
     * @param progressText 作业进度文案（如 "3/12 已完成 25%"），为空时显示 "--"
     * @param onEnterAuto  点「进入自动界面」的回调（弹框已自行关闭）
     * @return true=已弹出；false=已有弹框在显示等，调用方可在下一拍重试
     */
    fun show(
        context: Context,
        statusText: String?,
        progressText: String?,
        onEnterAuto: () -> Unit,
    ): Boolean {
        return showDialog(
            context,
            R.layout.dialog_job_in_progress,
            cancelable = true,
            canceledOnTouchOutside = true,
        ) {
            // 图标头（绿色警示圆 + "▶"）：作业进行中是"正在运转"的正向提示，不用红/橙警示色
            bindDialogHeader(
                this, "▶", "当前有作业进行中", "机器人正在作业，是否进入自动界面查看？",
                tintAttr = R.attr.sb_accent_green, iconBold = true,
            )
            findViewById<TextView>(R.id.tvJobInProgressStatus).text =
                statusText?.takeIf { it.isNotBlank() } ?: "--"
            findViewById<TextView>(R.id.tvJobInProgressProgress).text =
                progressText?.takeIf { it.isNotBlank() } ?: "--"
            findViewById<View>(R.id.btnJobInProgressLater).setOnClickListener { dismiss() }
            findViewById<View>(R.id.btnJobInProgressEnter).setOnClickListener {
                dismiss()
                onEnterAuto()
            }
        }
    }
}
