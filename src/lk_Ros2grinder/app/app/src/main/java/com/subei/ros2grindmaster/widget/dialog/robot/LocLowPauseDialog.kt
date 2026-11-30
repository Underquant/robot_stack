package com.subei.ros2grindmaster.widget.dialog.robot

import android.content.Context
import android.view.View
import android.widget.TextView
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.widget.dialog.BaseDialog
import com.subei.ros2grindmaster.widget.dialog.common.bindDialogHeader
import com.subei.ros2grindmaster.widget.util.themeAttrColor

/**
 * 车机自动暂停对话框 —— 车机看门狗/执行端自停触发「暂停(可续)」时弹出。
 *
 * 原因码与文案由 AutoFragment 按 /job_pause_reason 决定（定位可信度低、位姿跳变、
 * 位姿降级、行末一致性失败等），本对话框只负责呈现并让操作员决策：
 * - 重新定位（定位类故障才提供）：进地图标原点页重标机器人位姿，成功后自动续作业。
 *   走到这个弹框说明车机的自动自愈窗口已经失败，位姿不可信时「继续作业」会被车机
 *   按置信度门槛拒绝、或起步后立刻再停一次 —— 只给「继续/结束」等于让操作员无路可走。
 * - 继续作业：0x1503 续作，从断点接着走（定位已自行恢复时可用；原因未消除会再次暂停）；
 * - 结束作业：0x1509，作废现场与选区，需重新框选。
 *
 * 所有按钮都必须显式选择，禁止返回键/点外部关闭 —— 静默关掉等于把车留在
 * "已暂停"状态却没人知道原因。
 */
object LocLowPauseDialog : BaseDialog() {

    fun show(
        context: Context,
        title: String,
        message: String,
        onContinue: () -> Unit,
        onEndJob: () -> Unit,
        onRelocate: (() -> Unit)? = null,
    ) {
        if (isShowing) return
        showDialog(
            context = context,
            layoutRes = R.layout.dialog_confirm,
            cancelable = false,
            canceledOnTouchOutside = false,
        ) {
            bindDialogHeader(
                this,
                "!",
                title,
                tintAttr = R.attr.sb_error,
                iconBold = true,
            )
            findViewById<TextView>(R.id.cfmMessage).text = message

            val cancelBtn = findViewById<TextView>(R.id.cfmCancel)
            val confirmBtn = findViewById<TextView>(R.id.cfmConfirm)
            val extraBtn = findViewById<TextView>(R.id.cfmExtra)

            if (onRelocate != null) {
                // 定位类故障：主操作 = 重新定位（否则提示里说的"重新定位"用户根本点不到），
                // 次操作保留"继续作业"（定位自行恢复时仍有意义），"结束作业"下沉成文字按钮，
                // 避免误点丢掉本次作业进度。
                cancelBtn.text = "继续作业"
                cancelBtn.setOnClickListener {
                    dismiss()
                    onContinue()
                }
                confirmBtn.text = "重新定位"
                confirmBtn.setOnClickListener {
                    dismiss()
                    onRelocate()
                }
                extraBtn.apply {
                    visibility = View.VISIBLE
                    text = "结束作业"
                    setTextColor(context.themeAttrColor(R.attr.sb_error))
                    setOnClickListener {
                        dismiss()
                        onEndJob()
                    }
                }
            } else {
                cancelBtn.text = "结束作业"
                cancelBtn.setOnClickListener {
                    dismiss()
                    onEndJob()
                }
                confirmBtn.text = "继续作业"
                confirmBtn.setOnClickListener {
                    dismiss()
                    onContinue()
                }
            }
        }
    }
}
