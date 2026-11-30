package com.subei.ros2grindmaster.widget.dialog

import android.content.Context
import android.widget.TextView
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.widget.dialog.BaseDialog
import com.subei.ros2grindmaster.widget.dialog.common.bindDialogHeader

object RobotConnectFailDialog : BaseDialog() {

    fun show(context: Context, errorMsg: String, onSwitchRobot: () -> Unit) {
        showDialog(context, R.layout.dialog_connect_fail) {
            bindDialogHeader(this, "🔌", "连接断开")
            findViewById<TextView>(R.id.tvErrorMsg).text = formatErrorMessage(errorMsg)
            findViewById<TextView>(R.id.btnSwitchRobot).setOnClickListener {
                dismiss()
                onSwitchRobot()
            }
            findViewById<TextView>(R.id.btnClose).setOnClickListener { dismiss() }
        }
    }

    private fun formatErrorMessage(raw: String?): String {
        if (raw.isNullOrEmpty()) {
            return "无法连接到机器人"
        }
        val msg = raw.trim()
        return when {
            msg.contains("Failed to connect") -> {
                extractHostPort(msg) ?: "连接超时，请检查网络"
            }
            msg.contains("Connection refused") -> {
                "机器人服务未启动，请检查机器人状态"
            }
            msg.contains("timed out") -> {
                "连接超时，请检查网络或重试"
            }
            msg.contains("reset") || msg.contains("broken pipe") -> {
                "连接已断开，请检查网络"
            }
            msg.contains("UnknownHostException") -> {
                "无法解析机器人地址，请检查网络"
            }
            msg.length > 50 -> {
                msg.substring(0, 50) + "..."
            }
            else -> msg
        }
    }

    private fun extractHostPort(msg: String): String? {
        val pattern = Regex("to\\s+(\\S+)")
        return pattern.find(msg)?.groupValues?.get(1)?.let { host ->
            "连接失败: $host"
        }
    }
}
