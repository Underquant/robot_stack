package com.subei.ros2grindmaster.widget.dialog

import android.content.Context
import android.widget.TextView
import com.subei.ros2grindmaster.R

object RobotLiftDialog : BaseDialog() {
    private var statusText: TextView? = null
    private var countdownText: TextView? = null
    private var stopBtn: TextView? = null
    private var iconView: TextView? = null

    var isOperating: Boolean = true
        private set

    fun show(context: Context, onStop: () -> Unit) {
        isOperating = true
        showDialog(context, R.layout.dialog_lift_operation) {
            statusText = findViewById(R.id.liftStatus)
            countdownText = findViewById(R.id.liftCountdown)
            stopBtn = findViewById(R.id.btnStopLift)
            iconView = findViewById(R.id.liftIcon)
            stopBtn?.setOnClickListener {
                onStop()
                dismiss()
            }
        }
    }

    fun onOperationComplete() {
        isOperating = false
        iconView?.text = "\u2713"
        statusText?.text = "操作完成"
        countdownText?.visibility = android.view.View.VISIBLE
        stopBtn?.apply {
            isEnabled = true
            alpha = 1f
        }
    }

    fun updateCountdown(seconds: Long) {
        countdownText?.text = "${seconds}s"
    }
}
