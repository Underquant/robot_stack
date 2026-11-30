package com.subei.ros2grindmaster.widget.dialog

import android.content.Context
import android.os.Handler
import android.os.Looper
import android.view.View
import android.widget.LinearLayout
import android.widget.ProgressBar
import android.widget.TextView
import com.subei.ros2grindmaster.R

object RobotConnectLoadingDialog : BaseDialog() {
    private var statusText: TextView? = null
    private var detailText: TextView? = null
    private var progressBar: ProgressBar? = null
    private var btnContainer: LinearLayout? = null
    private var hdrIcon: TextView? = null
    private var hdrTitle: TextView? = null

    private var retryCallback: (() -> Unit)? = null
    private var switchRobotCallback: (() -> Unit)? = null

    /** 超时自动关闭（防止连接/加载卡死时进度条无限转圈拖垮主线程） */
    private var autoDismissRunnable: Runnable? = null

    override val isShowing: Boolean get() = dialog?.isShowing == true

    fun show(context: Context, host: String, port: Int) {
        showDialog(context, R.layout.dialog_robot_connect_loading) {
            statusText = findViewById(R.id.tvStatus)
            detailText = findViewById(R.id.tvDetail)
            progressBar = findViewById(R.id.progressBar)
            btnContainer = findViewById(R.id.btnContainer)
            hdrIcon = findViewById(R.id.hdrIcon)
            hdrTitle = findViewById(R.id.hdrTitle)

            applyConnectingHeader()
            detailText?.text = "$host:$port"

            findViewById<TextView>(R.id.btnRetry).setOnClickListener {
                hideErrorState()
                retryCallback?.invoke()
            }
            findViewById<TextView>(R.id.btnSwitchRobot).setOnClickListener {
                dismiss()
                switchRobotCallback?.invoke()
            }

            // 30s 超时保险：dataLoaded 正常路径会 dismiss；若数据加载卡死，强制关闭
            scheduleAutoDismiss()
        }
    }

    private fun scheduleAutoDismiss() {
        autoDismissRunnable?.let { Handler(Looper.getMainLooper()).removeCallbacks(it) }
        autoDismissRunnable = Runnable {
            if (isShowing) dismiss()
        }
        Handler(Looper.getMainLooper()).postDelayed(autoDismissRunnable!!, 30_000L)
    }

    fun updateStatus(status: String) {
        Handler(Looper.getMainLooper()).post {
            statusText?.text = status
        }
    }

    fun showError(errorMsg: String, onRetry: () -> Unit, onSwitchRobot: () -> Unit) {
        Handler(Looper.getMainLooper()).post {
            retryCallback = onRetry
            switchRobotCallback = onSwitchRobot

            hdrIcon?.text = "❌"
            hdrTitle?.text = "连接失败"
            progressBar?.visibility = View.GONE
            statusText?.text = errorMsg
            btnContainer?.visibility = View.VISIBLE
        }
    }

    /**
     * 连接中状态的图标头（🤖 / 「连接机器人」）：初始态与失败后重试共用，
     * 避免"连接中"的文案在 show 与 hideErrorState 各写一份而写歪。
     */
    private fun applyConnectingHeader() {
        hdrIcon?.text = "🤖"
        hdrTitle?.text = "连接机器人"
    }

    private fun hideErrorState() {
        Handler(Looper.getMainLooper()).post {
            applyConnectingHeader()
            progressBar?.visibility = View.VISIBLE
            statusText?.text = "正在连接..."
            btnContainer?.visibility = View.GONE
        }
    }

    override fun dismiss() {
        autoDismissRunnable?.let { Handler(Looper.getMainLooper()).removeCallbacks(it) }
        autoDismissRunnable = null
        Handler(Looper.getMainLooper()).post {
            dialog?.dismiss()
            dialog = null
            statusText = null
            detailText = null
            progressBar = null
            btnContainer = null
            hdrIcon = null
            hdrTitle = null
            retryCallback = null
            switchRobotCallback = null
        }
    }
}
