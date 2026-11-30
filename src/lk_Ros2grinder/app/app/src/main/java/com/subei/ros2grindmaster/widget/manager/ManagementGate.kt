package com.subei.ros2grindmaster.widget.manager

import android.content.Context
import android.view.LayoutInflater
import android.view.View
import android.widget.TextView
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.network.api.ApiResult
import com.subei.ros2grindmaster.widget.dialog.CommonDialog
import com.subei.ros2grindmaster.widget.dialog.common.CommonToast
import com.subei.ros2grindmaster.widget.dialog.common.resolveThemeColor
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.launch

/**
 * 敏感操作闸门 — 设备配置 / 雷达纠偏标定 / 通信报文日志 三项操作前的管理口令二次确认。
 *
 * 口令独立于登录账号（后端 config.yaml 的 admin_safety_password），所有角色（含管理员）都要输；
 * 校验走后端，App 只上送 md5、明文不落端。通过后本次会话内免重复输入，
 * 退出登录（[reset]）或进程结束即失效。
 *
 * 口令为纯数字，弹窗内置数字键盘输入，不依赖系统软键盘（工业设备常无可用输入法）。
 *
 * 校验协程跑在调用方传入的 [CoroutineScope]（通常 viewLifecycleOwner.lifecycleScope）上，
 * 页面销毁即取消，避免校验回来时 [onPass] 触达已销毁的视图。
 */
object ManagementGate {

    /** 口令最大位数，防止误触无限输入 */
    private const val MAX_PASSWORD_LEN = 16

    @Volatile
    private var unlocked = false

    /** 退出登录时调用，清除免输状态 */
    fun reset() {
        unlocked = false
    }

    /**
     * 执行受保护操作：本次会话已通过则直接执行 [onPass]；
     * 否则弹出口令框，校验通过后再执行（失败时保持弹窗并提示原因）。
     */
    fun ensure(context: Context, scope: CoroutineScope, onPass: () -> Unit) {
        if (unlocked) {
            onPass()
            return
        }
        val client = RobotManager.apiClient
        if (client == null) {
            CommonToast.show(context, "还没有连上机器人，请返回上一页重新连接")
            return
        }

        val content = LayoutInflater.from(context).inflate(R.layout.dialog_management_password, null)
        val tvMask = content.findViewById<TextView>(R.id.tvManagePasswordMask)
        val tvError = content.findViewById<TextView>(R.id.tvManagePasswordError)
        val input = StringBuilder()
        var verifying = false

        val hintColor = resolveThemeColor(context, R.attr.sb_text_dim)
        val textColor = resolveThemeColor(context, R.attr.sb_text_primary)

        fun refreshDisplay() {
            if (input.isEmpty()) {
                tvMask.text = "请输入管理口令"
                tvMask.setTextColor(hintColor)
            } else {
                tvMask.text = "•".repeat(input.length)
                tvMask.setTextColor(textColor)
            }
        }

        fun appendDigit(digit: Char) {
            if (verifying || input.length >= MAX_PASSWORD_LEN) return
            input.append(digit)
            tvError.visibility = View.GONE
            refreshDisplay()
        }

        fun deleteLast() {
            if (verifying || input.isEmpty()) return
            input.deleteCharAt(input.length - 1)
            tvError.visibility = View.GONE
            refreshDisplay()
        }

        // 数字键盘：1-9 / 清空 0 退格
        mapOf(
            R.id.kp1 to '1', R.id.kp2 to '2', R.id.kp3 to '3',
            R.id.kp4 to '4', R.id.kp5 to '5', R.id.kp6 to '6',
            R.id.kp7 to '7', R.id.kp8 to '8', R.id.kp9 to '9',
            R.id.kp0 to '0',
        ).forEach { (id, digit) ->
            content.findViewById<View>(id).setOnClickListener { appendDigit(digit) }
        }
        content.findViewById<View>(R.id.kpDel).setOnClickListener { deleteLast() }
        content.findViewById<View>(R.id.kpClear).setOnClickListener {
            if (!verifying) {
                input.clear()
                tvError.visibility = View.GONE
                refreshDisplay()
            }
        }

        refreshDisplay()

        CommonDialog.show(context) {
            title = "管理口令"
            this.content = content
            confirmText = "确定"
            onConfirm = {
                if (!verifying) {
                    if (input.isEmpty()) {
                        tvError.text = "请输入管理口令"
                        tvError.visibility = View.VISIBLE
                    } else {
                        verifying = true
                        tvError.visibility = View.GONE
                        scope.launch {
                            when (val r = client.verifySafetyPassword(input.toString())) {
                                is ApiResult.Success -> {
                                    unlocked = true
                                    CommonDialog.dismiss()
                                    onPass()
                                }
                                is ApiResult.Error -> {
                                    verifying = false
                                    input.clear()
                                    refreshDisplay()
                                    tvError.text = r.message
                                    tvError.visibility = View.VISIBLE
                                }
                            }
                        }
                    }
                }
            }
        }
    }
}
