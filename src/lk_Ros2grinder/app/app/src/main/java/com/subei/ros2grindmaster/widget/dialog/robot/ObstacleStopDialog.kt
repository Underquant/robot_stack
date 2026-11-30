package com.subei.ros2grindmaster.widget.dialog.robot

import android.content.Context
import android.view.LayoutInflater
import android.widget.TextView
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.widget.dialog.CommonDialog

/**
 * 停障提示对话框 —— 执行端避障 stop 模式「物理停障」时弹出。
 *
 * 停障只是 path_follower 把速度归零，后端没有任何异常状态：不提示的话操作员
 * 只看到"机器人莫名不动"。障碍移开后执行端会自动续走，并把 obstacle_detected
 * 翻回 false（状态翻转后端立即推 WS），本对话框随之自动关闭 —— 所以不设确认
 * 按钮，也禁止点外部/返回键关闭。
 *
 * 复用 [CommonDialog] 外壳，内容只有一行随障碍距离变化的说明文字。
 */
object ObstacleStopDialog {

    /** 当前弹出的框是否由本对象打开 —— CommonDialog 是全局单例，不能误关别人的框 */
    private var showing = false

    /** 内容里的说明文字，障碍还在时用于刷新距离（执行端每 1s 有一条心跳上报） */
    private var detailView: TextView? = null

    fun show(context: Context, distanceText: String) {
        // 已在显示：只刷新距离，不重建（每次 WS 推送都会走到这里）
        if (showing) {
            detailView?.text = buildMessage(distanceText)
            return
        }
        val content = LayoutInflater.from(context)
            .inflate(R.layout.dialog_obstacle_stop, null)
        val detail = content.findViewById<TextView>(R.id.tvObstacleStopDetail)
        detail.text = buildMessage(distanceText)
        detailView = detail

        CommonDialog.show(context) {
            title = "遇到障碍，已自动停车"
            this.content = content
            cancelable = false
            canceledOnTouchOutside = false
            showClose = false
            onDismiss = {
                showing = false
                detailView = null
            }
        }
        showing = CommonDialog.isShowing
    }

    /** 障碍消失（或离开作业页）时关闭；只关自己开的那个框 */
    fun dismiss() {
        if (!showing) return
        showing = false
        detailView = null
        CommonDialog.dismiss()
    }

    /** 距离文案去掉数值与单位间的空格（Fmt.dist 输出 "1.2 m"，文案按 "1.2m" 排版） */
    private fun buildMessage(distanceText: String) =
        "前方 ${distanceText.replace(" ", "")} 处检测到障碍物，已自动停车"
}
