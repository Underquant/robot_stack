package com.subei.ros2grindmaster.widget.custom

import android.content.Context
import android.util.AttributeSet
import android.view.LayoutInflater
import android.view.View
import android.widget.LinearLayout
import android.widget.TextView
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.data.model.NavData
import com.subei.ros2grindmaster.utils.Fmt
import com.subei.ros2grindmaster.widget.dialog.common.resolveThemeColor
import com.subei.ros2grindmaster.widget.manager.ThemeManager

/**
 * 导航操作卡片（简化版 — 去除任务概念，纯导航启停/选点/标点）
 *
 * 由标题行（当前地图 + 原点状态）、状态行（导航状态 + 进度）、
 * 按钮行（选点导航 / 标点 / 原点 / 取消）组成。
 */
class RobotNavTaskStatusView @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null,
    defStyleAttr: Int = 0
) : LinearLayout(context, attrs, defStyleAttr) {

    // ── 回调 ──
    var onTitleClick: (() -> Unit)? = null
    var onNavGoalClick: (() -> Unit)? = null
    var onMarkPointClick: (() -> Unit)? = null
    var onOriginClick: (() -> Unit)? = null
    var onCancelClick: (() -> Unit)? = null

    private var tvTitle: TextView
    private var tvOriginStatus: TextView
    private var tvStatus: TextView
    private var tvGoal: TextView
    private var tvProgress: TextView
    private var btnCancel: TextView

    private var originSet = false
    private var navMode = false
    private var navigating = false

    init {
        orientation = VERTICAL
        val root = LayoutInflater.from(context).inflate(R.layout.view_robot_nav_task_status, this, true)
        tvTitle = root.findViewById(R.id.tvTitle)
        tvOriginStatus = root.findViewById(R.id.tvOriginStatus)
        tvStatus = root.findViewById(R.id.tvStatus)
        tvGoal = root.findViewById(R.id.tvGoal)
        tvProgress = root.findViewById(R.id.tvProgress)
        btnCancel = root.findViewById(R.id.btnCancel)

        root.findViewById<View>(R.id.tvTitle).setOnClickListener { onTitleClick?.invoke() }
        root.findViewById<View>(R.id.btnNavGoal).setOnClickListener { onNavGoalClick?.invoke() }
        root.findViewById<View>(R.id.btnMarkPoint).setOnClickListener { onMarkPointClick?.invoke() }
        root.findViewById<View>(R.id.btnOrigin).setOnClickListener { onOriginClick?.invoke() }
        btnCancel.setOnClickListener { onCancelClick?.invoke() }

        refreshStatusText()
        refreshOriginStatus()
    }

    // ── 公开方法 ──

    /** 设置标题（当前地图名） */
    fun setTitle(title: String) {
        tvTitle.text = title
    }

    /** 设置原点标定状态：true=已标（绿色），false=未标（红色） */
    fun setOriginStatus(set: Boolean) {
        originSet = set
        refreshOriginStatus()
    }

    /** 设置是否处于导航模式（RobotMode == NAVIGATION） */
    fun setNavMode(mode: Boolean) {
        navMode = mode
        refreshStatusText()
    }

    /** 设置导航中状态 */
    fun setNavigating(navigating: Boolean) {
        this.navigating = navigating
        refreshStatusText()
    }

    /** 更新取消按钮状态：有活跃导航时高亮 */
    fun updateCancelButton(hasActiveNav: Boolean) {
        btnCancel.setBackgroundResource(
            if (hasActiveNav) R.drawable.bg_button_danger else R.drawable.bg_chip
        )
        btnCancel.setTextColor(
            if (hasActiveNav) resolveThemeColor(context, R.attr.sb_on_overlay)
            else ThemeManager.currentColors.textPrimary
        )
    }

    /** 更新导航 UI：显示导航状态/目标/进度 */
    fun updateNavUI(navData: NavData, hasActiveNav: Boolean) {
        navigating = navData.active
        refreshStatusText()

        tvGoal.text = when {
            navData.stage == "idle" || !navData.active && navData.stage != "arrived" ->
                "目标：--"
            else ->
                "目标：${Fmt.point2(navData.goalX, navData.goalY)}"
        }
        tvProgress.text =
            if (navData.active || navData.stage == "arrived") "${navData.progress}%" else "--"
    }

    /** 更新导航进度百分比 */
    fun updateTaskProgress(progress: Int) {
        tvProgress.text = if (progress >= 0) "$progress%" else "--"
    }

    /** 重置导航 UI 到空闲态 */
    fun resetNavUI() {
        navigating = false
        refreshStatusText()
        tvGoal.text = "目标：--"
        tvProgress.text = "--"
    }

    // ── 内部 ──

    private fun refreshStatusText() {
        val colors = ThemeManager.currentColors
        tvStatus.text = when {
            navigating -> "导航中"
            navMode -> "导航模式"
            else -> "空闲"
        }
        tvStatus.setTextColor(if (navigating) colors.accentGreen else colors.textPrimary)
    }

    private fun refreshOriginStatus() {
        val colors = ThemeManager.currentColors
        tvOriginStatus.text = if (originSet) "原点已标" else "原点未标"
        tvOriginStatus.setTextColor(if (originSet) colors.accentGreen else colors.accentRed)
    }
}
