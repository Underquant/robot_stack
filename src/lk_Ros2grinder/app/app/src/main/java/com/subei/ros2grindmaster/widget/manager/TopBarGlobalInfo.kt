package com.subei.ros2grindmaster.widget.manager

import android.content.res.ColorStateList
import android.graphics.Color
import android.graphics.drawable.ColorDrawable
import android.view.Gravity
import android.view.LayoutInflater
import android.view.View
import android.widget.PopupWindow
import android.widget.TextView
import androidx.appcompat.app.AppCompatActivity
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.lifecycleScope
import androidx.lifecycle.repeatOnLifecycle
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.data.model.RobotState
import com.subei.ros2grindmaster.data.model.RobotStateSnapshot
import com.subei.ros2grindmaster.utils.Fmt
import com.subei.ros2grindmaster.utils.GrinderUtils
import com.subei.ros2grindmaster.widget.util.dp
import com.subei.ros2grindmaster.widget.util.socColor
import com.subei.ros2grindmaster.widget.util.visibleIf
import kotlinx.coroutines.Job
import kotlinx.coroutines.launch

/**
 * 顶栏全局机器人信息 — 机器人名称 / IP / 连接状态 / 电量 / 工作状态。
 * 由 BaseActivity.onResume 自动绑定，覆盖所有包含 include_top_bar 的界面；
 * 每次绑定前先解绑上一界面，避免协程与视图泄漏。
 *
 * 顶栏信息分级（横屏车机防挤压）：
 * - **顶栏同一行常驻**：设备身份（机器人名 / IP / 当前地图名）+ 主徽章
 *   （连接 / 电量 / 工作状态 / 定位置信度）—— 操作员需要秒看的
 * - **低频次要信息收进「⋯」溢出面板**：客户端数 / 机器人编号
 *   原先 8 个信息单元全平铺，1024px 车机上会把左区设备身份挤没。
 */
object TopBarGlobalInfo {

    /** 顶栏工作状态徽章点击后的目标界面（仅非空闲态有值 → 徽章才可点） */
    enum class StatusTarget { SLAM, MAP, AUTO, MANUAL }

    private data class Views(
        val robotName: TextView,
        val ip: TextView,
        val mapNameSep: View,
        val mapName: TextView,
        val connDot: View,
        val conn: TextView,
        val batteryChip: View,
        val batteryFill: View,
        val battery: TextView,
        val statusChip: View,
        val statusDot: View,
        val status: TextView,
        // 定位置信度：顶栏常驻徽章（操作员要随时看得见，不收进「⋯」）
        val confChip: View,
        val confDot: View,
        val conf: TextView,
        // ── 「⋯」溢出面板（只放低频次要信息）──
        val overflowBtn: View,
        val overflowClientCount: TextView,
        val overflowRobotNoRow: View,
        val overflowRobotNo: TextView
    )

    private var views: Views? = null
    private var job: Job? = null
    /** 「⋯」溢出面板（随绑定创建，随解绑销毁，避免窗口泄漏） */
    private var overflowPopup: PopupWindow? = null

    /** 当前工作状态对应的跳转目标，null = 空闲/未连接（徽章不可点） */
    private var statusTarget: StatusTarget? = null

    // ── 值未变就不重写 ──
    // 顶栏在所有页面常驻、按推送频率刷新，而下面这些 setter 各自代价不低：
    // layoutParams 赋值会 requestLayout（整棵可见树重新 measure/layout）、
    // setBackgroundResource 会新建 Drawable、backgroundTintList 会新建 ColorStateList、
    // setTextColor/setBackgroundColor 会 invalidate。而它们对应的语义
    // （连接状态、电量、定位/工作状态色）变化频率远低于推送频率。
    // -1 / Int.MIN_VALUE 作"未初始化"哨兵（颜色取不到 Int.MIN_VALUE）。
    private var lastConnectedState = -1
    private var lastBatteryVisible = -1
    private var lastBatteryFillPx = -1
    private var lastBatteryColor = Int.MIN_VALUE
    private var lastConnColor = Int.MIN_VALUE
    private var lastConfColor = Int.MIN_VALUE
    private var lastStatusDotColor = Int.MIN_VALUE
    private var lastStatusText: String? = null
    /** 文本缓存（与 lastStatusText 同思路）：顶栏这几个徽章都是 wrap_content，
     *  每次 setText 都会 requestLayout 并沿视图树向上传播一次整树 measure。
     *  IP 与电量几乎不变、置信度变化也没那么快，值没变就不必设。 */
    private var lastIpText: String? = null
    private var lastBatteryText: String? = null
    private var lastConfText: String? = null

    /** 换绑视图后必须清空缓存：新 Activity 的控件是初始态，不能因"值未变"被跳过 */
    private fun resetUpdateCache() {
        lastConnectedState = -1
        lastBatteryVisible = -1
        lastBatteryFillPx = -1
        lastBatteryColor = Int.MIN_VALUE
        lastConnColor = Int.MIN_VALUE
        lastConfColor = Int.MIN_VALUE
        lastStatusDotColor = Int.MIN_VALUE
        lastStatusText = null
        lastIpText = null
        lastBatteryText = null
        lastConfText = null
        statusTarget = null
    }

    /** 绑定当前 Activity 的顶栏（界面无顶栏时自动解绑）
     *
     * @param onRelocalize 点击定位行的回调（进入标原点重定位流程）
     * @param onStatusClick 点击工作状态徽章的回调（非空闲时快速进入对应界面） */
    @android.annotation.SuppressLint("RepeatOnLifecycleWrongUsage")
    fun bind(
        activity: AppCompatActivity,
        onRelocalize: (() -> Unit)? = null,
        onStatusClick: ((StatusTarget) -> Unit)? = null
    ) {
        if (activity.findViewById<View>(R.id.top_bar_root) == null) {
            unbind()
            return
        }
        val robotName = activity.findViewById<TextView>(R.id.tvGlobalRobotName)
        val ip = activity.findViewById<TextView>(R.id.tvGlobalIp)
        val mapNameSep = activity.findViewById<View>(R.id.tvGlobalMapNameSep)
        val mapName = activity.findViewById<TextView>(R.id.tvGlobalMapName)
        val dot = activity.findViewById<View>(R.id.tvGlobalConnDot)
        val conn = activity.findViewById<TextView>(R.id.tvGlobalConn)
        val batteryChip = activity.findViewById<View>(R.id.llGlobalBattery)
        val batteryFill = activity.findViewById<View>(R.id.tvGlobalBatteryFill)
        val battery = activity.findViewById<TextView>(R.id.tvGlobalBattery)
        val statusChip = activity.findViewById<View>(R.id.llGlobalStatus)
        val statusDot = activity.findViewById<View>(R.id.tvGlobalStatusDot)
        val status = activity.findViewById<TextView>(R.id.tvGlobalStatus)
        val confChip = activity.findViewById<View>(R.id.llGlobalConf)
        val confDot = activity.findViewById<View>(R.id.tvGlobalConfDot)
        val conf = activity.findViewById<TextView>(R.id.tvGlobalConf)
        val overflowBtn = activity.findViewById<View>(R.id.btnGlobalOverflow)
        if (robotName == null || ip == null || mapNameSep == null || mapName == null ||
            dot == null || conn == null || batteryChip == null || batteryFill == null ||
            battery == null || statusChip == null || statusDot == null || status == null ||
            confChip == null || confDot == null || conf == null || overflowBtn == null
        ) {
            unbind()
            return
        }

        // ── 「⋯」溢出面板：内容不在 Activity 视图树里，需单独 inflate ──
        val popupView = LayoutInflater.from(activity)
            .inflate(R.layout.view_top_bar_overflow, null)
        val overflowClientCount = popupView.findViewById<TextView>(R.id.tvOverflowClientCount)
        val overflowRobotNoRow = popupView.findViewById<View>(R.id.overflowRowRobotNo)
        val overflowRobotNo = popupView.findViewById<TextView>(R.id.tvOverflowRobotNo)

        // 机器人名称静态配置（默认研磨机器人）；IP 显示实际连接地址，不能用常量
        robotName.text = robotName.context.getString(R.string.global_robot_name)
        ip.text = RobotManager.host
        // 当前地图名与右侧主徽章同一行显示
        mapNameSep.visibleIf(true)
        mapName.visibleIf(true)

        val v = Views(
            robotName, ip, mapNameSep, mapName, dot, conn, batteryChip, batteryFill, battery,
            statusChip, statusDot, status, confChip, confDot, conf,
            overflowBtn, overflowClientCount, overflowRobotNoRow, overflowRobotNo
        )
        views = v
        resetUpdateCache()
        updateMapName(RobotManager.formattedMapName)

        // 旧界面若还挂着上一个 Activity 的弹窗，先收掉
        overflowPopup?.dismiss()
        overflowPopup = PopupWindow(
            popupView,
            android.view.ViewGroup.LayoutParams.WRAP_CONTENT,
            android.view.ViewGroup.LayoutParams.WRAP_CONTENT,
            true
        ).apply {
            // 透明底 + 可聚焦：点面板外侧自动关闭
            setBackgroundDrawable(ColorDrawable(Color.TRANSPARENT))
            isOutsideTouchable = true
            elevation = 8f
        }

        overflowBtn.setOnClickListener {
            val popup = overflowPopup ?: return@setOnClickListener
            if (popup.isShowing) popup.dismiss()
            else popup.showAsDropDown(v.overflowBtn, 0, 0, Gravity.END)
        }

        // 顶栏定位徽章点击 → 标原点重定位（任意置信度都可点）
        confChip.setOnClickListener { onRelocalize?.invoke() }

        // 工作状态徽章点击 → 快速进入对应界面（仅非空闲态可点，可点态由 update() 维护）
        statusChip.isClickable = false
        statusChip.isFocusable = false
        statusChip.setOnClickListener {
            val target = statusTarget ?: return@setOnClickListener
            onStatusClick?.invoke(target)
        }

        job?.cancel()
        job = activity.lifecycleScope.launch {
            activity.repeatOnLifecycle(Lifecycle.State.STARTED) {
                // 当前地图名独立订阅：切图后立即刷新
                launch {
                    RobotManager.formattedMapNameFlow.collect { updateMapName(it) }
                }
                RobotState.stateFlow.collect { snap ->
                    update(snap)
                }
            }
        }
    }

    /** 解绑当前视图与协程 */
    fun unbind() {
        job?.cancel()
        job = null
        views = null
        overflowPopup?.dismiss()
        overflowPopup = null
    }

    /** 刷新当前地图名称文本（与右侧主徽章同一行） */
    private fun updateMapName(display: String?) {
        val v = views ?: return
        v.mapName.text = if (display.isNullOrEmpty()) {
            v.mapName.context.getString(R.string.map_name_none)
        } else {
            v.mapName.context.getString(R.string.map_name_current, display)
        }
    }

    private fun update(snap: RobotStateSnapshot) {
        val v = views ?: return
        val data = RobotState.latestData
        val colors = ThemeManager.currentColors

        // IP 跟随实际连接地址（设置里改地址后自动同步）
        if (RobotManager.host != lastIpText) {
            lastIpText = RobotManager.host
            v.ip.text = RobotManager.host
        }

        // 机器人编号：编号为空时整行隐藏（已移到「⋯」面板，不再占顶栏横向空间）
        // 注意：行标签已经是「编号」，这里只填纯值，不能再套「编号 %1$s」否则会显示两次
        val no = RobotState.deviceNo
        v.overflowRobotNo.text = no
        v.overflowRobotNoRow.visibleIf(no.isNotEmpty())

        // 客户端数（同理只填数字，行标签已写「客户端」）
        v.overflowClientCount.text = snap.clientCount.toString()

        // 连接状态：绿点+绿字 已连接 / 灰点+灰字 未连接
        val connectedState = if (snap.connected) 1 else 0
        if (connectedState != lastConnectedState) {
            lastConnectedState = connectedState
            v.connDot.setBackgroundResource(
                if (snap.connected) R.drawable.bg_conn_dot_on else R.drawable.bg_conn_dot_off
            )
            v.conn.text = v.conn.context.getString(
                if (snap.connected) R.string.conn_status_connected else R.string.conn_status_disconnected
            )
        }
        val connColor = if (snap.connected) colors.accentGreen else colors.textSecondary
        if (connColor != lastConnColor) {
            lastConnColor = connColor
            v.conn.setTextColor(connColor)
        }

        // 电量：电池填充条（36dp 框，内部可填充 34dp）+ 百分比
        // 三档色（与系统页电量仪表一致）：>50% 绿 / 20%~50% 橙 / ≤20% 红，断连置灰
        // 无电池数据（未连接 / BMS 未上报，soc 缺失或为 0）时整块隐藏徽章，避免出现"没有电池却有电量"的假读数
        val soc = data?.chassisFb?.bmsFb?.soc
        val hasBattery = snap.connected && (soc ?: 0) > 0
        val batteryVisible = if (hasBattery) 1 else 0
        if (batteryVisible != lastBatteryVisible) {
            lastBatteryVisible = batteryVisible
            v.batteryChip.visibleIf(hasBattery)
        }
        val fillPx = if (hasBattery) (v.battery.dp(34f) * (soc ?: 0) / 100f).toInt() else 0
        if (fillPx != lastBatteryFillPx) {
            lastBatteryFillPx = fillPx
            v.batteryFill.layoutParams = v.batteryFill.layoutParams.apply { width = fillPx }
        }
        val batteryText = if (hasBattery) Fmt.percent0(soc)
        else v.battery.context.getString(R.string.battery_placeholder)
        if (batteryText != lastBatteryText) {
            lastBatteryText = batteryText
            v.battery.text = batteryText
        }
        val batteryColor = when {
            !hasBattery -> colors.textSecondary
            else -> colors.socColor(soc ?: 0)
        }
        if (batteryColor != lastBatteryColor) {
            lastBatteryColor = batteryColor
            v.batteryFill.setBackgroundColor(batteryColor)
            v.battery.setTextColor(batteryColor)
        }

        // 定位置信度：顶栏常驻徽章，可点进标原点重定位
        val confDisp = if (snap.connected) GrinderUtils.ndtDisplay(data?.ndtConfidence) else null
        val confText = if (confDisp != null) {
            v.conf.context.getString(R.string.conf_status_value, confDisp.percent)
        } else {
            v.conf.context.getString(R.string.conf_status_pending)
        }
        if (confText != lastConfText) {
            lastConfText = confText
            v.conf.text = confText
        }
        // 文本色与圆点色同源，一个缓存同时管两处
        val confColor = confDisp?.color ?: colors.textSecondary
        if (confColor != lastConfColor) {
            lastConfColor = confColor
            v.conf.setTextColor(confColor)
            v.confDot.backgroundTintList = ColorStateList.valueOf(confColor)
        }

        // 工作状态：充电中（黄）/ 自愈中（橙）/ 建图（橙）/ 手动（青）/ 导航（绿）/
        // 路径中（紫，含作业暂停）/ 自动（绿）/ 空闲（灰）
        // 非空闲态附带跳转目标：点徽章直接进对应界面（建图→建图页，路径中/自动/导航→自动页，手动→遥控页）
        if (!snap.connected) {
            // 断连不等于空闲: 作业中断网时车可能还在跑, 把"路径中"翻成"空闲"是错的。
            // 这里只把徽章置灰 + 取消点击, 保留最后一次的状态文字; 从未收到过数据
            // (冷启动/刚换绑视图)时视图里本来就是 XML 默认的"空闲", 不必再写。
            if (colors.textSecondary != lastStatusDotColor) {
                lastStatusDotColor = colors.textSecondary
                v.statusDot.backgroundTintList = ColorStateList.valueOf(colors.textSecondary)
                v.status.setTextColor(colors.textSecondary)
            }
            setStatusTarget(v, null)
            return
        }
        val mode = data?.robotMode?.lowercase()
        // 作业期间(含暂停等继续) robot_mode 可能已回 idle, 但作业并没有结束 —— 只看
        // robotMode 会显示"空闲"。作业态一律显示"路径中", 自愈中单独标"自愈中"。
        val jobState = data?.jobState?.lowercase()
        val jobActive = jobState == "running" || jobState == "paused"
        val pauseCode = data?.pauseReason.orEmpty()
        val healing = jobActive && pauseCode.contains("loc_healing")
        // 第二个元素是 string 资源 id（不是字面中文），随系统语言解析
        val statusInfo: Triple<Int, Int, StatusTarget?> = when {
            RobotState.isCharging -> Triple(colors.accentYellow, R.string.work_status_charging, null)
            healing -> Triple(colors.accentOrange, R.string.work_status_healing, StatusTarget.AUTO)
            jobActive -> Triple(colors.accentPurple, R.string.work_status_job, StatusTarget.AUTO)
            mode == "mapping" -> Triple(colors.accentOrange, R.string.work_status_mapping, StatusTarget.SLAM)
            mode == "manual" -> Triple(colors.accentCyan, R.string.work_status_manual, StatusTarget.MANUAL)
            mode == "navigation" -> Triple(colors.accentGreen, R.string.work_status_navigation, StatusTarget.MAP)
            mode == "job" -> Triple(colors.accentPurple, R.string.work_status_job, StatusTarget.AUTO)
            mode == "auto" -> Triple(colors.accentGreen, R.string.work_status_auto, StatusTarget.AUTO)
            else -> Triple(colors.textSecondary, R.string.work_status_idle, null)
        }
        val dotColor = statusInfo.first
        val status = v.status.context.getString(statusInfo.second)
        if (dotColor != lastStatusDotColor) {
            lastStatusDotColor = dotColor
            v.statusDot.backgroundTintList = ColorStateList.valueOf(dotColor)
            v.status.setTextColor(dotColor)
        }
        // 「导航」与「自动」同色不同文本，所以文本要独立比较不能靠颜色缓存
        if (status != lastStatusText) {
            lastStatusText = status
            v.status.text = status
        }
        setStatusTarget(v, statusInfo.third)
    }

    /** 同步工作状态徽章的可点状态（空闲/未连接时不可点，无反馈也不吃触摸） */
    private fun setStatusTarget(v: Views, target: StatusTarget?) {
        if (target == statusTarget) return
        statusTarget = target
        v.statusChip.isClickable = target != null
        v.statusChip.isFocusable = target != null
    }
}
