package com.subei.ros2grindmaster.network

import android.app.Activity
import android.app.Dialog
import android.content.Context
import android.content.Intent
import android.os.Handler
import android.os.Looper
import android.view.View
import android.view.ViewGroup
import android.widget.LinearLayout
import android.widget.ProgressBar
import android.widget.TextView
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.App
import com.subei.ros2grindmaster.widget.dialog.common.animateDialogIn
import com.subei.ros2grindmaster.widget.dialog.common.applyDialogBackground
import com.subei.ros2grindmaster.widget.dialog.common.bindDialogHeader
import com.subei.ros2grindmaster.widget.dialog.common.configureDialogWindow
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.ros2grindmaster.widget.manager.WifiIdentity
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.launch

/**
 * 全局告警监控器 — 单例
 *
 * 每种告警类型各自维护一个单实例 Dialog Window，但每次 show 时重建 content view 保证数据最新。
 * 同一时间只显示优先级最高的告警，高优先级覆盖低优先级，高优先级清除后低优先级恢复显示。
 * 用户主动关闭的告警会从 activeEvents 中移除，不再恢复。
 */
object GlobalAlertWatcher {

    private var watcherJob: Job? = null
    /** 监控协程作用域（同 RobotManager 的写法：SupervisorJob 使子协程失败不牵连其它） */
    private val scope = CoroutineScope(SupervisorJob() + Dispatchers.IO)
    private var currentAlertType: AlertType = AlertType.NONE
    private var pendingEvent: GlobalAlertBus.AlertEvent? = null
    /** 记录当前弹窗对应的原始事件，用于 Activity 切换后恢复 */
    private var lastShownEvent: GlobalAlertBus.AlertEvent? = null

    /** 各类型单例 Dialog 缓存（Window 复用，但 content 每次 rebuild） */
    private val dialogCache = hashMapOf<AlertType, Dialog>()
    /** 记录当前活跃的告警事件（被高优先级覆盖的也属于活跃，用户主动关闭的会被移除） */
    private val activeEvents = hashMapOf<AlertType, GlobalAlertBus.AlertEvent>()

    /** 告警类型枚举（优先级从高到低） */
    private enum class AlertType {
        NONE, ROBOT_DISCONNECTED, ROBOT_FAULT, ROBOT_STATUS_ABNORMAL
    }

    /** 启动全局告警监控 */
    fun start(context: Context) {
        stop()
        watcherJob = scope.launch {
            GlobalAlertBus.events.collect { event ->
                Handler(Looper.getMainLooper()).post {
                    handleEvent(event)
                }
            }
        }
    }

    /** 停止全局告警监控 */
    fun stop() {
        watcherJob?.cancel()
        watcherJob = null
        dismissAll()
        pendingEvent = null
    }

    /** Activity 恢复时，如果有待显示的告警则显示 */
    fun onActivityResumed(activity: Activity) {
        pendingEvent?.let { event ->
            pendingEvent = null
            handleEvent(event)
        }
    }

    /** Activity 暂停时，销毁所有缓存 Dialog 并保存原始事件用于恢复 */
    fun onActivityPaused() {
        if (currentAlertType != AlertType.NONE || activeEvents.isNotEmpty()) {
            pendingEvent = lastShownEvent
            dismissAll()
        }
    }

    /** 处理告警事件 */
    private fun handleEvent(event: GlobalAlertBus.AlertEvent) {
        when (event) {
            is GlobalAlertBus.AlertEvent.Disconnected -> {
                // 升级末尾主控会重启，此时断开是预期行为，由升级进度弹窗统一呈现，
                // 否则会在进度弹窗之上再压一个「机器人失联」。
                // 「一键修复」同理（见 MaintenanceWindow）：它没有全局进度弹窗，但页面自己
                // 在显示修复结果，也不该被失联弹窗盖住。
                if (UpgradeProgressWatcher.isUpgrading || MaintenanceWindow.active) return
                // 断开后若已切到别的 WiFi：机器人已不在当前网段，自动重连无意义，直接回登录页
                if (WifiIdentity.hasSwitchedWifi(App.instance)) {
                    val activity = getActivity()
                    if (activity != null) {
                        goToLogin(activity)
                    } else {
                        // 当前没有可用的 Activity，暂存事件，等界面恢复后在 onActivityResumed 重新判定
                        pendingEvent = event
                    }
                    return
                }
                activeEvents[AlertType.ROBOT_DISCONNECTED] = event
                showAlertIfHigherPriority(AlertType.ROBOT_DISCONNECTED, event) { activity ->
                    buildDisconnectedView(activity, event.reason)
                }
            }
            GlobalAlertBus.AlertEvent.Reconnected -> {
                // 连接成功：把当时所在的 WiFi 记为判定基准，用于断开时判断是否换了网
                WifiIdentity.rememberConnectedWifi(App.instance)
                activeEvents.remove(AlertType.ROBOT_DISCONNECTED)
                clearAlert(AlertType.ROBOT_DISCONNECTED)
                pendingEvent = null
            }
            is GlobalAlertBus.AlertEvent.FaultDetected -> {
                activeEvents[AlertType.ROBOT_FAULT] = event
                showAlertIfHigherPriority(AlertType.ROBOT_FAULT, event) { activity ->
                    buildFaultView(activity, event.errors)
                }
            }
            GlobalAlertBus.AlertEvent.FaultCleared -> {
                activeEvents.remove(AlertType.ROBOT_FAULT)
                clearAlert(AlertType.ROBOT_FAULT)
            }
            is GlobalAlertBus.AlertEvent.RobotStatusAbnormal -> {
                activeEvents[AlertType.ROBOT_STATUS_ABNORMAL] = event
                showAlertIfHigherPriority(AlertType.ROBOT_STATUS_ABNORMAL, event) { activity ->
                    buildStatusAbnormalView(activity, event.status, event.reason)
                }
            }
            GlobalAlertBus.AlertEvent.RobotStatusNormal -> {
                activeEvents.remove(AlertType.ROBOT_STATUS_ABNORMAL)
                clearAlert(AlertType.ROBOT_STATUS_ABNORMAL)
            }
        }
    }

    // ── 单实例 Dialog 核心逻辑 ──

    /**
     * 如果新告警优先级比当前更高，则显示新的；否则忽略。
     * 同类型已在显示时也忽略（避免重复弹出）。
     */
    private fun showAlertIfHigherPriority(
        type: AlertType,
        event: GlobalAlertBus.AlertEvent,
        viewBuilder: (Activity) -> View
    ) {
        val activity = getActivity() ?: run {
            pendingEvent = event
            return
        }
        if (currentAlertType == type) return
        if (currentAlertType.priority >= type.priority && currentAlertType != AlertType.NONE) return

        if (currentAlertType != AlertType.NONE) {
            dialogCache[currentAlertType]?.hide()
        }

        val dialog = getOrCreateDialog(activity, type, viewBuilder)
        dialog.show()
        currentAlertType = type
        lastShownEvent = event
    }

    /**
     * 清除指定告警；如果是当前显示的，则隐藏并显示下一个优先级最高的活跃告警。
     * 恢复时用 getOrCreateDialog 重建 content view，保证数据最新。
     */
    private fun clearAlert(type: AlertType) {
        if (currentAlertType != type) {
            dialogCache.remove(type)?.dismiss()
            return
        }
        dialogCache[type]?.hide()
        dialogCache.remove(type)?.dismiss()

        val nextType = findNextHighestActive()
        if (nextType != null) {
            val nextEvent = activeEvents[nextType] ?: return
            val activity = getActivity() ?: return
            val dialog = getOrCreateDialog(activity, nextType) { act ->
                buildViewForEvent(act, nextEvent)
            }
            dialog.show()
            currentAlertType = nextType
            lastShownEvent = nextEvent
        } else {
            currentAlertType = AlertType.NONE
            lastShownEvent = null
        }
    }

    /**
     * 根据缓存的 AlertEvent 重建对应的 view。
     * 用于 clearAlert 恢复低优先级告警时保证数据新鲜。
     */
    private fun buildViewForEvent(activity: Activity, event: GlobalAlertBus.AlertEvent): View {
        return when (event) {
            is GlobalAlertBus.AlertEvent.Disconnected ->
                buildDisconnectedView(activity, event.reason)
            is GlobalAlertBus.AlertEvent.FaultDetected ->
                buildFaultView(activity, event.errors)
            is GlobalAlertBus.AlertEvent.RobotStatusAbnormal ->
                buildStatusAbnormalView(activity, event.status, event.reason)
            else -> throw IllegalStateException("Unexpected event for view rebuild: $event")
        }
    }

    /**
     * 获取或创建指定类型的 Dialog。
     * Window 复用缓存，但每次调用都会用 viewBuilder 重建 content view，保证数据最新。
     */
    private fun getOrCreateDialog(
        activity: Activity,
        type: AlertType,
        viewBuilder: (Activity) -> View
    ): Dialog {
        val view = viewBuilder(activity)
        applyDialogBackground(view, activity)

        val existing = dialogCache[type]
        if (existing != null) {
            existing.setContentView(view)
            return existing
        }

        val dialog = Dialog(activity, R.style.ThemeOverlay_App_Dialog).apply {
            setCancelable(false)
            setCanceledOnTouchOutside(false)
            setContentView(view)
            // 宽度必须在 setContentView 之后设置，否则会被 Material Dialog 主题重置
            configureDialogWindow(this, activity)
            setOnShowListener { animateDialogIn(view) }
        }
        dialogCache[type] = dialog
        return dialog
    }

    /**
     * 用户主动关闭当前弹窗，从 activeEvents 中移除，不再被恢复。
     * 然后触发 clearAlert 以显示下一个最高优先级告警。
     */
    private fun dismissCurrentAndRestore() {
        val type = currentAlertType
        if (type == AlertType.NONE) return
        activeEvents.remove(type)
        clearAlert(type)
    }

    /** 查找当前活跃的告警中优先级最高的（排除当前显示的） */
    private fun findNextHighestActive(): AlertType? {
        return activeEvents.keys
            .filter { it != currentAlertType }
            .maxByOrNull { it.priority }
    }

    /** 销毁所有缓存的 Dialog */
    private fun dismissAll() {
        dialogCache.values.forEach { dialog ->
            try { dialog.dismiss() } catch (_: Exception) {}
        }
        dialogCache.clear()
        activeEvents.clear()
        currentAlertType = AlertType.NONE
        lastShownEvent = null
    }

    // ── 获取当前 Activity，没有则存储 pendingEvent ──

    private fun getActivity(): Activity? {
        val activity = App.currentActivity
        if (activity != null && !activity.isFinishing && !activity.isDestroyed) {
            return activity
        }
        return null
    }

    /** 回登录页重新连接（清空返回栈，避免退回已失效的主页） */
    private fun goToLogin(activity: Activity) {
        val intent = Intent(activity, Class.forName("com.subei.ros2grindmaster.ui.activity.MyLoginActivity"))
        intent.addFlags(Intent.FLAG_ACTIVITY_NEW_TASK or Intent.FLAG_ACTIVITY_CLEAR_TASK)
        activity.startActivity(intent)
    }

    // ── 各类弹窗视图构建 ──

    private fun buildDisconnectedView(activity: Activity, reason: String): View {
        val view = View.inflate(activity, R.layout.dialog_robot_connect_loading, null)
        bindDialogHeader(view, "❌", "机器人失联")
        view.findViewById<ProgressBar>(R.id.progressBar)?.visibility = View.GONE
        view.findViewById<TextView>(R.id.tvStatus)?.text = "机器人已失联，请检查网络"
        view.findViewById<TextView>(R.id.tvDetail)?.text = "${RobotManager.host}:${RobotManager.port}"
        view.findViewById<LinearLayout>(R.id.btnContainer)?.visibility = View.VISIBLE

        view.findViewById<TextView>(R.id.btnRetry)?.setOnClickListener {
            RobotManager.connect()
            dismissCurrentAndRestore()
        }
        view.findViewById<TextView>(R.id.btnSwitchRobot)?.setOnClickListener {
            goToLogin(activity)
            dismissCurrentAndRestore()
        }
        return view
    }

    private fun buildFaultView(activity: Activity, errors: List<com.subei.ros2grindmaster.data.model.ErrorItem>): View {
        val view = View.inflate(activity, R.layout.dialog_fault, null)
        val message = buildString {
            append("机器人检测到以下故障：\n\n")
            errors.forEachIndexed { index, item ->
                append("${index + 1}. ${item.name}")
                if (item.message.isNotEmpty()) append(": ${item.message}")
                append("\n")
            }
        }
        view.findViewById<TextView>(R.id.tvFaultMessage)?.text = message.trimEnd()
        view.findViewById<TextView>(R.id.btnFaultConfirm)?.setOnClickListener {
            dismissCurrentAndRestore()
        }
        return view
    }

    private fun buildStatusAbnormalView(activity: Activity, status: String, reason: String?): View {
        val view = View.inflate(activity, R.layout.dialog_robot_connect_loading, null)
        bindDialogHeader(view, "⚠️", "机器人状态异常")
        view.findViewById<ProgressBar>(R.id.progressBar)?.visibility = View.GONE
        view.findViewById<TextView>(R.id.tvStatus)?.text = status
        view.findViewById<TextView>(R.id.tvDetail)?.text = reason ?: ""
        view.findViewById<LinearLayout>(R.id.btnContainer)?.visibility = View.VISIBLE

        view.findViewById<TextView>(R.id.btnRetry)?.text = "重新连接"
        view.findViewById<TextView>(R.id.btnRetry)?.setOnClickListener {
            RobotManager.connect()
            dismissCurrentAndRestore()
        }
        view.findViewById<TextView>(R.id.btnSwitchRobot)?.text = "更换机器人"
        view.findViewById<TextView>(R.id.btnSwitchRobot)?.setOnClickListener {
            goToLogin(activity)
            dismissCurrentAndRestore()
        }
        return view
    }

    /** 优先级扩展属性（数值越大优先级越高） */
    private val AlertType.priority: Int
        get() = when (this) {
            AlertType.NONE -> 0
            AlertType.ROBOT_STATUS_ABNORMAL -> 1
            AlertType.ROBOT_FAULT -> 2
            AlertType.ROBOT_DISCONNECTED -> 3
        }
}
