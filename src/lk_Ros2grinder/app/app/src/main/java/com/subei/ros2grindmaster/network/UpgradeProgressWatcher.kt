package com.subei.ros2grindmaster.network

import android.app.Activity
import android.app.Dialog
import android.os.Handler
import android.os.Looper
import android.view.View
import android.widget.LinearLayout
import android.widget.ProgressBar
import android.widget.TextView
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.App
import com.subei.ros2grindmaster.data.model.UpdateStatusResponse
import com.subei.ros2grindmaster.widget.dialog.common.animateDialogIn
import com.subei.ros2grindmaster.widget.dialog.common.applyDialogBackground
import com.subei.ros2grindmaster.widget.dialog.common.bindDialogHeader
import com.subei.ros2grindmaster.widget.dialog.common.configureDialogWindow
import com.subei.ros2grindmaster.widget.manager.RobotManager
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.launch

/**
 * 主控升级进度监控器 — 单例（与 GlobalAlertWatcher 同一「全局弹窗」范式）
 *
 * 职责：接收主控**推送**来的升级状态（WS 的 upgrade_status 帧，见 RobotManager），
 * 升级进行中在**任意页面**弹出进度对话框，结束后转为结果态并给「确定」。
 * 跟随顶层 Activity（见 [App.currentActivity]），Activity 切换时销毁旧 Window、
 * 恢复后再在新 Activity 上重建。
 *
 * 三个要点：
 *  1. 后端只回**阶段文案**（无百分数字段），故 [stagePercents] 按阶段估算百分比，
 *     且只增不减（否则「校验→更新系统文件」之间的未知文案会让进度条倒退）。
 *  2. 升级末尾会重启主控 → WS 必然断开，此时**不能**当成「没在升级」而收掉弹窗，
 *     要显示「主控正在重启」继续等待（见 [start] 里对连接状态的订阅）。重启后的
 *     终态由重连时的连接初始帧补推（update.sh 把结果写在 /tmp，重启不丢）。
 *  3. 只在**观测到 `updating`** 后才跟踪（[tracking]）。否则升级完成重启后再进 App，
 *     每次连接都会补推的那一帧 `done` 会弹一个陈旧的「升级完成」。
 */
object UpgradeProgressWatcher {

    private const val PERCENT_DONE = 100

    private val scope = CoroutineScope(SupervisorJob() + Dispatchers.IO)
    /** 连接状态订阅（主控重启窗口内向用户维持「正在重启」提示） */
    private var connJob: Job? = null
    private val mainHandler = Handler(Looper.getMainLooper())

    /** 是否正处于升级中 —— GlobalAlertWatcher 借它抑制「机器人失联」弹窗（重启导致的断开是预期的） */
    @Volatile
    var isUpgrading: Boolean = false
        private set

    private var dialog: Dialog? = null
    private var dialogView: View? = null

    /** 已观测到本次升级的 updating（决定「陈旧的 done」是否该弹窗） */
    private var tracking = false
    /** 结果态已被用户关闭，同一轮升级不再重复弹 */
    private var resultDismissed = false
    private var percent = 0
    private var stage = ""
    private var finished = false
    private var failed = false

    /** 阶段文案 → 百分比：后端按顺序写 status，无百分比字段，故按阶段估算 */
    private val stagePercents = listOf(
        "下载" to 10,
        "校验" to 25,
        "解压" to 35,
        "更新系统文件" to 60,
        "重启" to 90,
    )

    /** 文案里的真实百分比（主控下包阶段会写「正在下载更新包... 42%」） */
    private val percentRe = Regex("""(\d{1,3})\s*%""")

    // ── 生命周期 ──

    fun start() {
        stop()
        // 升级进度由主控推（不再轮询 /update/status）；这里只订阅连接状态：
        // 升级末尾主控重启会把 WS 带走，窗口内维持「正在重启」提示而不是收掉弹窗。
        connJob = scope.launch {
            RobotManager.connectionState.collect { connected ->
                if (connected) return@collect
                mainHandler.post {
                    if (tracking && !resultDismissed && !finished) {
                        stage = "主控正在重启，等待连接恢复…"
                        showOrUpdate()
                    }
                }
            }
        }
    }

    fun stop() {
        connJob?.cancel()
        connJob = null
        mainHandler.post {
            dismissDialog()
            isUpgrading = false
            tracking = false
            resultDismissed = false
            finished = false
            failed = false
            percent = 0
            stage = ""
        }
    }

    /** Activity 恢复：升级中/结果未确认则在新 Activity 上重建弹窗 */
    fun onActivityResumed() {
        if (tracking && !resultDismissed) showOrUpdate()
    }

    /** Activity 暂停：销毁弹窗（Window 绑在旧 Activity 上），状态保留，恢复时重建 */
    fun onActivityPaused() {
        dismissDialog()
    }

    // ── 状态入口 ──

    /** 收到主控推来的升级状态（在 WS 消息线程上回调，内部切主线程） */
    fun onPush(update: UpdateStatusResponse?) {
        val status = update?.status.orEmpty()
        val message = update?.message.orEmpty()
        mainHandler.post { applyStatus(status, message) }
    }

    /**
     * 用户刚触发升级 —— 先给即时反馈，不等主控的第一帧。
     *
     * 脚本入口会先写一帧 `idle`、再写 `updating`（间隔极短），这段时间弹窗已经在，
     * 体验是连续的；[tracking] 提前置位也让紧接着的 `updating` 不必重新建窗。
     */
    fun onApplyTriggered() {
        mainHandler.post {
            tracking = true
            resultDismissed = false
            finished = false
            failed = false
            isUpgrading = true
            percent = 0
            stage = "正在触发升级…"
            showOrUpdate()
        }
    }

    /** 状态机（主线程） */
    private fun applyStatus(status: String, message: String) {
        when (status) {
            "updating" -> {
                // 新一轮升级：上一轮的「已完成」不适用，进度归零重算
                if (finished) percent = 0
                tracking = true
                resultDismissed = false
                finished = false
                failed = false
                isUpgrading = true
                percent = maxOf(percent, percentOf(message))
                stage = message.ifBlank { "正在升级…" }
                showOrUpdate()
            }
            "done" -> {
                if (!tracking || resultDismissed) {
                    isUpgrading = false
                    return
                }
                isUpgrading = false
                // 同一轮状态只会推一次（主控按变化推），但重连时连接初始帧会再补一帧
                // 停留在 done 的状态，故这里仍要只认第一次
                if (finished) return
                finished = true
                failed = false
                percent = PERCENT_DONE
                stage = message.ifBlank { "升级完成" }
                // 升级结束（成功/失败都一样）后刷新版本信息，让升级页与设置页拿到新版本号
                refreshVersionInfo()
                showOrUpdate()
            }
            "error", "rolled-back" -> {
                if (!tracking || resultDismissed) {
                    isUpgrading = false
                    return
                }
                isUpgrading = false
                if (finished) return
                finished = true
                failed = true
                stage = message.ifBlank { "升级失败" }
                refreshVersionInfo()
                showOrUpdate()
            }
            // idle / update-available / up-to-date / no-api 等：无升级在跑。
            // 注意 idle 也是脚本入口的过渡态（--apply 起手先写一帧 idle 再写 updating），
            // 但此处只清标志、不动弹窗，紧接着的 updating 会把标志置回来。
            else -> isUpgrading = false
        }
    }

    /**
     * 文案 → 进度；不认识的文案沿用当前值（不减）。
     *
     * 优先取文案里的**真实百分比**（主控下包阶段每秒写「正在下载更新包... 42%」），
     * 取不到才按阶段估算：下包占总时长的大头，只给固定 10% 会让人以为卡死。
     * 真实值只用于「下载」这一段，故折算进 5%~20% 区间 —— 后面还有校验/解压/更新系统文件/重启，
     * 直接透传 0~100 会让进度条在下载结束时就顶到 100%（外层是 maxOf 单调不减），
     * 后面几分钟的更新系统文件、重启全卡在 100% 上，比不显示更糟。
     */
    private fun percentOf(message: String): Int {
        percentRe.find(message)?.groupValues?.get(1)?.toIntOrNull()?.let {
            return 5 + it.coerceIn(0, 100) * 15 / 100
        }
        stagePercents.firstOrNull { message.contains(it.first) }?.let { return it.second }
        return percent
    }

    /** 升级结束后刷新版本信息（RobotManager.versionInfo → 升级页/设置页的版本号） */
    private fun refreshVersionInfo() {
        scope.launch { runCatching { RobotManager.refreshVersionInfo() } }
    }

    // ── 弹窗 ──

    private fun showOrUpdate() {
        val activity = currentActivity() ?: return
        val d = dialog ?: createDialog(activity).also { dialog = it }
        d.setCancelable(finished)
        bindContent()
        if (!d.isShowing) {
            runCatching { d.show() }
        }
    }

    private fun createDialog(activity: Activity): Dialog {
        val view = View.inflate(activity, R.layout.dialog_robot_upgrade, null)
        applyDialogBackground(view, activity)
        dialogView = view
        return Dialog(activity, R.style.ThemeOverlay_App_Dialog).apply {
            setCanceledOnTouchOutside(false)
            setContentView(view)
            // 宽度必须在 setContentView 之后设置，否则会被 Material Dialog 主题重置
            configureDialogWindow(this, activity)
            setOnShowListener { animateDialogIn(view) }
            // 返回键关闭（仅结果态可取消）后不再重复弹同一轮结果
            setOnCancelListener { resultDismissed = true }
            setOnDismissListener {
                dialog = null
                dialogView = null
            }
        }
    }

    private fun bindContent() {
        val view = dialogView ?: return
        bindDialogHeader(
            view,
            when {
                failed -> "❌"
                finished -> "✅"
                else -> "⬆️"
            },
            when {
                failed -> "升级失败"
                finished -> "升级完成"
                else -> "正在升级"
            }
        )
        view.findViewById<TextView>(R.id.tvUpgradePercent).text = "$percent%"
        view.findViewById<ProgressBar>(R.id.upgradeProgressBar).progress = percent
        view.findViewById<TextView>(R.id.tvUpgradeStage).text = stage
        view.findViewById<TextView>(R.id.tvUpgradeHint).text = when {
            failed -> "机器人已回滚到原版本，可继续正常使用"
            finished -> "版本号可能稍有延迟，可稍后重新连接查看"
            else -> "升级期间请勿断电或操作机器人"
        }
        view.findViewById<LinearLayout>(R.id.btnContainer).visibility =
            if (finished) View.VISIBLE else View.GONE
        view.findViewById<TextView>(R.id.btnUpgradeOk).setOnClickListener {
            resultDismissed = true
            dismissDialog()
        }
    }

    private fun dismissDialog() {
        try {
            dialog?.dismiss()
        } catch (_: Exception) {
        }
        dialog = null
        dialogView = null
    }

    private fun currentActivity(): Activity? {
        val activity = App.currentActivity ?: return null
        return if (!activity.isFinishing && !activity.isDestroyed) activity else null
    }
}
