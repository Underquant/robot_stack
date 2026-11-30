package com.subei.ros2grindmaster.ui.activity

import com.subei.ros2grindmaster.widget.dialog.SbConfirmDialog
import android.content.Context
import android.content.Intent
import android.os.Bundle
import android.view.View
import android.widget.TextView
import androidx.lifecycle.lifecycleScope
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseActivity
import com.subei.ros2grindmaster.data.model.LidarCalibProgress
import com.subei.ros2grindmaster.data.model.LidarCalibResult
import com.subei.ros2grindmaster.data.model.LidarCalibStatusData
import com.subei.ros2grindmaster.network.api.ApiResult
import com.subei.ros2grindmaster.widget.common.SbLidarCalibDialView
import com.subei.ros2grindmaster.widget.dialog.ActionFailDialog
import com.subei.ros2grindmaster.widget.dialog.common.CommonToast
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.util.onColor
import com.subei.sbtools.common.LogUtils
import kotlinx.coroutines.Job
import kotlinx.coroutines.delay
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import java.util.Locale

/**
 * 雷达纠偏标定（两步向导）— App 发起、后端全自动完成。
 *
 * 第一步（step=spin）：原地自转约一圈 → 最小二乘标 lidar_x / lidar_y，写 odom_offset.yaml
 * 第二步（step=straight）：开环直行约 3m（全程角速度恒 0）→ 标斜走角 crab_deg 与
 *   左右轮有效速度不匹配造成的偏航漂移率 curv_deg_per_m，写 grinder_1_6_1 并重启 path_follower
 *
 * 两步各自独立发起、各自独立结束；**顺序不可颠倒**（斜走角的解算要用已标对的 lidar_x 做
 * 交叉校验，且开环直行掺进转向指令就解不出 crab —— 详见后端 docstring）。
 *
 * 后端接口（见 robot-controller/app/services/lidar_offset_calib.py）：
 *   POST /api/v1/robot/lidar-offset-calib/start   发起（body {"step": "spin"|"straight"}）
 *   GET  /api/v1/robot/lidar-offset-calib/status  轮询进度与结果
 *   POST /api/v1/robot/lidar-offset-calib/abort   中止
 *
 * 本页只负责选步骤、发起、轮询进度、展示结果/失败原因。标定在服务端持续运行（离开本页
 * 不中断），回到本页会自动恢复进度显示。
 *
 * 页面结构：单张卡片 = 两步步骤条 + 阶段标题 + 图形区（自转表盘 / 直行距离 / 结果明细，
 * 三选一）+ 一行提示 + 操作行，不再需要上下滚动。
 */
class LidarCalibActivity : BaseActivity() {

    private lateinit var tvCalibPhase: TextView
    private lateinit var tvCalibNote: TextView
    private lateinit var dialCalib: SbLidarCalibDialView
    private lateinit var llStraight: View
    private lateinit var tvStraightDist: TextView
    private lateinit var tvStraightSub: TextView
    private lateinit var llResult: View
    private lateinit var tvResultHead: TextView
    private lateinit var tvResultBody: TextView
    private lateinit var tvCalibProgress: TextView
    private lateinit var tvCalibHint: TextView
    private lateinit var btnCalibStart: TextView
    private lateinit var btnCalibAbort: TextView
    private lateinit var stepCalibSpin: View
    private lateinit var stepCalibStraight: View
    private lateinit var tvStepSpinCircle: TextView
    private lateinit var tvStepSpinLabel: TextView
    private lateinit var tvStepStraightCircle: TextView
    private lateinit var tvStepStraightLabel: TextView

    private var pollJob: Job? = null

    /** 当前选中的步骤：空闲时可点击切换；运行中跟随后端下发的 step */
    private var curStep = STEP_SPIN

    /** 是否正在标定（运行中禁止切换步骤） */
    private var running = false

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_lidar_calib)
        setupTopBar("雷达纠偏标定")

        tvCalibPhase = findViewById(R.id.tvCalibPhase)
        tvCalibNote = findViewById(R.id.tvCalibNote)
        dialCalib = findViewById(R.id.dialCalib)
        llStraight = findViewById(R.id.llStraight)
        tvStraightDist = findViewById(R.id.tvStraightDist)
        tvStraightSub = findViewById(R.id.tvStraightSub)
        llResult = findViewById(R.id.llResult)
        tvResultHead = findViewById(R.id.tvResultHead)
        tvResultBody = findViewById(R.id.tvResultBody)
        tvCalibProgress = findViewById(R.id.tvCalibProgress)
        tvCalibHint = findViewById(R.id.tvCalibHint)
        btnCalibStart = findViewById(R.id.btnCalibStart)
        btnCalibAbort = findViewById(R.id.btnCalibAbort)
        stepCalibSpin = findViewById(R.id.stepCalibSpin)
        stepCalibStraight = findViewById(R.id.stepCalibStraight)
        tvStepSpinCircle = findViewById(R.id.tvStepSpinCircle)
        tvStepSpinLabel = findViewById(R.id.tvStepSpinLabel)
        tvStepStraightCircle = findViewById(R.id.tvStepStraightCircle)
        tvStepStraightLabel = findViewById(R.id.tvStepStraightLabel)

        btnCalibStart.setOnClickListener { confirmStart() }
        btnCalibAbort.setOnClickListener { abortCalib() }
        stepCalibSpin.setOnClickListener { selectStep(STEP_SPIN) }
        stepCalibStraight.setOnClickListener { selectStep(STEP_STRAIGHT) }

        applyStepTabs()
        showIdle()
    }

    override fun onResume() {
        super.onResume()
        // 回到本页：标定可能仍在后端进行（离开本页不中断），恢复进度显示
        refreshStatus()
    }

    override fun onDestroy() {
        pollJob?.cancel()
        super.onDestroy()
    }

    // ═══════════════════════════════════════════
    //  发起 / 中止
    // ═══════════════════════════════════════════

    /** 切换步骤（仅空闲时可用） */
    private fun selectStep(step: String) {
        if (step == curStep) return
        if (running) {
            CommonToast.show(this, "标定进行中，请先中止再切换步骤")
            return
        }
        curStep = step
        applyStepTabs()
        showIdle()
    }

    private fun confirmStart() {
        val straight = curStep == STEP_STRAIGHT
        SbConfirmDialog.show(
            context = this,
            title = if (straight) "开始第二步 · 直线直行标定" else "开始第一步 · 雷达偏移标定",
            message = if (straight) {
                "车将向前直行约 3 米（约 20 秒，全程不转向），期间会临时关闭停障。\n\n" +
                    "开始前请确认：\n" +
                    "· 车正前方至少 5 米空旷、无人无物（停障已关，不会自动刹车）\n" +
                    "· 车头朝向已摆正，且已完成定位\n" +
                    "· 上一轴（原地自转）已完成\n\n" +
                    "确定开始吗？"
            } else {
                "车将原地自转约一圈（约 30 秒），期间会临时关闭停障。\n\n" +
                    "开始前请确认：\n" +
                    "· 车周围 1 米内空旷、无人无物\n" +
                    "· 车处于空闲状态且已完成定位\n\n" +
                    "确定开始吗？"
            },
            confirmText = "开始"
        ) { startCalib() }
    }

    private fun startCalib() {
        val client = RobotManager.apiClient
        if (client == null) {
            CommonToast.show(this, "还没有连上机器人，请返回上一页重新连接")
            return
        }
        btnCalibStart.isEnabled = false
        btnCalibStart.text = "正在发起…"
        llResult.visibility = View.GONE

        lifecycleScope.launch {
            when (val r = client.startLidarOffsetCalib(curStep)) {
                is ApiResult.Success -> {
                    render(r.data)
                    if (r.data.running) startPolling()
                }
                is ApiResult.Error -> {
                    LogUtils.w("LidarCalib", "发起标定失败: ${r.message}")
                    resetStartButton()
                    ActionFailDialog.show(this@LidarCalibActivity, r.message, title = "发起失败")
                }
            }
        }
    }

    private fun abortCalib() {
        val client = RobotManager.apiClient ?: return
        btnCalibAbort.isEnabled = false
        lifecycleScope.launch {
            when (val r = client.abortLidarOffsetCalib()) {
                is ApiResult.Success -> render(r.data)
                is ApiResult.Error -> {
                    LogUtils.w("LidarCalib", "中止标定失败: ${r.message}")
                    CommonToast.show(this@LidarCalibActivity, "取消失败（${r.message}）")
                }
            }
            btnCalibAbort.isEnabled = true
        }
    }

    // ═══════════════════════════════════════════
    //  轮询
    // ═══════════════════════════════════════════

    private fun refreshStatus() {
        val client = RobotManager.apiClient ?: return
        lifecycleScope.launch {
            when (val r = client.fetchLidarOffsetCalibStatus()) {
                is ApiResult.Success -> {
                    render(r.data)
                    if (r.data.running) startPolling()
                }
                is ApiResult.Error -> LogUtils.w("LidarCalib", "查询标定状态失败: ${r.message}")
            }
        }
    }

    private fun startPolling() {
        pollJob?.cancel()
        val client = RobotManager.apiClient ?: return
        pollJob = lifecycleScope.launch {
            val deadline = System.currentTimeMillis() + POLL_TIMEOUT_MS
            while (isActive && System.currentTimeMillis() < deadline) {
                delay(POLL_INTERVAL_MS)
                when (val r = client.fetchLidarOffsetCalibStatus()) {
                    is ApiResult.Success -> {
                        render(r.data)
                        if (!r.data.running) return@launch
                    }
                    // 单次查询失败（网络抖动）不终止轮询，下一轮继续
                    is ApiResult.Error -> LogUtils.w("LidarCalib", "轮询标定状态失败: ${r.message}")
                }
            }
        }
    }

    // ═══════════════════════════════════════════
    //  渲染
    // ═══════════════════════════════════════════

    private fun render(data: LidarCalibStatusData) {
        // 运行中/刚结束时后端会带上本次 step，据此把步骤条切到对应那一步
        if ((data.step == STEP_SPIN || data.step == STEP_STRAIGHT) && data.step != curStep) {
            curStep = data.step
            applyStepTabs()
        }
        running = data.running
        val colors = ThemeManager.currentColors
        if (data.running) {
            showStepArea(data)
            btnCalibStart.visibility = View.GONE
            btnCalibAbort.visibility = View.VISIBLE
            btnCalibAbort.isEnabled = true
            tvCalibPhase.setTextColor(colors.textPrimary)
            tvCalibPhase.text = phaseTitle(data.phase)
            tvCalibNote.text = data.message.ifEmpty { "处理中…" }
            tvCalibHint.text = if (curStep == STEP_STRAIGHT) HINT_RUNNING_STRAIGHT else HINT_RUNNING
            return
        }

        // 不在运行：可能是 done / failed / idle
        resetStartButton()
        btnCalibAbort.visibility = View.GONE
        tvCalibHint.text = hintIdle()
        when (data.phase) {
            "done" -> showResult(data)
            "failed" -> showFailure(data.error.ifBlank { data.message.ifBlank { "标定失败" } })
            else -> showIdle(data.progress)
        }
    }

    /** 空闲态：图形区按当前步骤归零，并给出该步的准备说明 */
    private fun showIdle(p: LidarCalibProgress = LidarCalibProgress()) {
        val colors = ThemeManager.currentColors
        resetStartButton()
        btnCalibAbort.visibility = View.GONE
        tvCalibHint.text = hintIdle()
        tvCalibPhase.setTextColor(colors.textPrimary)
        tvCalibPhase.text = "准备就绪"
        tvCalibProgress.visibility = View.GONE
        if (curStep == STEP_STRAIGHT) {
            showStraightArea(0.0, 0.0, "点「开始标定」后车将向前直行约 3 米（约 20 秒）")
            tvCalibNote.text = "开环直行：解出斜走角与偏航漂移，写入 path_follower 前馈参数"
        } else {
            showDial(p)
            tvCalibNote.text = "点「开始标定」后车将原地自转约一圈（约 30 秒）"
        }
    }

    /** 运行中的图形区：自转画表盘、直行画行进距离 */
    private fun showStepArea(data: LidarCalibStatusData) {
        val p = data.progress
        if (curStep == STEP_STRAIGHT) {
            showStraightArea(p.distM, p.targetM, "开环直行中 · 全程不转向 · 请勿靠近车辆")
            // 只有直行阶段有里程/点数可看，其余阶段画面停在最后一帧
            if (data.phase == "straight") {
                tvCalibProgress.visibility = View.VISIBLE
                tvCalibProgress.text = straightProgressLine(p)
            } else {
                tvCalibProgress.visibility = View.GONE
            }
        } else {
            showDial(p)
            if (data.phase == "spinning") {
                tvCalibProgress.visibility = View.VISIBLE
                tvCalibProgress.text = progressLine(p)
            } else {
                tvCalibProgress.visibility = View.GONE
            }
        }
    }

    /** 图形区切到表盘（自转过程 / 空闲归零） */
    private fun showDial(p: LidarCalibProgress) {
        llResult.visibility = View.GONE
        llStraight.visibility = View.GONE
        dialCalib.visibility = View.VISIBLE
        dialCalib.update(
            turnDeg = p.turnDeg.toFloat(),
            targetDeg = p.targetDeg.toFloat(),
            yawDeg = p.yawDeg.toFloat(),
            buckets = p.buckets,
            sectorMin = p.sectorMin
        )
    }

    /** 图形区切到直行里程大字 */
    private fun showStraightArea(distM: Double, targetM: Double, sub: String) {
        llResult.visibility = View.GONE
        dialCalib.visibility = View.GONE
        llStraight.visibility = View.VISIBLE
        val target = if (targetM > 0.0) targetM else STRAIGHT_TARGET_M
        tvStraightDist.text = String.format(Locale.US, "%.2f / %.2f m", distM, target)
        tvStraightSub.text = sub
    }

    /** 图形区切到结果明细 */
    private fun showResultArea() {
        dialCalib.visibility = View.GONE
        llStraight.visibility = View.GONE
        llResult.visibility = View.VISIBLE
        tvCalibProgress.visibility = View.GONE
    }

    private fun showResult(data: LidarCalibStatusData) {
        val colors = ThemeManager.currentColors
        val res = data.result
        if (res == null) {
            showFailure("标定结束但未取到结果，请重试")
            return
        }
        val straight = res.step == STEP_STRAIGHT
        btnCalibStart.text = "重新标定"
        tvCalibPhase.setTextColor(colors.accentGreen)
        tvCalibPhase.text = when {
            !res.applied -> "标定完成，重启后生效"
            straight -> "第二步完成，斜走角与前馈已生效"
            else -> "第一步完成，雷达偏移已生效"
        }
        tvCalibNote.text = ""

        showResultArea()
        tvResultHead.setTextColor(if (res.applied) colors.accentGreen else colors.accentYellow)
        tvResultHead.text = if (res.applied) "标定结果（已生效）" else "标定结果（值已写入，待生效）"
        tvResultBody.text = if (straight) {
            buildStraightResultText(res, data.progress.elapsed)
        } else {
            buildResultText(res, data.progress.elapsed)
        }
        // 第一步做完，把下一步指出来（两步顺序不可颠倒）
        if (!straight) tvCalibHint.text = HINT_NEXT_STEP
    }

    private fun showFailure(message: String) {
        val colors = ThemeManager.currentColors
        btnCalibStart.text = "重新标定"
        tvCalibPhase.setTextColor(colors.accentRed)
        tvCalibPhase.text = "标定失败"
        tvCalibNote.text = ""

        showResultArea()
        tvResultHead.setTextColor(colors.accentRed)
        tvResultHead.text = "标定失败"
        tvResultBody.text = message
    }

    /**
     * 结果明细：新/旧偏移 + 变化量 + 拟合质量 + 采样统计 + 写盘结果。
     * 标签统一 4 个字，靠 `fmt` 固定 4 位小数对齐，便于逐行对照。
     */
    private fun buildResultText(res: LidarCalibResult, spinElapsed: Double): String = buildString {
        append("新偏移　lidar_x ").append(fmt(res.lidarX))
            .append("　lidar_y ").append(fmt(res.lidarY))
        if (res.oldLidarX != null && res.oldLidarY != null) {
            append("\n原偏移　lidar_x ").append(fmt(res.oldLidarX))
                .append("　lidar_y ").append(fmt(res.oldLidarY))
            append("\n变化量　Δx ").append(fmt(res.lidarX - res.oldLidarX))
                .append("　Δy ").append(fmt(res.lidarY - res.oldLidarY))
        }
        append("\n拟合残差　RMS ").append(fmt1(res.rmsMm)).append(" mm")
            .append("　·　鲁棒 ").append(fmt1(res.robustRmsMm)).append(" mm")
            .append("　·　内点 ").append(fmt0(res.robustInlierPct)).append("%")
        append("\n采样统计　").append(res.samples).append(" 点")
            .append("　·　覆盖 ").append(res.sectors).append("/").append(SECTORS).append(" 个方向")
            .append("　·　净转角 ").append(fmt0(res.turnDeg)).append("°")
        if (spinElapsed > 0) append("　·　自转用时 ").append(spinElapsed.toInt()).append(" 秒")
        if (res.center.size >= 2) {
            append("\n旋转中心　(").append(fmt(res.center[0])).append(", ")
                .append(fmt(res.center[1])).append(")")
        }
        if (res.applyDetail.isNotBlank()) {
            append("\n写盘结果　").append(res.applyDetail)
        }
    }

    /**
     * 第二步（直行）结果明细：斜走角前馈 + 偏航漂移前馈 + 直行质量。
     * 与第一步的 [buildResultText] 同样靠固定小数位对齐，便于逐行对照。
     */
    private fun buildStraightResultText(res: LidarCalibResult, straightElapsed: Double): String =
        buildString {
            append("斜走角　crab_deg ").append(fmt2s(res.crabDeg)).append("°")
            if (res.oldCrabDeg != null) {
                append("\n原斜走角　crab_deg ").append(fmt2s(res.oldCrabDeg))
                    .append("°　变化量 ").append(fmt2s(res.crabDeg - res.oldCrabDeg)).append("°")
            }
            append("\n偏航漂移　").append(fmt3s(res.curvDegPerM)).append(" °/m")
                .append("　≈ ").append(fmt(res.curvOmegaAtVx)).append(" rad/s")
                .append(" @ 0.15m/s")
            append("\n漂移前馈　curv_deg_per_m ")
            if (res.oldCurvDegPerM != null) {
                append(fmt3s(res.oldCurvDegPerM)).append(" → ")
            }
            append(fmt3s(res.curvDegPerM)).append(" °/m")
            append("\n直行统计　走了 ").append(fmt2(res.distM)).append(" m")
                .append("　·　采样 ").append(res.samples).append(" 点")
            if (straightElapsed > 0) append("　·　用时 ").append(straightElapsed.toInt()).append(" 秒")
            append("\n横向偏离　最大 ").append(fmt1(res.devMaxM * 1000)).append(" mm")
                .append("　·　中位 ").append(fmt1(res.devMedianM * 1000)).append(" mm")
            append("\n一致性　斜走角散布 ±").append(fmt2(res.crabSpreadDeg)).append("°")
                .append("　·　偏航峰峰 ").append(fmt2(res.yawPpDeg)).append("°")
            res.warnings.forEach { append("\n告警　　").append(it) }
            if (res.applyDetail.isNotBlank()) {
                append("\n写盘结果　").append(res.applyDetail)
            }
        }

    /** 自转过程小字：采样点数 · 已采够的方向数 · 用时 */
    private fun progressLine(p: LidarCalibProgress): String {
        val sb = StringBuilder("采样 ${p.samples} 点")
        if (p.buckets.isNotEmpty()) {
            val ready = p.buckets.count { it >= p.sectorMin.coerceAtLeast(1) }
            sb.append("　·　已采够 $ready/${p.buckets.size} 个方向")
        }
        sb.append("　·　用时 ${p.elapsed.toInt()} 秒")
        return sb.toString()
    }

    /** 直行过程小字：采样点数 · 用时 */
    private fun straightProgressLine(p: LidarCalibProgress): String =
        "采样 ${p.samples} 点　·　用时 ${p.elapsed.toInt()} 秒"

    /** 步骤条配色：当前步骤高亮，另一步置灰 */
    private fun applyStepTabs() {
        val colors = ThemeManager.currentColors
        val spin = curStep == STEP_SPIN
        val bgActive = R.drawable.bg_step_active
        val bgInactive = R.drawable.bg_step_inactive
        tvStepSpinCircle.setBackgroundResource(if (spin) bgActive else bgInactive)
        tvStepSpinCircle.setTextColor(if (spin) colors.accentCyan.onColor() else colors.textDim)
        tvStepSpinLabel.setTextColor(if (spin) colors.accentColor else colors.textDim)
        tvStepStraightCircle.setBackgroundResource(if (spin) bgInactive else bgActive)
        tvStepStraightCircle.setTextColor(if (spin) colors.textDim else colors.accentCyan.onColor())
        tvStepStraightLabel.setTextColor(if (spin) colors.textDim else colors.accentColor)
    }

    private fun hintIdle(): String =
        if (curStep == STEP_STRAIGHT) HINT_IDLE_STRAIGHT else HINT_IDLE

    private fun resetStartButton() {
        btnCalibStart.visibility = View.VISIBLE
        btnCalibStart.isEnabled = true
        btnCalibStart.text = "开始标定"
    }

    private fun phaseTitle(phase: String): String = when (phase) {
        "precheck" -> "前置检查…"
        "spinning" -> "正在原地自转…"
        "straight" -> "正在开环直行…"
        "solving" -> "正在求解…"
        "applying" -> "正在写入参数并重启…"
        else -> "处理中…"
    }

    private fun fmt(v: Double): String = String.format(Locale.US, "%+.4f", v)
    private fun fmt3s(v: Double): String = String.format(Locale.US, "%+.3f", v)
    private fun fmt2s(v: Double): String = String.format(Locale.US, "%+.2f", v)
    private fun fmt2(v: Double): String = String.format(Locale.US, "%.2f", v)
    private fun fmt1(v: Double): String = String.format(Locale.US, "%.1f", v)
    private fun fmt0(v: Double): String = String.format(Locale.US, "%.0f", v)

    companion object {
        /** 扇区数：与后端 lidar_offset_calib 的 8 个 45° 划分一致（仅用于显示） */
        private const val SECTORS = 8

        /** 步骤号：与后端 start(step) 的口径一致 */
        private const val STEP_SPIN = "spin"
        private const val STEP_STRAIGHT = "straight"

        /** 直行目标里程（米），仅用于后端未下发目标时的兜底显示 */
        private const val STRAIGHT_TARGET_M = 3.0

        private const val HINT_IDLE =
            "开始前请清空车周围 1 米 · 标定期间停障临时关闭 · 须处于空闲且已定位"
        private const val HINT_IDLE_STRAIGHT =
            "开始前请清空车前方 5 米 · 直行期间停障临时关闭 · 须处于空闲且已定位"
        private const val HINT_RUNNING = "标定中…请勿移动车辆、请勿离开本页 · 停障已临时关闭"
        private const val HINT_RUNNING_STRAIGHT =
            "直行中…请勿靠近车辆、请勿遮挡雷达 · 停障已临时关闭"
        private const val HINT_NEXT_STEP =
            "第一步已完成 · 可点上方「② 直线直行」继续标斜走角与偏航漂移"

        /** 轮询间隔：表盘指针按此频率刷新，500ms 兼顾顺滑与请求量（后端 20Hz 采点） */
        private const val POLL_INTERVAL_MS = 500L
        /** 轮询兜底超时：自转 75s / 直行 90s + 求解/重启，给足余量，避免后端卡死时无限轮询 */
        private const val POLL_TIMEOUT_MS = 180_000L

        @JvmStatic
        fun start(context: Context) {
            context.startActivity(Intent(context, LidarCalibActivity::class.java))
        }
    }
}
