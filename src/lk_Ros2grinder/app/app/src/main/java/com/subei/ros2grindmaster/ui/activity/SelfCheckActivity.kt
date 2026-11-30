package com.subei.ros2grindmaster.ui.activity

import android.app.Dialog
import android.content.ClipData
import android.content.ClipboardManager
import android.content.Context
import android.content.Intent
import android.content.res.ColorStateList
import android.os.Bundle
import android.view.LayoutInflater
import android.view.View
import android.widget.LinearLayout
import android.widget.TextView
import androidx.lifecycle.lifecycleScope
import com.google.android.material.card.MaterialCardView
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseActivity
import com.subei.ros2grindmaster.data.model.RobotState
import com.subei.ros2grindmaster.data.model.SelfCheckCategory
import com.subei.ros2grindmaster.data.model.SelfCheckData
import com.subei.ros2grindmaster.data.model.SelfCheckItem
import com.subei.ros2grindmaster.data.model.SelfCheckRepairAction
import com.subei.ros2grindmaster.data.model.SelfCheckRepairData
import com.subei.ros2grindmaster.network.MaintenanceWindow
import com.subei.ros2grindmaster.network.api.ApiClient
import com.subei.ros2grindmaster.network.api.ApiResult
import com.subei.ros2grindmaster.widget.dialog.CommonDialog
import com.subei.ros2grindmaster.widget.dialog.common.CommonToast
import com.subei.ros2grindmaster.widget.dialog.createLoadingDialog
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.sbtools.common.LogUtils
import kotlinx.coroutines.delay
import kotlinx.coroutines.launch

/**
 * 环境自检 — 一键检查通讯链路 / 传感器与底盘 / ROS 服务 / 站点数据与系统资源。
 *
 * 数据来自后端聚合端点 GET /api/v1/system/selfcheck（后端一次性采集，只读）。
 * 存在「需要处理」项时提供一键修复（POST /api/v1/system/selfcheck/repair）：先弹确认框
 * 说明会动到什么，再让后端按当前结论拉起缺失节点 / 重启车机通讯 / 必要时重启主控 / 清理旧
 * 日志，最后用后端随响应回传的复检结果刷新本页；若含重启主控则等重连后自动重新自检。
 */
class SelfCheckActivity : BaseActivity() {

    private lateinit var tvSummaryLevel: TextView
    private lateinit var tvSummaryElapsed: TextView
    private lateinit var tvSummaryCounts: TextView
    private lateinit var tvSummaryMeta: TextView
    private lateinit var llDeviceNo: LinearLayout
    private lateinit var tvDeviceNo: TextView
    private lateinit var tvSimulationBanner: TextView
    private lateinit var llCategories: LinearLayout
    private lateinit var llCopyIssues: LinearLayout
    private lateinit var tvCopyIssues: TextView
    private lateinit var btnRepair: TextView

    /** 最近一次自检取到的设备编号：修复结果只有自检数据没有编号，复检刷新时复用它 */
    private var deviceNo: String = ""

    private val inflater by lazy { LayoutInflater.from(this) }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_self_check)

        setupTopBar("环境自检")
        findViewById<View>(R.id.btnRefresh).apply {
            visibility = View.VISIBLE
            setOnClickListener { load() }
        }

        tvSummaryLevel = findViewById(R.id.tvSummaryLevel)
        tvSummaryElapsed = findViewById(R.id.tvSummaryElapsed)
        tvSummaryCounts = findViewById(R.id.tvSummaryCounts)
        tvSummaryMeta = findViewById(R.id.tvSummaryMeta)
        llDeviceNo = findViewById(R.id.llDeviceNo)
        tvDeviceNo = findViewById(R.id.tvDeviceNo)
        tvSimulationBanner = findViewById(R.id.tvSimulationBanner)
        llCategories = findViewById(R.id.llCategories)
        llCopyIssues = findViewById(R.id.llCopyIssues)
        tvCopyIssues = findViewById(R.id.tvCopyIssues)
        btnRepair = findViewById(R.id.btnRepair)
        btnRepair.setOnClickListener { confirmRepair() }
    }

    override fun onResume() {
        super.onResume()
        load()
    }

    // ═══════════════════════════════════════════
    //  取数与渲染
    // ═══════════════════════════════════════════

    private fun load() {
        val colors = ThemeManager.currentColors
        tvSummaryLevel.text = "正在检查，请稍候…"
        tvSummaryLevel.setTextColor(colors.textPrimary)
        tvSummaryElapsed.text = ""
        tvSummaryCounts.text = ""
        tvSummaryMeta.text = ""
        tvSummaryMeta.isClickable = false
        tvSummaryMeta.setOnClickListener(null)
        llDeviceNo.visibility = View.GONE
        llDeviceNo.setOnClickListener(null)
        llCopyIssues.visibility = View.GONE
        llCopyIssues.setOnClickListener(null)
        tvSimulationBanner.visibility = View.GONE
        resetRepairButton()
        btnRepair.visibility = View.GONE
        llCategories.removeAllViews()

        lifecycleScope.launch {
            val client = RobotManager.apiClient
            if (client == null) {
                showFailure("还没有连上机器人，请返回上一页重新连接后再试")
                return@launch
            }
            when (val result = client.fetchSelfCheck()) {
                is ApiResult.Success -> render(result.data, resolveDeviceNo(client, result.data.deviceNo))
                is ApiResult.Error -> {
                    LogUtils.w("SelfCheck", "自检请求失败: ${result.message}")
                    showFailure("没能取到检查结果（${result.message}）")
                }
            }
        }
    }

    /**
     * 取 15 位设备编号（DEVICE_NO）：
     * 自检接口的新字段优先，老后端没有该字段时退回看板统计接口的 device.no（同样是 15 位硬件编号）。
     */
    private suspend fun resolveDeviceNo(client: ApiClient, fromSelfCheck: String): String {
        if (fromSelfCheck.isNotEmpty()) return fromSelfCheck
        RobotState.deviceNo.takeIf { it.isNotEmpty() }?.let { return it }
        val stats = client.fetchDashboardStats()
        return when (stats) {
            is ApiResult.Success -> stats.data?.device?.no.orEmpty()
            is ApiResult.Error -> ""
        }
    }

    private fun showFailure(message: String) {
        val colors = ThemeManager.currentColors
        tvSummaryLevel.text = "检查没能完成"
        tvSummaryLevel.setTextColor(colors.accentRed)
        tvSummaryCounts.text = "$message，请确认网络后点右上角刷新重试"
        tvSummaryCounts.setTextColor(colors.textDim)
        // 连检查都没做成，谈不上修什么
        btnRepair.visibility = View.GONE
        // 取数失败也是一种「错误信息」：同样支持一键复制后发给技术支持
        showCopyPill("【环境自检】检查没能完成\n$message", "复制错误信息")
    }

    /**
     * 显示「复制错误信息」入口；text 为空（本次自检没有异常项）时隐藏。
     *
     * @param text 复制到剪贴板的完整文本
     * @param label 胶囊上的文案
     */
    private fun showCopyPill(text: String, label: String) {
        if (text.isBlank()) {
            llCopyIssues.visibility = View.GONE
            llCopyIssues.setOnClickListener(null)
            return
        }
        tvCopyIssues.text = label
        llCopyIssues.visibility = View.VISIBLE
        llCopyIssues.setOnClickListener {
            val clipboard = getSystemService(Context.CLIPBOARD_SERVICE) as ClipboardManager
            clipboard.setPrimaryClip(ClipData.newPlainText("self_check", text))
            CommonToast.show(this, "已复制错误信息")
        }
    }

    /** 需要复制的异常项：「异常」与「建议留意」两类（分类名 to 检查项） */
    private fun collectIssues(data: SelfCheckData): List<Pair<String, SelfCheckItem>> =
        data.categories.flatMap { category ->
            category.items
                .filter { it.status == "fail" || it.status == "warn" }
                .map { category.name to it }
        }

    /**
     * 组装错误信息文本：结论概览 + 逐条异常项（含实测值、说明、建议）。
     * 由 [collectIssues] 保证非空，供「复制错误信息」写入剪贴板。
     */
    private fun buildIssueText(
        issues: List<Pair<String, SelfCheckItem>>,
        data: SelfCheckData,
        deviceNo: String,
        levelText: String,
    ): String {
        val s = data.summary
        return buildString {
            append("【环境自检】").append(levelText).append("\n")
            if (deviceNo.isNotBlank()) append("设备编号 ").append(deviceNo).append("\n")
            append("检查时间 ").append(data.timestamp).append("\n")
            append("共检查 ").append(s.total).append(" 项 · 正常 ").append(s.pass)
                .append(" · 建议留意 ").append(s.warn).append(" · 需要处理 ").append(s.fail)
            if (s.skip > 0) append(" · 本次不适用 ").append(s.skip)
            issues.forEach { (categoryName, item) ->
                append("\n\n")
                append("[").append(if (item.status == "fail") "异常" else "留意").append("] ")
                append(categoryName).append(" / ").append(item.name)
                if (item.value.isNotBlank()) append("：").append(item.value)
                if (item.detail.isNotBlank()) append("\n说明：").append(item.detail)
                if (item.hint.isNotBlank()) append("\n建议：").append(item.hint)
            }
        }
    }

    private fun render(data: SelfCheckData, deviceNo: String) {
        val colors = ThemeManager.currentColors
        val s = data.summary
        this.deviceNo = deviceNo

        val levelText: String
        val levelColor: Int
        when (s.level) {
            "fail" -> {
                levelText = "有 ${s.fail} 项需要处理"
                levelColor = colors.accentRed
            }
            "warn" -> {
                levelText = "有 ${s.warn} 项建议留意"
                levelColor = colors.accentYellow
            }
            else -> {
                levelText = "全部检查通过"
                levelColor = colors.accentGreen
            }
        }
        tvSummaryLevel.text = levelText
        tvSummaryLevel.setTextColor(levelColor)

        tvSummaryElapsed.text = "用时 ${data.elapsedMs} 毫秒"

        tvSummaryCounts.text = buildString {
            append("共检查 ${s.total} 项 · 正常 ${s.pass} · 建议留意 ${s.warn} · 需要处理 ${s.fail}")
            if (s.skip > 0) append(" · 本次不适用 ${s.skip}")
        }
        tvSummaryCounts.setTextColor(colors.textSecondary)

        // 设备编号：15 位硬件编号（取不到就不显示，不用 device_id 之类的标识顶替）
        if (deviceNo.isBlank()) {
            llDeviceNo.visibility = View.GONE
            llDeviceNo.setOnClickListener(null)
        } else {
            tvDeviceNo.text = "设备编号 $deviceNo · 点击复制"
            llDeviceNo.visibility = View.VISIBLE
            llDeviceNo.setOnClickListener {
                val clipboard = getSystemService(Context.CLIPBOARD_SERVICE) as ClipboardManager
                clipboard.setPrimaryClip(ClipData.newPlainText("device_no", deviceNo))
                CommonToast.show(this, "已复制设备编号")
            }
        }
        tvSummaryMeta.text = "检查时间 ${data.timestamp}"
        tvSimulationBanner.visibility = if (data.simulation) View.VISIBLE else View.GONE

        // 错误信息：本次自检存在异常/留意项时提供一键复制（全部通过则隐藏入口）
        val issues = collectIssues(data)
        showCopyPill(
            text = if (issues.isEmpty()) "" else buildIssueText(issues, data, deviceNo, levelText),
            label = "复制错误信息（${issues.size} 项）",
        )

        // 一键修复只在有「需要处理」项时出现 —— 后端也只对 fail 项动手，没有 fail 就无事可做
        resetRepairButton()
        btnRepair.visibility = if (s.fail > 0) View.VISIBLE else View.GONE

        llCategories.removeAllViews()
        data.categories.forEach { addCategory(it) }
    }

    /** 单个分类：标题 + 卡片（卡片内逐项渲染，项间加分隔线） */
    private fun addCategory(category: SelfCheckCategory) {
        llCategories.addView(buildSectionHeader(category))

        val card = inflater.inflate(R.layout.item_selfcheck_card, llCategories, false) as MaterialCardView
        val content = card.findViewById<LinearLayout>(R.id.llCardContent)
        category.items.forEachIndexed { index, item ->
            if (index > 0) content.addView(buildDivider())
            content.addView(buildRow(item))
        }
        llCategories.addView(card)
    }

    private fun buildSectionHeader(category: SelfCheckCategory): View {
        val colors = ThemeManager.currentColors
        val header = inflater.inflate(R.layout.item_selfcheck_section, llCategories, false)
        header.findViewById<TextView>(R.id.tvSectionName).text = category.name

        val count = header.findViewById<TextView>(R.id.tvSectionCount)
        count.text = buildString {
            append("共 ${category.items.size} 项")
            if (category.fail > 0) append(" · 需处理 ${category.fail}")
            if (category.warn > 0) append(" · 留意 ${category.warn}")
        }
        count.setTextColor(
            when {
                category.fail > 0 -> colors.accentRed
                category.warn > 0 -> colors.accentYellow
                else -> colors.accentGreen
            }
        )
        return header
    }

    private fun buildRow(item: SelfCheckItem): View {
        val color = statusColor(item.status)
        val row = inflater.inflate(R.layout.item_selfcheck_row, llCategories, false)

        row.findViewById<View>(R.id.dotStatus).backgroundTintList = ColorStateList.valueOf(color)
        row.findViewById<TextView>(R.id.tvItemName).text = item.name

        val detail = row.findViewById<TextView>(R.id.tvItemDetail)
        detail.text = item.detail
        detail.visibility = if (item.detail.isNullOrBlank()) View.GONE else View.VISIBLE

        val hint = row.findViewById<TextView>(R.id.tvItemHint)
        hint.text = item.hint
        hint.visibility = if (item.hint.isNullOrBlank()) View.GONE else View.VISIBLE

        val value = row.findViewById<TextView>(R.id.tvItemValue)
        value.text = item.value
        value.setTextColor(color)
        return row
    }

    private fun buildDivider(): View = View(this).apply {
        layoutParams = LinearLayout.LayoutParams(
            LinearLayout.LayoutParams.MATCH_PARENT,
            resources.getDimensionPixelSize(R.dimen.divider_height).coerceAtLeast(1)
        )
        setBackgroundColor(ThemeManager.currentColors.cardBorder)
    }

    /** 状态色：通过=绿 / 警告=黄 / 异常=红 / 跳过=灰 */
    private fun statusColor(status: String): Int {
        val colors = ThemeManager.currentColors
        return when (status) {
            "pass" -> colors.accentGreen
            "warn" -> colors.accentYellow
            "fail" -> colors.accentRed
            else -> colors.textDim
        }
    }

    // ═══════════════════════════════════════════
    //  一键修复
    // ═══════════════════════════════════════════

    /** 复位修复按钮的文案与可点状态；显隐由调用方按当前结论决定 */
    private fun resetRepairButton() {
        btnRepair.isEnabled = true
        btnRepair.text = "一键修复"
    }

    /** 动手前的确认框：说清会动到什么、什么时候不该用（是否真有可修项由后端判定） */
    private fun confirmRepair() {
        val content = inflater.inflate(R.layout.dialog_self_check_repair, null)
        bindRepairContent(
            root = content,
            message = "将按本次检查结论自动处理：拉起已停掉的车机程序、重启通讯异常的车机、"
                + "必要时重启主控、清理旧日志释放磁盘空间。\n修复完成后会自动重新检查。",
            actions = emptyList(),
            warn = true,
        )
        CommonDialog.show(this) {
            title = "一键修复"
            this.content = content
            confirmText = "开始修复"
            onConfirm = {
                CommonDialog.dismiss()
                startRepair()
            }
        }
    }

    private fun startRepair() {
        btnRepair.isEnabled = false
        btnRepair.text = "正在修复…"
        // 修复会拉起车机程序、重启 ROS，必要时还会重启主控 —— 这些断开都是预期的，
        // 先开维护窗口压住「机器人失联」全局告警，别让它盖住本页的修复结果
        MaintenanceWindow.begin(REPAIR_REQUEST_TIMEOUT_MS + 15_000L)

        val progress = createLoadingDialog(this, "正在修复，请勿离开…")
        runCatching { progress.show() }

        lifecycleScope.launch {
            val client = RobotManager.apiClient
            if (client == null) {
                dismissQuietly(progress)
                MaintenanceWindow.end()
                resetRepairButton()
                CommonToast.show(this@SelfCheckActivity, "还没有连上机器人，请返回上一页重新连接")
                return@launch
            }
            when (val result = client.repairSelfCheck()) {
                is ApiResult.Success -> {
                    dismissQuietly(progress)
                    onRepairDone(result.data)
                }
                is ApiResult.Error -> {
                    dismissQuietly(progress)
                    LogUtils.w("SelfCheck", "一键修复失败: ${result.message}")
                    MaintenanceWindow.end()
                    resetRepairButton()
                    CommonToast.show(this@SelfCheckActivity, "修复没能完成（${result.message}）")
                }
            }
        }
    }

    private fun onRepairDone(data: SelfCheckRepairData) {
        resetRepairButton()
        showRepairResult(data)
        if (data.serviceRestart) {
            // 主控正在重启：本页等它回来再自动重新自检（期间维持维护窗口，压住失联告警）
            MaintenanceWindow.begin(DISCONNECT_WAIT_MS + RECONNECT_WAIT_MS + 20_000L)
            lifecycleScope.launch {
                val back = waitForReconnect()
                MaintenanceWindow.end()
                if (back) {
                    load()
                } else {
                    showFailure("主控重启后还是没能连上，请返回上一页重新连接后再试")
                }
            }
        } else {
            MaintenanceWindow.end()
            // 复检由后端随修复结果一并回传，直接刷新本页，省掉一次完整自检
            data.selfcheck?.let { render(it, deviceNo) } ?: load()
        }
    }

    /**
     * 等主控重启回来：先等它断开（一直没断说明其实没重启，最多等 [DISCONNECT_WAIT_MS] 就
     * 往下走），再等重连。返回是否已重新连上。
     */
    private suspend fun waitForReconnect(): Boolean {
        val disconnectBy = System.currentTimeMillis() + DISCONNECT_WAIT_MS
        while (RobotManager.isConnected && System.currentTimeMillis() < disconnectBy) delay(500)

        val reconnectBy = System.currentTimeMillis() + RECONNECT_WAIT_MS
        while (System.currentTimeMillis() < reconnectBy) {
            if (RobotManager.isConnected) return true
            delay(1_000)
        }
        return RobotManager.isConnected
    }

    /** 修复结果：一句结论 + 逐条处理结果（已执行 / 无需处理 / 失败） */
    private fun showRepairResult(data: SelfCheckRepairData) {
        val done = data.actions.count { it.status == "done" }
        val failed = data.actions.count { it.status == "fail" }
        val head = when {
            data.serviceRestart -> "已安排重启主控，连上后会自动重新检查"
            failed > 0 -> "有 $failed 项没能修好，建议复制错误信息发给我们排查"
            done > 0 -> "已修复 $done 项，下面的检查结果已更新"
            else -> "检查了一下，这次没有需要修复的问题"
        }
        val content = inflater.inflate(R.layout.dialog_self_check_repair, null)
        bindRepairContent(content, head, data.actions, warn = false)
        CommonDialog.show(this) {
            title = "修复结果"
            this.content = content
            confirmText = "知道了"
            onConfirm = { CommonDialog.dismiss() }
        }
    }

    /**
     * 填充修复对话框内容（确认态与结果态共用同一张布局）。
     * 结果行复用自检项的行布局：状态点颜色 = 处理结果，右侧胶囊 = 已执行/无需处理/失败。
     */
    private fun bindRepairContent(
        root: View,
        message: String,
        actions: List<SelfCheckRepairAction>,
        warn: Boolean,
    ) {
        root.findViewById<TextView>(R.id.tvRepairMessage).text = message
        root.findViewById<View>(R.id.tvRepairWarn).visibility = if (warn) View.VISIBLE else View.GONE

        val container = root.findViewById<LinearLayout>(R.id.llRepairActions)
        container.removeAllViews()
        container.visibility = if (actions.isEmpty()) View.GONE else View.VISIBLE

        val colors = ThemeManager.currentColors
        actions.forEach { action ->
            val color = when (action.status) {
                "done" -> colors.accentGreen
                "fail" -> colors.accentRed
                else -> colors.textDim
            }
            val row = inflater.inflate(R.layout.item_selfcheck_row, container, false)
            row.findViewById<View>(R.id.dotStatus).backgroundTintList = ColorStateList.valueOf(color)
            row.findViewById<TextView>(R.id.tvItemName).text = action.name

            val detail = row.findViewById<TextView>(R.id.tvItemDetail)
            detail.text = action.detail
            detail.visibility = if (action.detail.isBlank()) View.GONE else View.VISIBLE
            row.findViewById<View>(R.id.tvItemHint).visibility = View.GONE

            row.findViewById<TextView>(R.id.tvItemValue).apply {
                text = when (action.status) {
                    "done" -> "已执行"
                    "fail" -> "失败"
                    else -> "无需处理"
                }
                setTextColor(color)
            }
            container.addView(row)
        }
    }

    private fun dismissQuietly(dialog: Dialog) {
        runCatching { dialog.dismiss() }
    }

    companion object {
        /** 修复请求最长耗时（与 ApiClient.repairSelfCheck 的超时一致），维护窗口需盖住它 */
        private const val REPAIR_REQUEST_TIMEOUT_MS = 300_000L
        /** 等主控断开的时长：一直没断说明它其实没重启，不必干等 */
        private const val DISCONNECT_WAIT_MS = 20_000L
        /** 等主控重连的时长 */
        private const val RECONNECT_WAIT_MS = 120_000L

        @JvmStatic
        fun start(context: Context) {
            context.startActivity(Intent(context, SelfCheckActivity::class.java))
        }
    }
}