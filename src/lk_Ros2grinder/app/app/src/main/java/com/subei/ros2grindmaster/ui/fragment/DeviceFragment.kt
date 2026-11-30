package com.subei.ros2grindmaster.ui.fragment

import android.annotation.SuppressLint
import android.os.Bundle
import android.view.LayoutInflater
import android.view.View
import android.view.ViewGroup
import androidx.lifecycle.lifecycleScope
import androidx.swiperefreshlayout.widget.SwipeRefreshLayout
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseFragment
import com.subei.ros2grindmaster.data.model.DashboardStatsData
import com.subei.ros2grindmaster.data.model.RobotState
import com.subei.ros2grindmaster.databinding.FragmentDeviceBinding
import com.subei.ros2grindmaster.network.api.ApiResult
import com.subei.ros2grindmaster.ui.activity.MainActivity
import com.subei.ros2grindmaster.utils.Fmt
import com.subei.ros2grindmaster.widget.dialog.common.resolveThemeColor
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.util.collectLatestWhileVisible
import com.subei.ros2grindmaster.widget.util.rollTo
import kotlinx.coroutines.delay
import kotlinx.coroutines.launch
import java.util.Calendar
import kotlin.math.roundToInt

/**
 * 研磨机首页（看板）- 统计报表风格（对照设计图 01 看板.png）
 *
 * 结构：
 * - 顶栏：IP/连接/模式 + 磨盘转速/功率指标 + 运行/电量/客户端
 * - 4 大统计卡：开机时间 | 净工效 | 昨日作业时长 | 昨日开机时长
 * - 中部：左=开机统计图 | 右=昨日作业时长/今日开机时长
 * - 下部：左=作业面积趋势图 | 右=占比进度 + 今日作业/开机时长
 *
 * 数据源：
 * - 统计类数值（开机时长/净工效/占比）来自后端统计接口 GET /api/v1/statistics/dashboard
 *   （进入页面时刷新 + 下拉刷新；接口未返回时统一显示占位符，不展示演示值）
 * - 顶栏/磨盘/作业面积为实时数据（RobotState + WS 推送 vfd/region_stats）
 */
class DeviceFragment : BaseFragment() {

    private var _binding: FragmentDeviceBinding? = null
    private val binding get() = _binding!!

    private val robotApi get() = RobotManager.apiClient

    // 最近一次趋势数据缓存（主题切换后重绘图表用）
    private var lastTrendDates: List<String> = emptyList()
    private var lastBootTrend: List<Float> = emptyList()
    private var lastAreaTrend: List<Float> = emptyList()

    // 上一拍作业状态（用于识别「作业结束」边沿）
    private var lastJobState = "idle"

    override fun onCreateView(
        inflater: LayoutInflater,
        container: ViewGroup?,
        savedInstanceState: Bundle?
    ): View {
        _binding = FragmentDeviceBinding.inflate(inflater, container, false)
        return binding.root
    }

    override fun onViewCreated(view: View, savedInstanceState: Bundle?) {
        super.onViewCreated(view, savedInstanceState)
        initUiDefaults()
        setupCardActions()
        // 下拉刷新（不做定时轮询）；进度圈取当前主题强调色
        binding.swipeRefresh.setColorSchemeColors(resolveThemeColor(requireContext(), R.attr.sb_accent_cyan))
        binding.swipeRefresh.setOnRefreshListener {
            loadDashboardStats()
        }
        // 内容已滚动时禁止下拉刷新（避免浏览趋势图时误触）
        binding.swipeRefresh.setOnChildScrollUpCallback { _, _ ->
            binding.incBox7.contentScroll.scrollY > 0
        }
        // 主题切换后刷新图表颜色
        ThemeManager.addChangeListener(themeListener)
        // 作业结束时后端才把本次时长/面积计入当日统计：订阅状态流，跑完自动刷新一次。
        // 本页常驻 STARTED：隐藏时跳过（见 FlowExt 注释）；切回可见时的刷新由 onHiddenChanged 兜底。
        RobotState.stateFlow.collectLatestWhileVisible(viewLifecycleOwner, this) { detectJobFinished() }
    }

    override fun onDestroyView() {
        ThemeManager.removeChangeListener(themeListener)
        super.onDestroyView()
        _binding = null
    }

    /** 主题变化：以当前主题色重绘趋势图表 */
    private val themeListener = {
        if (lastTrendDates.size >= 2) {
            val accent = ThemeManager.currentColors.accentCyan
            binding.incBox5.chartBootTrend.setData(lastTrendDates, lastBootTrend, accent)
            binding.incBox6.chartAreaTrend.setData(lastTrendDates, lastAreaTrend, accent)
        }
    }

    // ───────────────────────────────────────────────
    // 初始化 UI（接口成功前只显示占位符，避免把演示数据误当成现场数据）
    // ───────────────────────────────────────────────
    @SuppressLint("SetTextI18n")
    private fun initUiDefaults() {
        binding.incBox1.tvBootTime.text = "--"
        binding.incBox2.tvNetEff.text = "--"

        binding.incBox3.tvYestWorkTime.text = "--"
        binding.incBox3.pbYestWorkRatio.progress = 0
        binding.incBox3.tvYestWorkRatio.text = "--"

        binding.incBox4.tvYestBootTime.text = "--"
        binding.incBox4.pbYestBootRatio.progress = 0
        binding.incBox4.tvYestBootRatio.text = "--"

        binding.incBox5.tvTodayBootTime.text = getString(R.string.device_today_boot, "--")

        binding.incBox6.tvYestArea.text = "--"
        binding.incBox6.tvTodayAreaBig.text = "--"

        binding.incBox7.pbWorkRatio.progress = 0
        binding.incBox7.tvWorkRatio.text = "--"
        binding.incBox7.pbBootRatio.progress = 0
        binding.incBox7.tvBootRatio.text = "--"
        binding.incBox7.pbAllRatio.progress = 0
        binding.incBox7.tvAllRatio.text = "--"

        binding.incBox7.tvWorkDurRow.setValue("--")
        binding.incBox7.tvBootDurRow.setValue("--")
        // 统计接口的首次拉取交给 onResume；失败时保持占位符。
    }

    override fun onResume() {
        super.onResume()
        // 回前台时刷新：作业完成后统计才落账，不刷新会一直显示进入页面时的旧值。
        // 页面被 hide 时不刷（hide 不改变生命周期，onResume 仍会触发），交给 onHiddenChanged。
        if (!isHidden) loadDashboardStats()
    }

    override fun onHiddenChanged(hidden: Boolean) {
        super.onHiddenChanged(hidden)
        // 底部标签页用 hide/show 切换（不走 onResume），切回看板时同样刷新
        if (!hidden) loadDashboardStats()
    }

    // ───────────────────────────────────────────────
    // 看板统计接口（GET /api/v1/statistics/dashboard）
    // ───────────────────────────────────────────────

    /**
     * 作业结束边沿检测：job_state 由 running/paused 回 idle。
     *
     * 当日统计是「作业完成时一次性落账」（sweep_record 收尾时累加），作业期间看板数值不动，
     * 若一直停在看板页不切页就会一直显示作业前的旧值 —— 这里补一次自动刷新。
     * 未跑完就结束（abort）时刷新无害：统计没变，只是多拉一次接口。
     */
    private fun detectJobFinished() {
        val js = RobotState.latestData?.jobState ?: "idle"
        val prev = lastJobState
        lastJobState = js
        if (js != "idle" || (prev != "running" && prev != "paused")) return
        // 后端按 1s 节拍收尾并写库，稍等再拉，避免抢在统计落账之前
        viewLifecycleOwner.lifecycleScope.launch {
            delay(1500)
            loadDashboardStats()
        }
    }

    private fun loadDashboardStats() {
        viewLifecycleOwner.lifecycleScope.launch {
            try {
                val result = robotApi?.fetchDashboardStats()
                if (result is ApiResult.Success && result.data != null) {
                    applyDashboardStats(result.data)
                }
            } finally {
                // 下拉刷新请求结束（无论成败）都关闭刷新动画
                binding.swipeRefresh.isRefreshing = false
            }
        }
    }

    @SuppressLint("SetTextI18n")
    private fun applyDashboardStats(d: DashboardStatsData) {
        // 设备信息（编号写入全局缓存，顶栏机器人编号据此显示）
        if (d.device.no.isNotEmpty()) {
            RobotState.setDeviceNo(d.device.no)
        }

        // ── 4 大统计卡（数值类用滚动动画；时长类结构复杂直接设置） ──
        val sum = d.summary
        val yst = sum.yesterday
        if (sum.bootTime.isNotEmpty()) binding.incBox1.tvBootTime.text = sum.bootTime
        binding.incBox2.tvNetEff.rollTo(Fmt.n0(sum.netEfficiencyM2Ph))
        binding.incBox3.tvYestWorkTime.text = formatDuration(yst.workDurationH)
        binding.incBox3.pbYestWorkRatio.progress = yst.workRatio
        binding.incBox3.tvYestWorkRatio.rollTo("${yst.workRatio}%")
        binding.incBox4.tvYestBootTime.text = formatDuration(yst.bootDurationH)
        binding.incBox4.pbYestBootRatio.progress = yst.bootRatio
        binding.incBox4.tvYestBootRatio.rollTo("${yst.bootRatio}%")

        // ── 今日统计 ──
        val today = d.today
        if (today.firstBootTime.isNotEmpty()) {
            binding.incBox5.tvTodayBootTime.text =
                getString(R.string.device_today_boot, today.firstBootTime)
        }
        binding.incBox6.tvYestArea.rollTo(Fmt.area1(yst.areaM2))
        val todayArea = Fmt.area1(today.areaM2)
        binding.incBox6.tvTodayAreaBig.rollTo(todayArea)

        binding.incBox7.pbWorkRatio.progress = today.workRatio
        binding.incBox7.tvWorkRatio.rollTo("${today.workRatio}%")
        binding.incBox7.pbBootRatio.progress = today.bootRatio
        binding.incBox7.tvBootRatio.rollTo("${today.bootRatio}%")
        binding.incBox7.pbAllRatio.progress = today.allRatio
        binding.incBox7.tvAllRatio.rollTo("${today.allRatio}%")
        binding.incBox7.tvWorkDurRow.setValue(formatDuration(today.workDurationH))
        binding.incBox7.tvBootDurRow.setValue(formatDuration(today.bootDurationH))

        // ── 趋势图表（近 7 天：开机时长折线 / 作业面积柱状） ──
        val trends = d.trends
        if (trends.dates.size >= 2 &&
            trends.bootHours.size == trends.dates.size &&
            trends.areaM2.size == trends.dates.size
        ) {
            lastTrendDates = trends.dates
            lastBootTrend = trends.bootHours.map { it.toFloat() }
            lastAreaTrend = trends.areaM2.map { it.toFloat() }
            val accent = ThemeManager.currentColors.accentCyan
            binding.incBox5.chartBootTrend.setData(lastTrendDates, lastBootTrend, accent)
            binding.incBox6.chartAreaTrend.setData(lastTrendDates, lastAreaTrend, accent)
        }
    }

    /** 小时数 → "Xh Ymin"（与后端设计图一致格式） */
    private fun formatDuration(hours: Double): String {
        var h = hours.toInt()
        var m = ((hours - h) * 60).roundToInt()
        if (m >= 60) {
            h += 1
            m -= 60
        }
        return if (h > 0 && m == 0) "${h}h" else "${h}h ${m}min"
    }

    private fun setupCardActions() {
        // 开始作业：进入自动作业模块（模式由后端按任务自动切换）
        binding.cardStartWork.setOnClickListener {
            (requireActivity() as? MainActivity)?.switchToModule(R.id.navigation_grinder_task)
        }

        // 快捷入口
        binding.cardGoControl.setOnClickListener {
            (requireActivity() as? MainActivity)?.switchToModule(R.id.navigation_grinder_control)
        }
        binding.cardGoAuto.setOnClickListener {
            (requireActivity() as? MainActivity)?.switchToModule(R.id.navigation_grinder_task)
        }
        binding.cardGoMap.setOnClickListener {
            (requireActivity() as? MainActivity)?.switchToModule(R.id.navigation_grinder_map)
        }
    }
}
