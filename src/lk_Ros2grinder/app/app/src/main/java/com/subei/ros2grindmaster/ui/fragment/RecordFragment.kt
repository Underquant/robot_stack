package com.subei.ros2grindmaster.ui.fragment

import android.annotation.SuppressLint
import android.content.res.ColorStateList
import android.graphics.Typeface
import android.os.Bundle
import android.text.TextUtils
import android.view.Gravity
import android.view.LayoutInflater
import android.view.View
import android.view.ViewGroup
import android.widget.LinearLayout
import android.widget.TextView
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseFragment
import com.subei.ros2grindmaster.config.Config
import com.subei.ros2grindmaster.data.model.IoItem
import com.subei.ros2grindmaster.data.model.RealtimeData
import com.subei.ros2grindmaster.data.model.RobotState
import com.subei.ros2grindmaster.databinding.FragmentRecordBinding
import com.subei.ros2grindmaster.utils.Fmt
import com.subei.ros2grindmaster.utils.GrinderUtils
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.ros2grindmaster.widget.util.collectLatestWhileVisible
import com.subei.ros2grindmaster.widget.util.dp
import com.subei.ros2grindmaster.widget.util.ovalDrawable
import com.subei.ros2grindmaster.widget.util.roundedRectDrawable

/**
 * 05 状态模块 — 状态页（对照设计图 05 状态.png）
 *
 * 三区布局（工业 HMI 风格）：
 *   ▓ 顶部状态总览条：电池电量 | 研磨转速 | 段进度 | 定位可信 | 连接状态
 *   ▓ 中间 4 参数卡：电池 | 作业 | 底盘 | 上装
 *   ▓ 底部 IO 双列：DO / DI 通道（两列网格 + 二进制总览）
 *
 * 数据源：RobotState 单例缓存字段 + RobotState.latestData（vfd / grinder / ndt / system）
 */
class RecordFragment : BaseFragment() {

    private var _binding: FragmentRecordBinding? = null
    private val binding get() = _binding!!

    /** 状态行右侧值 TextView 缓存：key -> TextView */
    private val valueViews = mutableMapOf<String, TextView>()

    /** IO 表渲染签名（内容未变化时只更新值、不重建行） */
    private var lastDoSig: String = "\u0000"
    private var lastDiSig: String = "\u0000"

    // 主题语义色（onViewCreated 初始化）
    private var colorGreen = 0
    private var colorCyan = 0
    private var colorOrange = 0
    private var colorRed = 0
    private var colorMuted = 0
    /** 参数值两态色（高频刷新路径复用，避免每次 setValue 都解析 TypedArray） */
    private var colorTextPrimary = 0
    private var colorTextMuted = 0

    /** 上次渲染的连接状态资源，避免每条消息都 setBackgroundResource 重建 Drawable */
    private var lastConnDotRes = 0

    override fun onCreateView(
        inflater: LayoutInflater,
        container: ViewGroup?,
        savedInstanceState: Bundle?
    ): View {
        _binding = FragmentRecordBinding.inflate(inflater, container, false)
        return binding.root
    }

    override fun onViewCreated(view: View, savedInstanceState: Bundle?) {
        super.onViewCreated(view, savedInstanceState)
        colorGreen = themeColor(R.attr.sb_accent_green)
        colorCyan = themeColor(R.attr.sb_accent_cyan)
        colorOrange = themeColor(R.attr.sb_accent_orange)
        colorRed = themeColor(R.attr.sb_accent_red)
        colorMuted = themeColor(R.attr.sb_text_muted)
        colorTextPrimary = themeColor(R.attr.sb_text_primary)
        colorTextMuted = colorMuted
        // 视图重建后连接状态色点缓存失效（否则与新视图背景不一致）
        lastConnDotRes = 0
        buildStatusRows()
        refreshAll()
        subscribeState()
    }

    // ───────────────────────────────────────────────
    // 动态构建 4 组状态行（电池/作业/底盘/上装）
    // 顶部总览条已展示的关键指标不再重复出现
    // ───────────────────────────────────────────────
    private fun buildStatusRows() {
        // ── 电池状态（SOC/充电状态 已放顶部总览条）──
        val batteryRows = listOf(
            "batteryVoltage" to "电池电压",
            "batteryCurrent" to "电池电流",
            "batteryTemp" to "电池温度",
            "chargeVoltage" to "充电电压",
            "batteryCapacity" to "电池容量Ah"
        )
        // ── 作业状态（转速/段进度/连接状态 已放顶部总览条）──
        val jobRows = listOf(
            "startMethod" to "启动方式",
            "pathId" to "路径方案",
            "grinderVoltage" to "变频电压",
            "grinderCurrent" to "变频电流",
            "grinderTemp" to "变频温度",
            "leftVoltage" to "左电机电压",
            "rightVoltage" to "右电机电压",
            "leftCurrent" to "左电机电流",
            "rightCurrent" to "右电机电流",
            "discRpm" to "磨盘转速"
        )
        // ── 底盘状态（定位可信 已放顶部总览条）──
        val chassisRows = listOf(
            "actualSpeed" to "实际速度",
            "cmdVelocity" to "指令速度",
            "posX" to "位置X",
            "posY" to "位置Y",
            "headingAngle" to "机器偏转角",
            "azSpeed" to "Az速度",
            "imuYaw" to "IMU偏航",
            "odomDistance" to "总里程"
        )
        // ── 上装状态（CPU/内存 已在卡内双进度）──
        val upperRows = listOf(
            "resetState" to "机器复位状态",
            "duration" to "持续研磨时间",
            "pressure" to "当前磨压",
            "wearPct" to "磨盘磨损率"
        )
        buildRows(binding.incBlock2.rowsBattery, batteryRows)
        buildRows(binding.incBlock2.rowsJob, jobRows)
        buildRows(binding.incBlock2.rowsChassis, chassisRows)
        buildRows(binding.incBlock2.rowsUpper, upperRows)
    }

    private fun buildRows(container: LinearLayout, rows: List<Pair<String, String>>) {
        for ((index, pair) in rows.withIndex()) {
            val (key, label) = pair
            val row = LinearLayout(requireContext()).apply {
                orientation = LinearLayout.HORIZONTAL
                gravity = Gravity.CENTER_VERTICAL
                layoutParams = LinearLayout.LayoutParams(
                    ViewGroup.LayoutParams.MATCH_PARENT,
                    ViewGroup.LayoutParams.WRAP_CONTENT
                )
            }
            // 左侧字段名
            row.addView(TextView(requireContext()).apply {
                text = label
                textSize = 11f
                setTextColor(themeColor(R.attr.sb_text_secondary))
                maxLines = 1
                ellipsize = TextUtils.TruncateAt.END
                layoutParams = LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f)
            })
            // 右侧值（加粗、右对齐）
            val valueTv = TextView(requireContext()).apply {
                text = "--"
                textSize = 13f
                setTypeface(null, Typeface.BOLD)
                gravity = Gravity.END
                // 初始为无数据态，用弱化色（与 setValue 对 "--" 的处理一致；
                // 否则 setValue 的"文本未变即跳过"会让首帧颜色与后续不一致）
                setTextColor(colorTextMuted)
            }
            row.addView(valueTv)
            container.addView(row)
            valueViews[key] = valueTv
            // 参数行底部淡分隔线（表格风格，最后一行不加）
            if (index != rows.lastIndex) {
                container.addView(rowDivider())
            }
        }
    }

    /** 参数行底部淡分隔线 */
    private fun rowDivider(): View = View(requireContext()).apply {
        setBackgroundColor(themeColor(R.attr.sb_divider))
        layoutParams = LinearLayout.LayoutParams(
            ViewGroup.LayoutParams.MATCH_PARENT,
            dp(1)
        ).apply { topMargin = dp(3); bottomMargin = dp(3) }
    }

    // ───────────────────────────────────────────────
    // 订阅实时数据（与 DeviceFragment 相同的订阅模式）
    // ───────────────────────────────────────────────
    private fun subscribeState() {
        // stateFlow 与 realtimeData 由同一条 WS 消息触发（RobotManager.onMessage 先写
        // realtimeData 再调 RobotState.update），同时订阅会让每条消息刷新两遍整页，
        // 因此只保留 stateFlow —— refreshAll 本来就读 RobotState.latestData。
        // 传 this 让隐藏期间跳过整页刷新：本页在 MainActivity 里是 add()+hide() 常驻，
        // 隐藏时生命周期仍是 STARTED，不守卫就会按推送频率（摇杆路径约 20Hz）刷整页
        RobotState.stateFlow.collectLatestWhileVisible(viewLifecycleOwner, this) { refreshAll() }
    }

    override fun onHiddenChanged(hidden: Boolean) {
        super.onHiddenChanged(hidden)
        // 隐藏期间订阅被跳过，切回来先按当前缓存补一次刷新
        if (!hidden) refreshAll()
    }

    // ───────────────────────────────────────────────
    // 刷新 UI
    // ───────────────────────────────────────────────
    @SuppressLint("DefaultLocale", "SetTextI18n")
    private fun refreshAll() {
        val rs = RobotState
        val data = rs.latestData ?: RobotManager.realtimeData.value

        renderOverview(rs, data)

        // ── 电池列表（无电池数据时整列 "--"）──
        val bms = data?.chassisFb?.bmsFb?.takeIf { (it.soc ?: 0) > 0 }
        setValue("batteryVoltage", rs.chassisVoltage)
        setValue("batteryCurrent", rs.chassisCurrent)
        setValue("batteryTemp", rs.chassisTemp)
        setValue("chargeVoltage", Fmt.volt(bms?.voltage))
        setValue("batteryCapacity", Fmt.ah(bms?.capacity))

        // ── 作业列表 ──
        val vfd = data?.vfd
        setValue("startMethod", data?.robotMode ?: rs.robotMode)
        setValue("pathId", data?.pathVariant?.let { "方案 ${GrinderUtils.variantFromBackend(it)}" } ?: "--")
        setValue("grinderVoltage", Fmt.volt(vfd?.busVoltageV))
        setValue("grinderCurrent", Fmt.amp(vfd?.currentA))
        setValue("grinderTemp", Fmt.temp(vfd?.tempC))
        setValue("leftVoltage", Fmt.volt(vfd?.leftVoltageV))
        setValue("rightVoltage", Fmt.volt(vfd?.rightVoltageV))
        setValue("leftCurrent", Fmt.amp(vfd?.leftCurrentA))
        setValue("rightCurrent", Fmt.amp(vfd?.rightCurrentA))
        setValue("discRpm", Fmt.rpm(vfd?.discRpm))

        // ── 底盘列表 ──
        setValue("actualSpeed", Fmt.vel(data?.odom?.linearActual))
        setValue("cmdVelocity", rs.chassisVelocity)
        setValue("posX", rs.mapPoseX)
        setValue("posY", rs.mapPoseY)
        setValue("headingAngle", rs.mapPoseYaw)
        setValue("azSpeed", rs.odomAngularActual)
        setValue("imuYaw", rs.odomYaw)
        setValue("odomDistance", rs.odomDistance)

        // ── 上装列表 ──
        val gr = data?.grinder
        setValue("resetState", if (gr?.headLiftState == 1) "复位中" else "正常")
        setValue("duration", Fmt.minute(gr?.grinderRuntimeMin))
        setValue("pressure", Fmt.force(gr?.currentPressure))
        setValue("wearPct", Fmt.percent1(gr?.grinderWearPct))

        // ── IO 表 ──
        refreshIoTables()
    }

    // ───────────────────────────────────────────────
    // 顶部大数字仪表条渲染
    // ───────────────────────────────────────────────
    private fun renderOverview(rs: RobotState, data: RealtimeData?) {
        // 电池 SOC 仪表（阈值色 + 进度条 + 充电副标）
        val socPct = rs.chassisSoc.removeSuffix("%").toIntOrNull() ?: -1
        val socColor = when {
            socPct < 0 -> colorMuted
            socPct >= 50 -> colorGreen
            socPct >= 20 -> colorOrange
            else -> colorRed
        }
        binding.incBlock1.ovSoc.text = if (socPct >= 0) "$socPct%" else "--"
        binding.incBlock1.ovSoc.setTextColor(socColor)
        binding.incBlock1.ovSocSub.text = when {
            rs.isCharging -> "充电中"
            socPct >= 0 -> "未充电"
            else -> ""
        }
        binding.incBlock1.ovSocSub.setTextColor(if (rs.isCharging) colorGreen else colorMuted)
        binding.incBlock1.socBar.progress = if (socPct >= 0) socPct else 0
        binding.incBlock1.socBar.progressTintList = ColorStateList.valueOf(socColor)

        // 研磨转速 仪表（副行显示变频电流；实际转速优先 /grinder/disc_rpm）
        val vfd0 = data?.vfd
        val rpm = vfd0?.discRpm?.takeIf { it > 0 } ?: vfd0?.runSpeedRpm
        binding.incBlock1.ovRpm.text = rpm?.toInt()?.toString() ?: "--"
        binding.incBlock1.ovRpm.setTextColor(if (rpm != null) colorCyan else colorMuted)
        val vfdCurrent = vfd0?.currentA
        binding.incBlock1.rpmSub.text = Fmt.amp(vfdCurrent)
        binding.incBlock1.rpmSub.setTextColor(if (vfdCurrent != null) colorCyan else colorMuted)

        // 段进度 仪表（进度条）
        // 口径：/segment_progress 的分子是当前段号、分母是段最大索引（都是 0-based 索引），
        // 展示时统一 +1 成"第 N 段 / 共 M 段"，与自动页任务区、作业开始确认框一致（从 1 起）
        val seg = GrinderUtils.parseSegmentProgress(data?.segmentProgress)
        binding.incBlock1.ovSegment.text =
            if (seg.total > 0) "${seg.current + 1}/${seg.total + 1} ${seg.percent}%" else "--"
        binding.incBlock1.ovSegment.setTextColor(if (seg.total > 0) colorCyan else colorMuted)
        binding.incBlock1.segBar.progress = if (seg.total > 0) seg.percent.coerceIn(0, 100) else 0
        binding.incBlock1.segBar.progressTintList = ColorStateList.valueOf(if (seg.total > 0) colorCyan else colorMuted)

        // 定位可信 仪表（等级色 + 进度条）
        val pct = data?.ndtConfidence?.confidencePercent ?: -1
        val ndtColor = if (pct >= 0) GrinderUtils.ndtLevel(pct).second else colorMuted
        binding.incBlock1.ovNdt.text = if (pct >= 0) "$pct%" else "--"
        binding.incBlock1.ovNdt.setTextColor(ndtColor)
        binding.incBlock1.ndtBar.progress = if (pct >= 0) pct.coerceIn(0, 100) else 0
        binding.incBlock1.ndtBar.progressTintList = ColorStateList.valueOf(ndtColor)

        // 连接状态 仪表（色点 + 文字）
        binding.incBlock1.ovConn.text = rs.robotStatus
        val (dot, connColor) = when (rs.robotStatus) {
            Config.RobotStatus.ONLINE -> R.drawable.dot_green to colorGreen
            Config.RobotStatus.ERROR -> R.drawable.bg_dot_red to colorRed
            else -> R.drawable.bg_conn_dot_off to colorMuted
        }
        // setBackgroundResource 每次都会新建 Drawable：状态未变时跳过
        if (dot != lastConnDotRes) {
            lastConnDotRes = dot
            binding.incBlock1.ovConnDot.setBackgroundResource(dot)
        }
        binding.incBlock1.ovConn.setTextColor(connColor)
    }

    /** 更新状态值：无数据（--）时使用弱化色，避免闪烁干扰。
     *  文本未变化时直接返回 —— 参数值多为缓慢变化，跳过可省掉每条消息的
     *  文字测量/重绘（本页有 27 个参数行，节流收益明显）。 */
    private fun setValue(key: String, text: String) {
        val tv = valueViews[key] ?: return
        if (tv.text == text) return
        tv.text = text
        tv.setTextColor(if (text == "--") colorTextMuted else colorTextPrimary)
    }

    // ───────────────────────────────────────────────
    // IO 表：DO / DI（内容变化时才重建行）
    // ───────────────────────────────────────────────
    private fun refreshIoTables() {
        val doSig = ioSignature(RobotState.ioDoItems)
        if (doSig != lastDoSig) {
            lastDoSig = doSig
            renderIoTable(binding.incBlock3.doLights, RobotState.ioDoItems)
            updateIoCountChip(binding.incBlock3.doCountChip, RobotState.ioDoItems)
        }
        val diSig = ioSignature(RobotState.ioDiItems)
        if (diSig != lastDiSig) {
            lastDiSig = diSig
            renderIoTable(binding.incBlock3.diLights, RobotState.ioDiItems)
            updateIoCountChip(binding.incBlock3.diCountChip, RobotState.ioDiItems)
        }
    }

    /** 标题行右侧 ON 计数徽标：n/总数 */
    private fun updateIoCountChip(chip: TextView, items: List<IoItem>) {
        if (items.isEmpty()) {
            chip.visibility = View.INVISIBLE
            return
        }
        val onCount = items.count { it.value == true }
        chip.visibility = View.VISIBLE
        chip.text = "$onCount/${items.size}"
        chip.setTextColor(if (onCount > 0) colorGreen else colorMuted)
        chip.setBackgroundResource(if (onCount > 0) R.drawable.bg_chip_green else R.drawable.bg_chip_grey)
    }

    private fun ioSignature(items: List<IoItem>): String =
        if (items.isEmpty()) "EMPTY"
        else items.joinToString("|") { "${it.name}:${it.label}:${it.value}" }

    /** 通道列表：两列卡片（灯 + 编号名称 + 状态胶囊），名称完整可见 */
    private fun renderIoTable(container: LinearLayout, items: List<IoItem>) {
        container.removeAllViews()
        if (items.isEmpty()) {
            container.addView(TextView(requireContext()).apply {
                text = "暂无数据"
                textSize = 11f
                setTextColor(themeColor(R.attr.sb_text_secondary))
            })
            return
        }
        for (chunk in items.chunked(2)) {
            val row = LinearLayout(requireContext()).apply {
                orientation = LinearLayout.HORIZONTAL
                // 固定权重总数=2：最后一行单个卡片只占一列宽（左对齐），不拉满两列
                weightSum = 2f
                layoutParams = LinearLayout.LayoutParams(
                    ViewGroup.LayoutParams.MATCH_PARENT,
                    ViewGroup.LayoutParams.WRAP_CONTENT
                ).apply { bottomMargin = dp(7) }
            }
            for ((index, item) in chunk.withIndex()) {
                val card = buildIoCard(item)
                // 每行第一个卡片与第二个之间留间距
                (card.layoutParams as LinearLayout.LayoutParams).marginEnd =
                    if (index == 0) dp(7) else 0
                row.addView(card)
            }
            container.addView(row)
        }
    }

    /** 单个通道卡片：[●] DO01 吸盘吸合    [ON] */
    private fun buildIoCard(item: IoItem): LinearLayout {
        val on = item.value == true
        val gray = themeColor(R.attr.sb_text_secondary)
        val borderColor = if (on) colorGreen else themeColor(R.attr.sb_card_border)
        return LinearLayout(requireContext()).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
            background = roundedRectDrawable(themeColor(R.attr.sb_card_bg), dp(6f), borderColor, dp(1))
            layoutParams = LinearLayout.LayoutParams(0, dp(34), 1f)
            // 状态灯
            addView(View(context).apply {
                val d = dp(8)
                background = ovalDrawable(if (on) colorGreen else gray)
                layoutParams = LinearLayout.LayoutParams(d, d).apply { marginStart = dp(9) }
            })
            // 编号 + 名称（完整显示，省略号兜底）
            addView(TextView(context).apply {
                text = "${item.name.orEmpty()} ${item.label.orEmpty()}".trim()
                textSize = 11.5f
                setTypeface(null, Typeface.BOLD)
                maxLines = 1
                ellipsize = TextUtils.TruncateAt.END
                setTextColor(themeColor(R.attr.sb_text_primary))
                layoutParams = LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f).apply {
                    marginStart = dp(7)
                    marginEnd = dp(6)
                }
            })
            // 状态胶囊
            addView(TextView(context).apply {
                text = if (on) "ON" else "OFF"
                textSize = 10f
                setTypeface(null, Typeface.BOLD)
                setTextColor(if (on) colorGreen else colorMuted)
                setBackgroundResource(if (on) R.drawable.bg_chip_green else R.drawable.bg_chip_grey)
                setPadding(dp(8), dp(2), dp(8), dp(2))
                layoutParams = LinearLayout.LayoutParams(
                    ViewGroup.LayoutParams.WRAP_CONTENT,
                    ViewGroup.LayoutParams.WRAP_CONTENT
                ).apply { marginEnd = dp(9) }
            })
        }
    }

    // ───────────────────────────────────────────────
    // 工具方法
    // ───────────────────────────────────────────────
    override fun onDestroyView() {
        super.onDestroyView()
        _binding = null
    }
}
