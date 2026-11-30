package com.subei.ros2grindmaster.ui.fragment

import com.subei.ros2grindmaster.widget.dialog.SbConfirmDialog
import android.app.AlertDialog
import android.graphics.Color
import android.content.res.ColorStateList
import android.os.Bundle
import android.os.SystemClock
import android.content.Intent
import android.view.LayoutInflater
import android.view.View
import android.view.ViewGroup
import android.widget.ImageView
import android.widget.TextView
import androidx.activity.result.contract.ActivityResultContracts
import androidx.lifecycle.lifecycleScope
import com.google.android.material.chip.Chip
import com.google.gson.Gson
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseFragment
import com.subei.ros2grindmaster.config.Config
import com.subei.ros2grindmaster.data.model.ApiResponse
import com.subei.ros2grindmaster.data.model.GridMapData
import com.subei.ros2grindmaster.data.model.MapDiffData
import com.subei.ros2grindmaster.data.model.PauseReasonDetailData
import com.subei.ros2grindmaster.data.model.RealtimeData
import com.subei.ros2grindmaster.data.model.RegionStatsData
import com.subei.ros2grindmaster.data.model.ResumeStatusData
import com.subei.ros2grindmaster.data.model.RobotState
import com.subei.ros2grindmaster.data.model.toSbGridMapData
import com.subei.ros2grindmaster.databinding.FragmentAutoBinding
import com.subei.ros2grindmaster.network.api.ApiResult
import com.subei.ros2grindmaster.ui.activity.MainActivity
import com.subei.ros2grindmaster.ui.activity.MapPickActivity
import com.subei.ros2grindmaster.ui.activity.MapSelectActivity
import com.subei.ros2grindmaster.utils.AutoRegionStore
import com.subei.ros2grindmaster.utils.Fmt
import com.subei.ros2grindmaster.utils.GrinderUtils
import com.subei.ros2grindmaster.utils.MapDiffApplier
import com.subei.sbtools.common.LogUtils
import com.subei.ros2grindmaster.widget.dialog.ActionFailDialog
import com.subei.ros2grindmaster.widget.dialog.OperationFailedException
import com.subei.ros2grindmaster.widget.dialog.guardedOperation
import com.subei.ros2grindmaster.widget.dialog.robot.AutoJobSettingsDialog
import com.subei.ros2grindmaster.widget.dialog.robot.AutoRuntimeSettingsDialog
import com.subei.ros2grindmaster.widget.dialog.robot.JobCompleteDialog
import com.subei.ros2grindmaster.widget.dialog.robot.JobStartDialog
import com.subei.ros2grindmaster.widget.dialog.robot.LocLowPauseDialog
import com.subei.ros2grindmaster.widget.dialog.robot.ObstacleStopDialog
import com.subei.ros2grindmaster.widget.dialog.robot.RobotAreaSelectDialog
import com.subei.ros2grindmaster.widget.common.AutoPanelVisibilityPref
import com.subei.ros2grindmaster.widget.manager.ControlSpeedStore
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.manager.applyMapTheme
import com.subei.ros2grindmaster.widget.sbMapCommon.engine.sbMapGl.MapRendererUtils
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapArea
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbNavExecRange
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbSegmentLabel
import com.subei.ros2grindmaster.widget.sbMapCommon.utils.MapAreaUtils
import com.subei.ros2grindmaster.widget.util.collectLatestWhileStarted
import com.subei.ros2grindmaster.widget.util.collectLatestWhileVisible
import com.subei.ros2grindmaster.widget.util.collectWhileStarted
import com.subei.ros2grindmaster.widget.util.onColor
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.ceil
import kotlin.math.roundToInt
import kotlinx.coroutines.delay
import kotlinx.coroutines.launch

/**
 * 预计时长的历史采样条数：最近几次作业足以代表当前区域与路径方案的节奏；取多了，
 * 换区域/换方案后旧节奏会掺进来反而更不准。
 */
private const val JOB_PACING_SAMPLES = 5

/**
 * 自动监控页面 — 参考先锋860风格
 *
 * 功能：
 * 1. 步骤指示器（地图/选路径/设置/监控）
 * 2. 实时地图显示
 * 3. 机器人坐标/置信度面板
 * 4. 底部速度调节 + 启停控制
 */
class AutoFragment : BaseFragment() {

    private var _binding: FragmentAutoBinding? = null
    private val binding get() = _binding!!

    private val robotApi get() = RobotManager.apiClient

    // —— 速度目标值：与「遥控」界面共用同一份值（见 ControlSpeedStore），
    //    整数刻度（滑杆 decimals=0），保证界面显示与下发值一致 ——
    private var linearSpeed: Double
        get() = ControlSpeedStore.linearMmS.value.toDouble()
        set(v) { ControlSpeedStore.setLinearMmS(v.roundToInt().toFloat()) }
    private var vfdSpeed: Double
        get() = ControlSpeedStore.vfdRpm.value.toDouble()
        set(v) { ControlSpeedStore.setVfdRpm(v.roundToInt().toFloat()) }
    private var angularSpeed: Double
        get() = ControlSpeedStore.angularPercent.value.toDouble()
        set(v) { ControlSpeedStore.setAngularPercent(v.roundToInt().toFloat()) }

    /** 磨盘压力（N），同一份值见 ControlSpeedStore */
    private var pressure: Double
        get() = ControlSpeedStore.pressureN.value.toDouble()
        set(v) { ControlSpeedStore.setPressureN(v.roundToInt().toFloat()) }

    // —— 作业参数状态（步长 0.01 m：量化到 0.01 后再下发，保证界面显示与下发值一致） ——
    // 工作宽度 / 车体宽度在自动页「任务」区块调节（选路径前就要定：前者是牛耕行距与
    // 边界内缩量，两者一起决定避障安全半径），这里保存当前值、作为下发与 WS 回填的缓存。
    private var workingWidth = 2.0f
        set(v) { field = ((v * 100).roundToInt() / 100f).coerceIn(0.02f, 2.2f) }
    private var robotWidth = 2.5f
        set(v) { field = ((v * 100).roundToInt() / 100f).coerceIn(0.02f, 3.0f) }
    private var selectedPathVariant = Config.Grinder.PATH_VARIANT_ORDER.first()
    private var selectedEdgeSweep = false
    /** 正在用 WS 数据回填 UI（避免回填触发接口请求） */
    private var syncFromWs = false

    // —— 车机看门狗自动暂停弹窗 ——
    /** 弹窗是否已武装：离开 paused 重新武装，避免 paused 期间 WS 每帧重复弹框 */
    private var locGuardArmed = true

    /** 最近一次自动暂停提示：重新定位中途返回时用它把暂停框重新摆出来 */
    private var lastPauseNotice: PauseNotice? = null

    /** true = 正从暂停框进入标原点页做重定位，返回后要自动续作业（或重弹暂停框） */
    private var pauseRelocatePending = false

    /** 区域统计缓存（REST 回填/提交响应，WS 未推送时兜底） */
    private var regionCache: RegionStatsData? = null

    /** 上次作业区域选择的本地记忆（按地图名隔离，见 [AutoRegionStore]） */
    private val regionStore by lazy { AutoRegionStore(requireContext()) }

    /** true=未框选区域，对整张地图出路径（后端空多边形=全图模式）；false=已框选 */
    private var wholeMapMode = true

    /** 后端 segment_planner 是否已收到当前选区（全图/框选）并生成过路径 */
    private var regionSynced = false

    /** 当前作业区域多边形（已框选时；全图模式为 null）——用于车机重启后补推 */
    private var selectedRegionPoints: List<List<Double>>? = null

    /** 当前作业区域显示名（已有分区名；手绘/全图为 null）——用于面板回填上次选择 */
    private var selectedRegionName: String? = null

    /** 当前地图已渲染的分区列表（分区图层重建与高亮预览共用） */
    private var latestAreas: List<Map<String, Any>> = emptyList()

    /** 分区选择面板内正在预览的分区名，null=无高亮 */
    private var previewAreaName: String? = null

    /** 续打状态缓存（GET /resume/status，有断点时提示可续打） */
    private var resumeInfo: ResumeStatusData? = null

    /** 最近一次已提示过的导航结束阶段（arrived/failed），用于避免同一结束态被反复 toast */
    private var lastNavStage: String? = null

    /** 上一拍的作业状态（job_state），用于识别新一轮作业开始 */
    private var lastJobState = "idle"

    /** 本次作业是否已出现过"段进度满"（N/N 100%），完成弹框的前置条件 */
    private var jobProgressFull = false

    /** 本次作业是否已出现过 running；跨拍保持，避免进度与状态报文先后到达时漏判完成 */
    private var jobRanThisRound = false

    /**
     * 是否已提示过"定位自愈中"。
     *
     * 车机定位发散后会 kill 重启滤波器并用最后健康位姿重新初始化（约 30s），期间车缓停、
     * 磨盘停转，作业**不会结束**，自愈完成自动续跑（见车机 region_server._hold_for_heal）。
     * 车机通过 pause_reason=loc_healing 推这一状态，App 只在进入自愈时提示一次，
     * 避免每帧（约 2Hz）重复 toast。
     */
    private var healingNotified = false

    /**
     * 是否已提示过"横偏发散降速"。
     *
     * 执行端横向偏差连续 10s 超 15cm 且仍在增大时，会自行降速 50% 继续作业
     * （见 path_follower._update_lateral），并通过 /path_follower/lateral 上报。
     * 作业没有停，**不弹框**，只在进入告警时提示一次；横偏回落解除后复位。
     */
    private var lateralWarnNotified = false

    /**
     * 历史实测的「平均每段耗时」（秒），供作业开始弹框折算预计时长（见 [JobStartDialog]）。
     *
     * 由 [refreshJobPacing] 在页面打开时、以及每次作业跑完后刷新。<=0 = 还没拿到可用历史
     * （首次使用，或记录仍在收尾），弹框那边会回退到后端区域估算。
     */
    private var perSegmentSecCache = 0.0

    /**
     * 任务区「执行段范围」的选择（开始段 / 结束段，绝对 0-based；[selSegTo] = -1 = 到末尾，
     * 与下发口径一致）。它是三处口径的唯一来源：
     *   1. 地图双色预览 —— [refreshNavSegExec] 的取值来源，"选完即预览"
     *   2. 点「开始」时的段范围 —— [startJob] 用它预填确认框（[selSegTouched] 为 true 时）
     *   3. 作业开始后 —— [doStartJob] 把实际下发的范围回写到这里，控件 / 地图 / 步骤条
     *      （[segRangeSuffix]）保持一致
     *
     * 默认 (0, -1) = 整条路径：此时 [refreshNavSegExec] 换算得 null，整条路径同色
     * （与加这个控件之前完全一致）。
     */
    private var selSegFrom = 0
    private var selSegTo = -1

    /**
     * 用户是否亲手调过任务区的段选择器。没调过时「开始」确认框仍按老口径预填
     * （起始段 = 当前进度段，即断点段），调过之后就用用户选的值 —— 刚选完又被覆盖会让人
     * 以为选择没生效。
     */
    private var selSegTouched = false

    /**
     * 最近一次 /segment_progress 解析到的**段最大索引**（即分母；0 = 还没拿到）。
     * 注意它不是段数：段数 = 本值 + 1。段号→点索引换算要用它。
     */
    private var navSegTotal: Int = 0

    /**
     * 最近一次 /segment_progress 解析到的**分子**（= 已完成段数，0-based 段 0..cur-1 已走完）。
     * 用于把"已走完"的段着色成完成色（见 [refreshNavSegExec]）；0 = 还没有走完的段。
     */
    private var navSegCurrent: Int = 0

    /** 当前地图上的作业路径点（[syncNavPath] 写入，段号→点索引换算的 clamp 依据） */
    private var navPathPoints: List<Pair<Double, Double>> = emptyList()

    /** 已下发的"路径着色区间"缓存：换算只在路径/段范围/段进度变化时做，避免每拍重算重推 */
    private var navSegExecRange: SbNavExecRange? = null

    /**
     * 作业锁定：作业开始后（见 [applyEditLock] 的判定）区域 / 路径方案 / 开始段 / 结束段
     * 一律不可编辑，直到作业结束（车机回 idle）才解锁。
     */
    private var editLocked = false

    /**
     * 已下发但尚未被 WS 确认的作业指令。
     *
     * pause/abort 成功后车机要等下一拍 WS（约 0.5s，断线更久）才会翻转 job_state；
     * 这段时间主按钮仍显示旧状态，用户会重复下发。这里做本地过渡：确认到目标状态
     * 或超时（[JOB_OP_CONFIRM_TIMEOUT_MS]）后自动清除。
     */
    private enum class PendingJobOp { Pause, Abort }

    private var pendingJobOp: PendingJobOp? = null
    private var pendingJobOpAt = 0L

    /** 主题变化监听器：统一地图配色随主题深浅（浅色白底/深色深底） */
    private val themeListener: () -> Unit = {
        if (_binding != null) {
            binding.incBlock2.mapContainer.applyMapTheme()
            // 步骤指示器配色同样取自主题：让下一次刷新重建样式（setActiveStep 有步骤短路）
            lastActiveStep = 0
        }
    }

    /** 选择地图（步骤 1 点击进入地图选择页） */
    private val mapSelectLauncher = registerForActivityResult(
        ActivityResultContracts.StartActivityForResult()
    ) { result ->
        if (result.resultCode != android.app.Activity.RESULT_OK) return@registerForActivityResult
        // 选图页覆盖期间本页收不到 WS 刷新（editLocked 可能停留在打开前的值），
        // 返回时按最新数据重新判定，避免作业中切换地图。
        if (isJobLockedNow()) {
            toast("作业进行中，结束后才能切换地图")
            return@registerForActivityResult
        }
        val mapName = result.data?.getStringExtra(MapSelectActivity.EXTRA_SELECTED_MAP_NAME)
            ?: return@registerForActivityResult
        val curName = RobotManager.currentMapName.value
        LogUtils.d("AutoFrag", "mapSelect: selected=$mapName, curName=$curName, equal=${mapName == curName}")
        if (mapName != curName) callback?.onNavigationMapNameChanged(mapName)
    }

    /** 标原点：地图十字准星选点后设置机器人原点 */
    private val originPickLauncher = registerForActivityResult(
        ActivityResultContracts.StartActivityForResult()
    ) { result ->
        // 从暂停框进来的重定位：中途放弃（返回键/取消）必须把暂停框重新摆出来 ——
        // 作业仍是暂停态，静默退回自动页等于把车留在没人决策的状态。
        val fromPause = pauseRelocatePending
        pauseRelocatePending = false
        if (result.resultCode != android.app.Activity.RESULT_OK) {
            if (fromPause) reShowPauseDialogIfPaused()
            return@registerForActivityResult
        }
        if (result.data?.getBooleanExtra(
                MapPickActivity.EXTRA_ORIGIN_SET_IN_PAGE, false
            ) == true
        ) {
            if (fromPause && jobState() == "paused") {
                doStartJob(isResume = true, segFrom = null, segTo = null)
            }
            return@registerForActivityResult
        }
        val wx = result.data?.getDoubleExtra(MapPickActivity.EXTRA_WORLD_X, 0.0) ?: 0.0
        val wy = result.data?.getDoubleExtra(MapPickActivity.EXTRA_WORLD_Y, 0.0) ?: 0.0
        val wTheta = result.data?.getDoubleExtra(MapPickActivity.EXTRA_WORLD_ANGLE, 0.0) ?: 0.0
        onOriginPicked(wx, wy, wTheta) {
            // 后端已验证置信度达标才报成功，直接按断点续跑，不必再让操作员点一次
            if (fromPause && jobState() == "paused") {
                doStartJob(isResume = true, segFrom = null, segTo = null)
            }
        }
    }

    override fun onCreateView(inflater: LayoutInflater, container: ViewGroup?, savedInstanceState: Bundle?): View {
        _binding = FragmentAutoBinding.inflate(inflater, container, false)
        return binding.root
    }

    override fun onViewCreated(view: View, savedInstanceState: Bundle?) {
        super.onViewCreated(view, savedInstanceState)
        applyAutoPanelVisibility()
        // 视图重建后步骤指示器缓存失效，否则 initStepIndicator() 会被短路成不打样式
        lastActiveStep = 0
        initMap()
        ensureMapDataLoaded()
        // 初始 add().hide() 同事务提交时 onHiddenChanged 时序不可靠（可能在 view 创建前触发，
        // 此时 binding 为空被 runCatching 吞掉），必须在此确定性暂停隐藏的地图引擎；
        // 否则 Choreographer 逐帧同步循环空转占满主线程导致 ANR（Input dispatching timed out）
        if (isHidden) {
            binding.incBlock2.mapContainer.setMapVisible(false)
        }
        initStepIndicator()
        initMapSelect()
        observeMapData()
        initSpeedControls()
        initPressureControl()
        subscribeSpeedStore()
        initOriginWarning()
        initWorkingParams()
        initWorkControls()
        initRegionPicker()
        subscribeState()
        // 先回填上次选择（本地记忆），再由 /region/current 校正：后端有选区时以后端为准
        restoreLastRegionSelection()
        backfillFromRegionApi()
        backfillResumeStatus()
        refreshJobPacing()
    }

    /** 打开页面时调 GET /region/current 回填区域统计（WS 未推送前兜底显示） */
    private fun backfillFromRegionApi() {
        viewLifecycleOwner.lifecycleScope.launch {
            val result = runCatching { robotApi?.fetchCurrentRegion() }.getOrNull()
            if (result is ApiResult.Success) {
                val data = result.data ?: return@launch
                // 后端选区顶点数 > 0 说明车机侧确实有选区，以后端为准；
                // 否则保留本地记忆的框选（车机重启会丢选区，等"开始作业/切方案"补推）
                if (data.selectedPointsCount > 0) {
                    wholeMapMode = false
                    regionSynced = true
                } else if (wholeMapMode) {
                    regionSynced = false
                }
                regionCache = data.regionStats
                restoreJobOverlays(data.fullPathPts, data.segmentLabels, data.regionPolygon)
                if (_binding != null) syncRegionName(RobotState.latestData)
            }
        }
    }

    /** 打开页面时调 GET /resume/status 回填续打状态（有断点则提示可续打） */
    private fun backfillResumeStatus() {
        viewLifecycleOwner.lifecycleScope.launch {
            val result = runCatching { robotApi?.fetchResumeStatus() }.getOrNull()
            if (result is ApiResult.Success) {
                result.data?.let { resumeInfo = it }
            }
        }
    }

    /**
     * 刷新 [perSegmentSecCache]：最近几次作业的 duration_sec / segment_total 均值。
     *
     * 为什么缓存而不在弹框时现拉：fetchSweepRecords 是挂起函数，而「开始作业」是同步回调，
     * 弹框必须先弹出来、不能为一句预计时长再等一次网络往返。作业跑完后（[refreshJobRecord]）
     * 再刷一次，让下一次估算吃到本次实测。
     *
     * 只统计时长与段数都 > 0 的记录：未收尾的记录时长还是 0，拿它平摊会把预计时长压成
     * 「不到 1 分钟」。拉取失败或没有可用记录时**保留旧值**，不覆盖成 0 —— 上一次的依据
     * 通常仍然成立，清零反而会让弹框整行消失。
     */
    private fun refreshJobPacing() {
        viewLifecycleOwner.lifecycleScope.launch {
            val api = robotApi ?: return@launch
            val records = when (val r = api.fetchSweepRecords(JOB_PACING_SAMPLES)) {
                is ApiResult.Success -> r.data?.records.orEmpty()
                else -> return@launch
            }
            val ratios = records.mapNotNull { rec ->
                val seg = rec.segmentTotal
                if (seg > 0 && rec.durationSec > 0) rec.durationSec / seg else null
            }
            if (ratios.isNotEmpty()) perSegmentSecCache = ratios.average()
        }
    }

    // ───────────────────────────────────────────────
    // 初始化
    // ───────────────────────────────────────────────
    private fun initMap() {
        binding.incBlock2.mapContainer.mode = com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapMode.NAVIGATION
        // 跟随/适应 工具条（中文按钮二态切换）
        binding.incBlock2.mapContainer.showZoomToolbar = true
        binding.incBlock2.mapContainer.showRobot = true
        // 统一地图配色（随当前主题深浅，与「地图」页一致）：不透明渲染，
        // 浅色白底 / 深色深底；主题切换由 themeListener 重新应用
        binding.incBlock2.mapContainer.transparentBackground = false
        binding.incBlock2.mapContainer.applyMapTheme()
        ThemeManager.addChangeListener(themeListener)
    }

    /** 栅格/标点/区域由地图相关页面按需加载，避免看板启动时下载整图。 */
    private fun ensureMapDataLoaded() {
        viewLifecycleOwner.lifecycleScope.launch {
            RobotManager.ensureCurrentMapDataLoaded()
        }
    }

    private fun initStepIndicator() {
        // 默认显示 Step 1：设置当前地图
        setActiveStep(1)
    }

    /**
     * 自动页左侧任务/参数列显隐。
     *
     * 隐藏后右侧地图按 weight 自动占满；紧凑作业控制浮层保留开始/暂停/结束。
     */
    private fun applyAutoPanelVisibility() {
        if (_binding == null) return
        val visible = AutoPanelVisibilityPref.isVisible(requireContext())
        binding.incBlock2.autoLeftColumn.visibility =
            if (visible) View.VISIBLE else View.GONE
        binding.incBlock2.llCompactJobControls.visibility =
            if (visible) View.GONE else View.VISIBLE
    }

    /** 步骤 1 选图：显示当前地图名，点击进入地图选择页切换地图（作业中禁止切图） */
    private fun initMapSelect() {
        binding.incBlock1.step1.setOnClickListener {
            if (isJobLockedNow()) {
                toast("作业进行中，结束后才能切换地图")
                return@setOnClickListener
            }
            mapSelectLauncher.launch(Intent(requireContext(), MapSelectActivity::class.java))
        }
        RobotManager.formattedMapNameFlow.collectWhileStarted(viewLifecycleOwner) { name ->
            if (isAdded && _binding != null) {
                binding.incBlock1.tvStep1Label.text =
                    if (name.isNullOrEmpty()) "设置当前地图" else "当前地图：$name"
            }
        }
    }

    /**
     * 观察当前地图栅格数据：自动页地图显示可行走区并自动适应到可行走区范围。
     * 地图容器引擎销毁重建时由容器状态重放恢复（state.mapData），此处无需额外缓存。
     *
     * 注意：不要用 isHidden 跳过 setMapData —— 自动页在启动时是隐藏的（默认显示看板页），
     * 地图数据会在此期间加载；跳过会把容器 state 留空，切到自动页后引擎重建重放时无数据可画，地图空白。
     * 隐藏时引擎已销毁，setMapData 只写入 state，不触发渲染，切回时由 replayTo 恢复，无副作用。
     */
    private fun observeMapData() {
        RobotManager.currentMapData.collectWhileStarted(viewLifecycleOwner) { mapData ->
            if (mapData?.available == true && isAdded && _binding != null) {
                val grid = RobotManager.getCurrentMapGrid()
                if (grid != null) {
                    binding.incBlock2.mapContainer.setMapData(grid)
                    // 底图替换可能晚于首帧导航数据；叠图层在底图就绪后强制重放一次，
                    // 保证重启 App 后作业中的规划路径不会只剩区域和当前段。
                    restoreJobOverlays()
                }
            }
        }
        // 标点渲染：地图上的充电点/路径点等标注；建图自动记录的起终点（START/END）不画，
        // 自动页地图上不再出现两个图钉（路径端点已由路径几何表达）
        RobotManager.mapPoints.collectWhileStarted(viewLifecycleOwner) { items ->
            if (isAdded && _binding != null) {
                MapRendererUtils.renderLandmarks(
                    binding.incBlock2.mapContainer,
                    items.filterNot { it.landmarkType == 6 || it.landmarkType == 7 }
                )
            }
        }
        // 分区渲染：分区默认不显示，只有「作业区域」面板里选中的那个才画出来
        RobotManager.mapAreas.collectWhileStarted(viewLifecycleOwner) { areas ->
            if (isAdded && _binding != null) {
                latestAreas = areas
                renderPreviewArea()
            }
        }
        // 切换地图：旧规划路径点 + 旧图作业区域都属于上一张地图，必须一并复位
        RobotManager.currentMapName.collectWhileStarted(viewLifecycleOwner) { name ->
            val prev = lastPathMapName
            lastPathMapName = name
            // 初次进入时 currentMapName 可能晚于 onViewCreated 到达；可见页必须在这里补一次
            // 按需加载，否则启动预加载不再拉取整图时，自动页会一直等不到首帧地图。
            if (!isHidden && name != null && name != prev) {
                ensureMapDataLoaded()
            }
            if (prev != null && name != null && name != prev && isAdded && _binding != null) {
                binding.incBlock2.mapContainer.setNavPath(emptyList())
                // 路径被清空：段范围配色一并复位，避免残留上一张地图的"执行段"
                navPathPoints = emptyList()
                navSegExecRange = null
                binding.incBlock2.mapContainer.setNavSegExec(null)
                // 路径指纹一并复位：清空后若新地图推来与旧图「点数 + 哈希」恰好相同的路径，
                // 会被 syncNavPath 判为"无变化"直接跳过，路径永久空白（同 MapManagerFragment 的修复）。
                lastPathSize = -1
                lastPathHash = 0
                // 段号标签属于旧图路径，一并清掉并复位指纹
                binding.incBlock2.mapContainer.setSegmentLabels(emptyList())
                rawSegLabels = emptyList()
                lastSegLabelsKey = null
            }
            // 作业区域：选区（框选点/已有分区）属于上一张地图，按地图名整体复位并重放本地记忆
            if (name != null && name != regionMapName && isAdded && _binding != null) {
                regionMapName = name
                resetRegionForMapSwitch()
            }
        }
    }

    /** WS 推送的最新栅格地图（作业期间地图实时更新） */
    // 内容指纹：用「尺寸 + data.hashCode()」代替拼接完整 base64 字符串
    // （后者每条 WS 消息都要复制一份整幅地图字符串，MB 级分配 + 等效内容比较）
    private var lastGridW = -1
    private var lastGridH = -1
    private var lastGridHash = 0

    /**
     * 地图差分去重 + 下发。`map_diff` 在 RobotData.mergeWith 里被保留，
     * 所以 updateMapDiff 是**每条 WS 消息**都会进入的，必须去重（详见 MapDiffApplier）。
     */
    private val mapDiffApplier = MapDiffApplier(
        applyFull = { bytes, w, h, ox, oy, res, _ ->
            binding.incBlock2.mapContainer.applyFullDiff(bytes, w, h, ox, oy, res)
        },
        applyIncremental = { changed ->
            binding.incBlock2.mapContainer.applyMapDiff(changed)
        },
    )

    private fun updateGridmapFromWS(gridmap: GridMapData?) {
        // available=false 的包是定位重启/切图过渡态，丢弃避免清空纹理整块变黑
        if (gridmap == null || !gridmap.available || !isAdded || _binding == null) {
            return
        }
        if (binding.incBlock2.mapContainer.width <= 0 || binding.incBlock2.mapContainer.height <= 0) return
        // 内容指纹：gridmap 在合并数据流中持久存在，仅内容变化时才重新渲染，
        // 避免每条 WS 消息都触发 setMapData → 适应视图（反复取景导致抖动）
        val hash = gridmap.data.hashCode()
        if (gridmap.width == lastGridW && gridmap.height == lastGridH && hash == lastGridHash) return
        lastGridW = gridmap.width
        lastGridH = gridmap.height
        lastGridHash = hash
        // 底图整幅替换：此前的增量指纹随之失效（否则 mergeWith 驻留的同一包 diff
        // 会被去重，在重建后的底图上永久缺格）
        mapDiffApplier.resetIncremental()
        binding.incBlock2.mapContainer.setMapData(gridmap.toSbGridMapData())
    }

    /** WS 推送的地图差分（全量/增量） */
    private fun updateMapDiff(mapDiff: MapDiffData?) {
        if (mapDiff == null || !isAdded || _binding == null) return
        if (binding.incBlock2.mapContainer.width <= 0 || binding.incBlock2.mapContainer.height <= 0) return
        mapDiffApplier.apply(mapDiff)
    }

    /** 任务轨迹追踪：按 WS 位置变化记录轨迹点（最小间距去重，避免机器人静止时重复加点） */
    private var lastTrailX = Double.NaN
    private var lastTrailY = Double.NaN
    private var lastLocalizationSeq: Long? = null

    private fun addTrailPoint(x: Double, y: Double) {
        if (x.isNaN() || y.isNaN()) return
        if (lastTrailX.isNaN()) {
            lastTrailX = x
            lastTrailY = y
        } else {
            val dx = x - lastTrailX
            val dy = y - lastTrailY
            if (dx * dx + dy * dy < 0.0025) return // < 5cm 不重复加点
            lastTrailX = x
            lastTrailY = y
        }
        binding.incBlock2.mapContainer.addTrailPoint(x, y)
    }

    /** 清空地图上已走的历史轨迹（开始新一轮作业前调用，避免与上一轮作业的轨迹连在一起） */
    private fun clearTrail() {
        binding.incBlock2.mapContainer.clearTrail()
        // 去重游标必须一并复位: 只清引擎里的点而不复位它, 清空后机器人在 5cm 内移动时
        // 新点会被上面的 < 5cm 判据丢掉, 轨迹要等走出 5cm 才开始重新画。
        lastTrailX = Double.NaN
        lastTrailY = Double.NaN
    }

    /**
     * 清空地图上的规划路径与段号标签（结束作业时调用）。
     *
     * 路径指纹必须一并复位：只把引擎里的折线清掉而不复位 [lastPathSize]/[lastPathHash]，
     * 车机之后下发一条「点数 + 哈希」恰好相同的新路径时会被 [syncNavPath] 判成"无变化"
     * 直接跳过，地图上就永远画不出这条路径（同切图时的处理）。
     */
    private fun clearNavPathDisplay() {
        binding.incBlock2.mapContainer.setNavPath(emptyList())
        binding.incBlock2.mapContainer.setNavSegExec(null)
        navPathPoints = emptyList()
        navSegExecRange = null
        lastPathSize = -1
        lastPathHash = 0
        binding.incBlock2.mapContainer.setSegmentLabels(emptyList())
        rawSegLabels = emptyList()
        lastSegLabelsKey = null
    }

    /** 作业规划路径：grinder.full_path_pts 变化时绘制导航路径线（内容指纹去重） */
    // 内容指纹：用「点数 + hashCode」代替拼接整条路径字符串
    // （后者每拍都要把可达 2000 个点的列表拼成一份几十 KB 的字符串，等效整条路径复制
    //   一遍；同一套指纹策略见 updateGridmapFromWS 的栅格地图）
    private var lastPathSize = -1
    private var lastPathHash = 0
    /** 路径归属的地图名：与当前地图不同即视为切图，旧路径需清除 */
    private var lastPathMapName: String? = null
    /** 当前作业区域选区所属的地图名：与当前地图不同即视为切图，选区会话需整体复位 */
    private var regionMapName: String? = null
    private fun syncNavPath(pts: List<List<Double>?>?, force: Boolean = false) {
        if (pts == null) return
        val hash = pts.hashCode()
        val path = GrinderUtils.extractPathPoints(pts)
        if (!force && pts.size == lastPathSize && hash == lastPathHash) return
        lastPathSize = pts.size
        lastPathHash = hash
        navPathPoints = path
        LogUtils.d(
            "AutoFragment",
            "syncNavPath: raw=${pts.size} parsed=${path.size} force=$force map=${RobotManager.currentMapName.value}"
        )
        if (path.isNotEmpty()) {
            binding.incBlock2.mapContainer.setNavPath(path)
        } else {
            // 只清路径，**不能**用 clearNav()：clearNav 会连导航原点一起清
            // （state.navOriginX/Y + showNavOrigin），而本页原点标记只在 onOriginPicked 时
            // 设置一次、被清后无处回填 —— 清区域/结束作业/重连首帧 full_path_pts=[] 都会把它抹掉。
            // 与地图页的口径一致（那边也是 setNavPath(emptyList())）。
            binding.incBlock2.mapContainer.setNavPath(emptyList())
            binding.incBlock2.mapContainer.setNavSegExec(null)
            navSegExecRange = null
        }
        // 路径变化后重算"要执行的点区间"：段号是按折线上的点序号定义的，路径换了区间也要跟着换
        refreshNavSegExec()
    }

    /** 底图/引擎重建后强制恢复作业路径、段标签与区域轮廓。 */
    private fun restoreJobOverlays(
        path: List<List<Double>>? = null,
        labels: List<List<Double>>? = null,
        region: List<List<Double>>? = null,
    ) {
        val grinder = RobotManager.realtimeData.value?.grinder
        val pathPoints = path ?: grinder?.fullPathPts
        val segmentLabels = labels ?: grinder?.segmentLabels
        val regionPolygon = region ?: grinder?.regionPolygon
        if (pathPoints != null) syncNavPath(pathPoints, force = true)
        if (segmentLabels != null) syncSegmentLabels(segmentLabels)
        if (regionPolygon != null) syncRegionPolygon(regionPolygon)
    }

    /**
     * 段范围 + 段进度 → 地图折线上的路径着色区间 [SbNavExecRange]（点索引，含端点）。
     *
     * 段号 = 折线边序号：车机 segment_planner 把 path_px 的第 i 条边（点 i → 点 i+1）拆成第 i 段
     * （见 sbRosPackage segment_planner），故段 x 覆盖点 x 与点 x+1，段最大索引 = 拐点总数 - 2。
     * /segment_progress 文本 "cur/total" 的 total 就是段最大索引，拐点总数 P = total + 2。
     * 车机发布 /full_path（RViz，即 App 收到的 full_path_pts）时按 2000 点上限抽样
     * step = ceil(P/2000)（见 segment_planner._publish_full_path），抽样后第 k 个点 = 原始第 k*step 个
     * 拐点，故**原始索引 → App 点索引是除以 s**；取不到总段数时 s = 1。
     *
     * 三个边界：[from, to] = 本次要执行的点区间（段选择器口径）；doneTo = 已走完的终点
     * （段进度分子 = 已完成段数，段 0..cur-1 已走完，其末点原始索引 = cur）。
     *
     * @return null = 不需要区分（整条路径都用强调色、且没有已走完的段）
     */
    private fun buildNavExecRange(): SbNavExecRange? {
        val total = navSegTotal
        val last = navPathPoints.size - 1
        if (total <= 0 || last < 1) return null   // 段数/路径未知：无法换算，退化为整条同色
        val s = ceil((total + 2) / 2000.0).toInt().coerceAtLeast(1)
        val from = (selSegFrom / s).coerceIn(0, last)
        val lastSeg = if (selSegTo < 0) total else selSegTo
        val to = ((lastSeg + 1) / s).coerceIn(0, last)
        // 已走完的终点：分子 = 已完成段数，段 0..cur-1 的末点原始索引 = cur
        val done = if (navSegCurrent > 0) (navSegCurrent / s).coerceIn(0, last) else -1
        // 覆盖整条路径且没有已走完的段 = 等同现状（整条强调色）
        if (from <= 0 && to >= last && done < 0) return null
        return SbNavExecRange(from.coerceAtMost(to), to.coerceAtLeast(from), done)
    }

    /**
     * 计算并下发地图路径的着色区间：取本次执行段范围 [selSegFrom]/[selSegTo]
     * （来源是「开始作业」弹框确认的下发范围，见 [doStartJob]）+ 段进度分子 [navSegCurrent]
     * （已走完段 → 完成色），换算不出来（整条路径且无进度 / 段数未知）时下发 null = 整条强调色。
     *
     * 换算结果缓存进 [navSegExecRange]，值没变就不重复下发（本方法会被每条约 2Hz 的状态报文调到）。
     * 段号标签的过滤/重编号基准与它同源，每次一并刷新（[pushSegmentLabels]）。
     */
    private fun refreshNavSegExec() {
        val range = buildNavExecRange()
        if (range != navSegExecRange) {
            LogUtils.d(
                "AutoFragment",
                "navSegExec: path=${navPathPoints.size} total=$navSegTotal current=$navSegCurrent " +
                    "selected=$selSegFrom..$selSegTo range=$range"
            )
            navSegExecRange = range
            if (_binding != null) binding.incBlock2.mapContainer.setNavSegExec(range)
        }
        // 段号标签与路径着色的"出发点"同源：范围一变，标签的过滤/重编号基准也要跟着变
        pushSegmentLabels()
    }

    /** 车机下发的当前作业区域多边形（grinder.region_polygon，内容指纹去重）。
     *  用途是跨端一致：另一台手机框选后本机本地没有选区，靠这份数据把区域画出来；
     *  否则区域只存在于「本机框选那一次」的会话里，换台手机/重进页面就是空白。 */
    private var remoteRegionPoints: List<List<Double>>? = null
    private var lastRegionKey: String? = null
    private fun syncRegionPolygon(pts: List<List<Double>>?) {
        if (pts == null) return
        val key = pts.toString()
        if (key == lastRegionKey) return
        lastRegionKey = key
        remoteRegionPoints = pts
        // 作业运行/暂停期间，车机下发的 region_polygon 是本次作业的真实选区。
        // 重启后本地记忆可能还是上一次操作留下的区域，不能让它覆盖作业现场。
        if (isJobActiveNow() && pts.size >= 3) {
            selectedRegionPoints = pts
            persistLastRegionSelection(whole = false, points = pts, name = null)
        }
        renderPreviewArea()
    }

    private fun isJobActiveNow(): Boolean {
        val state = RobotManager.realtimeData.value?.jobState?.lowercase()
        return state == "running" || state == "paused"
    }

    /** 车机原样的段号标签（绝对 0-based，未过滤未重编号）；下发前由 [pushSegmentLabels] 换算 */
    private var rawSegLabels: List<SbSegmentLabel> = emptyList()

    /** 车机下发的段号标签（grinder.segment_labels，内容指纹去重）。
     *  与 full_path_pts 一样属于"大字段"，后端只在内容变化时随增量携带 ——
     *  未携带（null）时必须保持现状，不能当成"清空"，否则标签会随每条心跳被抹掉。 */
    private var lastSegLabelsKey: Int? = null
    private fun syncSegmentLabels(raw: List<List<Double>>?) {
        if (raw == null) return
        val key = raw.hashCode()
        if (key == lastSegLabelsKey) return
        lastSegLabelsKey = key
        rawSegLabels = SbSegmentLabel.fromRaw(raw)
        pushSegmentLabels()
    }

    /**
     * 按本次作业的出发点把段号标签换算后下发：出发点之前的段不发段号（那段在
     * OverlayRenderer.drawNavPath 里已经画成灰色的"本次不执行"，挂段号会与"灰色 = 不走"
     * 的语义打架，也让人误以为第一段要从灰色区数起），其余按出发点重新从 1 编号
     * （显示号 = 段号 - [selSegFrom] + 1）。
     *
     * [selSegFrom] = 0（整条路径作业）时等价于原样全画，与加这段换算之前逐像素相同。
     * 段数超过车机 segment_planner.MAX_SEGMENT_LABELS 时标签是等间隔抽样的，此时出发点上
     * 未必正好有标签，首个标签的号从它自己的相对号算起。
     */
    private fun pushSegmentLabels() {
        if (_binding == null) return
        val base = selSegFrom.coerceAtLeast(0)
        val shown = rawSegLabels.filter { it.index >= base }
            .map { it.copy(index = it.index - base) }
        binding.incBlock2.mapContainer.setSegmentLabels(shown)
    }

    /** 上次生效的步骤号：updatePositionAndTask 每条 WS 消息（约 2Hz）都会调用 setActiveStep，
     *  而 4 个步骤视图的样式重建（setBackgroundResource/setTypeface/setColorFilter）开销不小，
     *  步骤未变化时直接跳过。 */
    private var lastActiveStep = 0

    private fun setActiveStep(step: Int) {
        if (step == lastActiveStep) return
        lastActiveStep = step
        val steps = listOf(binding.incBlock1.step1, binding.incBlock1.step2, binding.incBlock1.step3, binding.incBlock1.step4)
        val bgActive = R.drawable.bg_step_active
        val bgInactive = R.drawable.bg_step_inactive
        // 步骤指示器配色跟随主题（修复浅色主题下硬编码灰色/固定红色不协调）
        val colors = ThemeManager.currentColors
        val textActive = colors.accentCyan.onColor()
        val textInactive = colors.textDim
        val labelActive = colors.accentColor
        val labelInactive = colors.textDim

        steps.forEachIndexed { index, layout ->
            val circle = layout.getChildAt(0) as TextView
            val label = layout.getChildAt(1) as TextView
            // 第3个child是箭头ImageView（Step 4没有箭头）
            if (index + 1 == step) {
                circle.setBackgroundResource(bgActive)
                circle.setTextColor(textActive)
                label.setTextColor(labelActive)
                label.setTypeface(null, android.graphics.Typeface.BOLD)
                // 显示箭头
                if (layout.childCount > 2) {
                    val arrow = layout.getChildAt(2) as ImageView
                    arrow.visibility = View.VISIBLE
                    arrow.setColorFilter(labelActive)
                }
            } else {
                circle.setBackgroundResource(bgInactive)
                circle.setTextColor(textInactive)
                label.setTextColor(labelInactive)
                label.setTypeface(null, android.graphics.Typeface.NORMAL)
                // 隐藏箭头
                if (layout.childCount > 2) {
                    val arrow = layout.getChildAt(2) as ImageView
                    arrow.visibility = View.GONE
                }
            }
        }
    }

    private fun initSpeedControls() {
        // 直行速度（0~500 mm/s，松手下发作业巡航速度）
        binding.incBlock2.sbLinear.setRange(0f, 500f)
        binding.incBlock2.sbLinear.value = linearSpeed.toFloat()
        binding.incBlock2.sbLinear.onValueChanged = { v -> linearSpeed = v.toDouble() }
        binding.incBlock2.sbLinear.onValueChangeFinished = { applyWorkSpeed() }

        // VFD 转速（松手下发磨盘转速）；上限以车机下发量程为准，Config 只是离线兜底
        binding.incBlock2.sbVfd.setRange(ControlSpeedStore.vfdMin.value, ControlSpeedStore.vfdMax.value)
        binding.incBlock2.sbVfd.value = vfdSpeed.toFloat()
        binding.incBlock2.sbVfd.onValueChanged = { v -> vfdSpeed = v.toDouble() }
        binding.incBlock2.sbVfd.onValueChangeFinished = { applyVfdSpeed() }

        // 旋转速度（0~100%，松手下发作业转向角速度）
        binding.incBlock2.sbAngular.setRange(0f, 100f)
        binding.incBlock2.sbAngular.value = angularSpeed.toFloat()
        binding.incBlock2.sbAngular.onValueChanged = { v -> angularSpeed = v.toDouble() }
        binding.incBlock2.sbAngular.onValueChangeFinished = { applyWorkTurnSpeed() }
    }

    /** 下发磨盘转速到 VFD */
    private fun applyVfdSpeed() {
        sendWorkingSetting("磨盘转速") { robotApi?.setVfdSpeed(vfdSpeed.toFloat()) }
    }

    /** 下发作业巡航速度（滑杆 mm/s → m/s），执行端 path_follower 实时应用 */
    private fun applyWorkSpeed() {
        val v = ControlSpeedStore.workSpeedMs()
        sendWorkingSetting("作业速度") { robotApi?.setWorkingParams(workSpeed = v) }
    }

    /** 下发作业转向角速度（滑杆 % → rad/s），执行端 path_follower 实时应用 */
    private fun applyWorkTurnSpeed() {
        val w = ControlSpeedStore.workTurnSpeedRadS()
        sendWorkingSetting("转向速度") { robotApi?.setWorkingParams(turnSpeed = w) }
    }

    /** 压力调节（0~300N，松手下发磨盘压力） */
    private fun initPressureControl() {
        binding.incBlock2.sbPressure.value = pressure.toFloat()
        binding.incBlock2.sbPressure.onValueChanged = { v -> pressure = v.toDouble() }
        binding.incBlock2.sbPressure.onValueChangeFinished = {
            sendWorkingSetting("压力") { robotApi?.setGrinderPressure(pressure.toFloat()) }
        }
    }

    /**
     * 参数值同步：订阅共享存储，「遥控」界面调节后本界面同步回填
     * （程序化赋值不触发回调，故不会反向再写回存储、也不会误下发指令）
     */
    private fun subscribeSpeedStore() {
        ControlSpeedStore.pressureN.collectLatestWhileStarted(viewLifecycleOwner) { v ->
            if (binding.incBlock2.sbPressure.value != v) binding.incBlock2.sbPressure.value = v
        }
        ControlSpeedStore.vfdRpm.collectLatestWhileStarted(viewLifecycleOwner) { v ->
            if (binding.incBlock2.sbVfd.value != v) binding.incBlock2.sbVfd.value = v
        }
        // 车机量程到达后同步滑条上限（权威值在车机，见 sbRos/utils/grinder_hw.py）
        ControlSpeedStore.vfdMax.collectLatestWhileStarted(viewLifecycleOwner) { m ->
            binding.incBlock2.sbVfd.setRange(ControlSpeedStore.vfdMin.value, m)
        }
        ControlSpeedStore.linearMmS.collectLatestWhileStarted(viewLifecycleOwner) { v ->
            if (binding.incBlock2.sbLinear.value != v) binding.incBlock2.sbLinear.value = v
        }
        ControlSpeedStore.angularPercent.collectLatestWhileStarted(viewLifecycleOwner) { v ->
            if (binding.incBlock2.sbAngular.value != v) binding.incBlock2.sbAngular.value = v
        }
    }

    // ───────────────────────────────────────────────
    // 原点警告（导航操作入口已全部移至「地图」界面）
    // ───────────────────────────────────────────────
    private fun initOriginWarning() {
        // 未标原点警告条：点击进入地图标注原点
        binding.incBlock2.llOriginWarning.setOnClickListener {
            launchOriginPick()
        }
    }

    /** 进入地图十字准星标注原点 */
    private fun launchOriginPick() {
        originPickLauncher.launch(Intent(requireContext(), MapPickActivity::class.java).apply {
            putExtra(MapPickActivity.EXTRA_TITLE, "标注原点")
            putExtra(MapPickActivity.EXTRA_SHOW_RESET, true)
            putExtra(MapPickActivity.EXTRA_CENTER_ON_ROBOT, true)
        })
    }

    /**
     * 暂停框里点「重新定位」：进地图标原点页重标机器人位姿。
     *
     * 进页面先居中到机器人当前位置（位姿可能已经跳偏，但作业区域就在附近，比居中到原点
     * 更接近现场）。页面里还有「自动定位」（全局搜索）与「标点定位」，操作员按现场情况选。
     */
    private fun startPauseRelocate() {
        pauseRelocatePending = true
        originPickLauncher.launch(Intent(requireContext(), MapPickActivity::class.java).apply {
            putExtra(MapPickActivity.EXTRA_TITLE, "重新定位")
            putExtra(MapPickActivity.EXTRA_SHOW_RESET, true)
            putExtra(MapPickActivity.EXTRA_CENTER_ON_ROBOT, true)
        })
    }

    /** 重定位中途返回：作业仍暂停才重弹暂停框（作业已在别处结束/继续则不打扰） */
    private fun reShowPauseDialogIfPaused() {
        if (jobState() != "paused") return
        lastPauseNotice?.let { presentPauseDialog(it) }
    }

    /**
     * 地图标注原点：设置成功后地图显示原点标记。
     *
     * @param onSuccess 定位成功（后端已验证置信度达标）后的回调，用于暂停框重定位成功后
     *                  自动续作业；从「未标原点」警告条进来的普通标原点不传。
     */
    private fun onOriginPicked(
        worldX: Double,
        worldY: Double,
        worldAngle: Double,
        onSuccess: (() -> Unit)? = null,
    ) {
        viewLifecycleOwner.lifecycleScope.launch {
            val ok = guardedOperation(
                loadingMsg = "定位中...",
                okText = "标点成功",
                actionName = "标点定位",
                onLog = { type, msg -> getLogAdapter()?.addLog(msg, type) },
            ) {
                val originResult = RobotManager.setRobotOrigin(worldX, worldY, worldAngle)
                if (originResult == null || originResult["success"] != true) {
                    throw OperationFailedException(
                        "定位失败",
                        originResult?.get("message") as? String ?: "网络异常或后端未响应，请确认机器人在线后重试"
                    )
                }
                binding.incBlock2.mapContainer.navOriginX = worldX
                binding.incBlock2.mapContainer.navOriginY = worldY
                binding.incBlock2.mapContainer.invalidate()
            }
            if (!ok || onSuccess == null) return@launch
            // 成功卡片会停留 2s（见 CommonLoadingDialog.showResult），等它收掉再发续作业，
            // 否则两个弹层叠在一起，操作员看不清到底哪一步成功了
            delay(2000)
            onSuccess()
        }
    }

    // ───────────────────────────────────────────────
    // 作业参数
    // ───────────────────────────────────────────────
    private fun initWorkingParams() {
        // 路径方案（不框选区域时默认对整张地图出路径；点「作业区域」行可改为框选）
        selectedPathVariant = Config.Grinder.PATH_VARIANT_ORDER.first()
        setPathVariantLabel()
        binding.incBlock2.llPathVariantRow.setOnClickListener { showPathVariantDialog() }

        // 工作宽度 / 车体宽度：选路径前就要定（行距 = 工作宽度、边界内缩 = 工作宽度/2、
        // 避障安全半径取两者较大值），所以与「作业区域 / 路径方案」同区，不放进开始弹框。
        // 只在交互结束时下发（滑杆松手 / 加减号一次按压结束），避免长按连发刷请求；
        // 下发成功后车机会按新值重建掩码并重算路径（见 segment_planner._on_plan_geometry_changed）。
        binding.incBlock2.sbWorkWidth.value = workingWidth
        binding.incBlock2.sbRobotWidth.value = robotWidth
        binding.incBlock2.sbWorkWidth.onValueChanged = { if (!editLocked) workingWidth = it }
        binding.incBlock2.sbRobotWidth.onValueChanged = { if (!editLocked) robotWidth = it }
        binding.incBlock2.sbWorkWidth.onValueChangeFinished = {
            if (editLocked) {
                // 作业进行中不许改（与作业区域/路径方案同口径）：宽度变了但已下发路径不变，
                // 会出现界面参数与实际行距对不上。程序化回填不触发回调，直接退回原值。
                binding.incBlock2.sbWorkWidth.value = workingWidth
                warnEditingLocked()
            } else {
                workingWidth = it
                refreshStep3Label()
                sendWidthParams()
            }
        }
        binding.incBlock2.sbRobotWidth.onValueChangeFinished = {
            if (editLocked) {
                binding.incBlock2.sbRobotWidth.value = robotWidth
                warnEditingLocked()
            } else {
                robotWidth = it
                refreshStep3Label()
                sendWidthParams()
            }
        }

        // 开始段 / 结束段 在「开始作业」确认弹框内调节（见 startJob）。

        // 停障：开（默认）才判障停车，关则完全不判障、车照走。下发链路：后端 /obstacle-mode
        // → region_server 0x1508 → 执行端 path_follower._obstacle_mode_cb。每次作业收尾车机会
        // 自动复位回「开」（region_server._reset_obstacle_mode），WS 回填会再把 chip 拨回「开」。
        binding.incBlock2.cgObstacle.setOnCheckedStateChangeListener { _, ids ->
            if (syncFromWs) return@setOnCheckedStateChangeListener
            val mode = when (ids.firstOrNull()) {
                R.id.chipObsOff -> Config.Grinder.OBSTACLE_OFF
                else -> Config.Grinder.OBSTACLE_STOP
            }
            sendWorkingSetting("停障开关") { robotApi?.setObstacleMode(mode) }
        }

        binding.incBlock1.step3.setOnClickListener { showRuntimeSettings() }
        refreshStep3Label()
    }

    /**
     * 下发工作宽度 / 车体宽度（0x1507）
     *
     * **每次都把两个值一起带上**：后端 /path/working/params 是部分更新，但车机
     * region_server 对 0x1507 里缺省的字段会退回硬编码默认值（工作宽 2.0 / 车宽 2.5），
     * 只推一个会把另一个悄悄改回默认，所以这里始终发全量。
     */
    private fun sendWidthParams() {
        val w = workingWidth
        val rw = robotWidth
        sendWorkingSetting("工作宽度/车体宽度") {
            robotApi?.setWorkingParams(workingWidth = w, robotWidth = rw)
        }
    }

    /** 把工作宽度 / 车体宽度同步到顶部步骤条 Step 3（点击可集中调节全部运行参数） */
    private fun refreshStep3Label() {
        binding.incBlock1.tvStep3Label.setTextIfChanged(
            "设置：宽 ${Fmt.n2(workingWidth)} / 车体 ${Fmt.n2(robotWidth)} m"
        )
    }

    /** Step 2：区域与路径方案集中入口，选择动作复用原对话框。 */
    private fun showAutoJobSettings() {
        if (_binding == null) return
        AutoJobSettingsDialog.show(
            context = requireContext(),
            regionText = binding.incBlock2.tvRegionName.text?.toString().orEmpty()
                .ifBlank { getString(R.string.auto_8) },
            variantText = binding.incBlock2.tvPathVariant.text?.toString().orEmpty(),
            onChooseRegion = { openRegionPicker(keepParent = true) },
            onChooseVariant = { showPathVariantDialog(keepParent = true) },
            onConfirmed = { refreshJobSettingsAfterConfirm() },
        )
    }

    /**
     * 「作业设置」确认时做一次显式刷新。
     *
     * 子选择框会即时更新本地状态，但路径大字段可能因 WS 增量去重或车机重启而不在
     * 当前快照里。确认动作补推当前选区与方案，触发一次权威路径重发/重算；作业进行中
     * 只刷新本页显示，不再改写车机正在执行的现场。
     */
    private fun refreshJobSettingsAfterConfirm() {
        syncRegionName(RobotState.latestData)
        setPathVariantLabel()
        restoreJobOverlays()
        if (isJobLockedNow()) return

        viewLifecycleOwner.lifecycleScope.launch {
            if (!isAdded) return@launch
            val api = robotApi ?: return@launch
            val regionOk = when {
                wholeMapMode -> {
                    val r = runCatching { api.clearSelectedRegion() }.getOrNull()
                    (r is ApiResult.Success).also { if (it) regionSynced = true }
                }
                selectedRegionPoints != null -> pushSelectedRegion(selectedRegionPoints!!)
                else -> true
            }
            if (!regionOk) {
                toast("作业设置已保存，路径刷新失败，请检查连接后重试")
                return@launch
            }
            val result = robotApi?.setPathVariant(
                GrinderUtils.variantToBackend(selectedPathVariant),
                selectedEdgeSweep,
            )
            if (result !is ApiResult.Success) {
                toast((result as? ApiResult.Error)?.message ?: "路径刷新失败，请重试")
            }
        }
    }

    /**
     * Step 3：集中调节左右两栏原先分散的运行参数。
     *
     * 弹框中的控件只负责取值，落值仍写回 AutoFragment 的同一份状态/ControlSpeedStore，
     * 再调用现有下发函数；宽度沿用作业中的编辑锁。
     */
    private fun showRuntimeSettings() {
        if (_binding == null) return
        AutoRuntimeSettingsDialog.show(
            context = requireContext(),
            workingWidth = workingWidth,
            robotWidth = robotWidth,
            pressureN = pressure.toFloat(),
            vfdRpm = vfdSpeed.toFloat(),
            vfdMin = ControlSpeedStore.vfdMin.value,
            vfdMax = ControlSpeedStore.vfdMax.value,
            linearMmS = linearSpeed.toFloat(),
            angularPercent = angularSpeed.toFloat(),
            obstacleStop = binding.incBlock2.cgObstacle.checkedChipId != R.id.chipObsOff,
            geometryLocked = isJobLockedNow(),
            onWidthsChanged = { w, rw ->
                if (isJobLockedNow()) {
                    warnEditingLocked()
                } else {
                    workingWidth = w
                    robotWidth = rw
                    binding.incBlock2.sbWorkWidth.value = workingWidth
                    binding.incBlock2.sbRobotWidth.value = robotWidth
                    refreshStep3Label()
                    sendWidthParams()
                }
            },
            onPressureChanged = { value ->
                pressure = value.toDouble()
                binding.incBlock2.sbPressure.value = value
                sendWorkingSetting("压力") { robotApi?.setGrinderPressure(value) }
            },
            onVfdChanged = { value ->
                vfdSpeed = value.toDouble()
                binding.incBlock2.sbVfd.value = value
                applyVfdSpeed()
            },
            onLinearChanged = { value ->
                linearSpeed = value.toDouble()
                binding.incBlock2.sbLinear.value = value
                applyWorkSpeed()
            },
            onAngularChanged = { value ->
                angularSpeed = value.toDouble()
                binding.incBlock2.sbAngular.value = value
                applyWorkTurnSpeed()
            },
            onObstacleChanged = { stop -> applyObstacleMode(stop) },
        )
    }

    /** 弹框停障开关与左栏 chip 同步，随后走同一个 /obstacle-mode 下发入口。 */
    private fun applyObstacleMode(stop: Boolean) {
        val chipId = if (stop) R.id.chipObsStop else R.id.chipObsOff
        if (binding.incBlock2.cgObstacle.checkedChipId != chipId) {
            syncFromWs = true
            binding.incBlock2.cgObstacle.check(chipId)
            syncFromWs = false
        }
        val mode = if (stop) Config.Grinder.OBSTACLE_STOP else Config.Grinder.OBSTACLE_OFF
        sendWorkingSetting("停障开关") { robotApi?.setObstacleMode(mode) }
    }

    /**
     * 下发一组滑杆/开关类作业设置（连续微调场景，不弹阻塞 loading）：
     * 成功静默不回显；失败 → 弹【必须手动关闭】的失败框并写入操作日志，保证用户看清原因。
     */
    private fun sendWorkingSetting(tag: String, block: suspend () -> ApiResult<ApiResponse>?) {
        viewLifecycleOwner.lifecycleScope.launch {
            if (!isAdded) return@launch
            when (val r = block()) {
                is ApiResult.Success -> Unit
                is ApiResult.Error -> {
                    getLogAdapter()?.addLog("${tag}设置失败：${r.message}", "error")
                    ActionFailDialog.show(requireContext(), r.message ?: "请重试", "${tag}设置失败")
                }
                null -> {
                    getLogAdapter()?.addLog("${tag}设置失败：未连接机器人", "error")
                    ActionFailDialog.show(requireContext(), "未连接机器人", "${tag}设置失败")
                }
            }
        }
    }

    /** 路径方案选择（自定义对话框：编号 + 说明 + 对勾 + 贴边补扫开关） */
    private fun showPathVariantDialog(keepParent: Boolean = false) {
        // 同 openRegionPicker：点击瞬间按最新 WS 数据判定，不用 editLocked 缓存
        if (isJobLockedNow()) {
            warnEditingLocked()
            return
        }
        com.subei.ros2grindmaster.widget.dialog.robot.RobotPathVariantDialog.show(
            requireContext(),
            selectedPathVariant,
            selectedEdgeSweep,
            keepParent = keepParent,
        ) { v, edgeSweep -> onPathVariantClicked(v, edgeSweep) }
    }

    /**
     * 把「方案N·贴边(N)」同步到左栏参数行，再刷新顶部步骤条 Step 2
     * （Step 2 对应「选作业区域 + 选路径方案」两件事，见 [refreshStep2Label]）。
     *
     * 两处口径必须一致，所以只在这里拼字符串 —— 原先 5 个地方各自给 tvPathVariant 赋值
     * （初始化 / 点击 / 失败回滚 / WS 回填两处），再加一处步骤条就要维护 10 处。
     */
    private fun setPathVariantLabel() {
        val text = if (selectedEdgeSweep) "方案$selectedPathVariant·贴边" else "方案$selectedPathVariant"
        binding.incBlock2.tvPathVariant.setTextIfChanged(text)
        AutoJobSettingsDialog.updateValues(
            regionText = binding.incBlock2.tvRegionName.text?.toString().orEmpty()
                .ifBlank { getString(R.string.auto_8) },
            variantText = text,
        )
        refreshStep2Label()
    }

    /**
     * 顶部步骤条 Step 2 汇总「作业区域 + 路径方案」两件事的当前选中值，
     * 形如「全部地图 · 方案3」「区域 35.07 ㎡ · 方案3」。
     *
     * 区域文案直接取左栏「作业区域」行（[syncRegionName] 是它唯一的写入点，口径天然一致），
     * 避免这里再抄一遍 wholeMapMode/regionStats 的判定。
     */
    private fun refreshStep2Label() {
        val region = binding.incBlock2.tvRegionName.text?.toString().orEmpty().ifBlank { "全部地图" }
        val variant = binding.incBlock2.tvPathVariant.text?.toString().orEmpty()
        binding.incBlock1.tvStep2Label.setTextIfChanged("$region · $variant")
    }

    private fun onPathVariantClicked(v: Int, edgeSweep: Boolean) {
        if (syncFromWs) return
        val prevVariant = selectedPathVariant
        val prevSweep = selectedEdgeSweep
        selectedPathVariant = v
        selectedEdgeSweep = edgeSweep
        setPathVariantLabel()
        // 前端方案编号(1~24) → 后端 variant(0~23)
        viewLifecycleOwner.lifecycleScope.launch {
            if (!isAdded) return@launch
            val ok = guardedOperation(
                loadingMsg = "正在下发路径方案$v...",
                okText = if (edgeSweep) "路径方案${v}·贴边已下发" else "路径方案${v}已下发",
                actionName = "下发路径方案",
                onLog = { type, msg -> getLogAdapter()?.addLog(msg, type) },
            ) {
                // 全图模式下首次切方案：先确保后端已有全图路径（空多边形触发），
                // 否则 segment_planner 无选区，方案重生成会被忽略
                if (!ensureRegionSynced()) {
                    throw OperationFailedException("方案下发失败", "作业区域同步失败，请重试")
                }
                val r = robotApi?.setPathVariant(GrinderUtils.variantToBackend(v), edgeSweep)
                if (r !is ApiResult.Success) {
                    throw OperationFailedException("方案下发失败", (r as? ApiResult.Error)?.message ?: "未连接")
                }
            }
            // 下发失败（如作业进行中被后端拒绝）：回滚选中态，避免显示成已切换
            if (!ok) {
                selectedPathVariant = prevVariant
                selectedEdgeSweep = prevSweep
                setPathVariantLabel()
            } else {
                // 换方案 = 整条路径按新方案重算，段的划分与段数都变了，旧方案上选的段号已无意义：
                // 复位成「1 ~ 末尾」（内部 0 / -1），并当作"没选过"（[selSegTouched] = false），
                // 于是下次开始作业时起始段默认取当前进度段（新作业即第 1 段），
                // 不会拿着旧方案的段号去开新方案。
                selSegFrom = 0
                selSegTo = -1
                selSegTouched = false
                refreshNavSegExec()
                // 新方案 = 新一轮作业：上一轮已走轨迹不再属于这条路径，先清掉避免连成一条线
                clearTrail()
            }
        }
    }

    /** 用 WS 推送的最新作业参数回填 UI（不回发接口） */
    private fun syncWorkParams(data: RealtimeData?) {
        syncFromWs = true
        val gr = data?.grinder
        gr?.workingWidth?.let { workingWidth = it }
        gr?.robotWidth?.let { robotWidth = it }
        // 两个步进器同步显示后端值；用户正按住调节时不回填（否则会把手指下的值顶走），
        // 值没变则不重绘（本函数每拍 WS 都会走一遍）。按 0.001 容差比较：value 由
        // progress×步长还原，浮点末位不会与下发的两位小数严格相等
        if (!binding.incBlock2.sbWorkWidth.isUserInteracting &&
            abs(binding.incBlock2.sbWorkWidth.value - workingWidth) > 0.001f
        ) {
            binding.incBlock2.sbWorkWidth.value = workingWidth
        }
        if (!binding.incBlock2.sbRobotWidth.isUserInteracting &&
            abs(binding.incBlock2.sbRobotWidth.value - robotWidth) > 0.001f
        ) {
            binding.incBlock2.sbRobotWidth.value = robotWidth
        }
        // path_variant 走顶层冗余字段（后端与 grinder 子对象保持一致）
        data?.pathVariant?.let { v ->
            selectedPathVariant = GrinderUtils.variantFromBackend(v)
            setPathVariantLabel()
        }
        gr?.edgeSweep?.let { es ->
            selectedEdgeSweep = es
            setPathVariantLabel()
        }
        refreshStep3Label()
        // 停障回填：只认 stop/off（detour 已停用，后端若残留旧值不跟随 —— 跟着改会让
        // 界面出现一个已经停用的状态）。作业收尾车机复位为 stop，这里会把 chip 拨回「开」
        gr?.obstacleMode?.let {
            val id = if (it == Config.Grinder.OBSTACLE_OFF) R.id.chipObsOff else R.id.chipObsStop
            if (binding.incBlock2.cgObstacle.checkedChipId != id) binding.incBlock2.cgObstacle.check(id)
        }
        syncFromWs = false
    }

    /**
     * 作业控制（直驱后端 /api/v1/region/start|stop|abort）
     *
     * 只有两个按钮：主按钮 开始 ⇄ 暂停 ⇄ 继续（同一个按钮按 /job_state 切文案与动作），
     * 另一个是 结束（作废现场 + 清选区，需重新框选）。
     */
    private fun initWorkControls() {
        binding.incBlock2.btnStartWork.setOnClickListener {
            // 自愈窗口内不发车: 车机正在重启滤波器, 此刻"继续"没有定位基准,
            // 车机侧也会拒(region_server 0x1503/0x1505 的 _loc_healing_now 守卫)
            if (isLocHealingNow()) {
                toast("定位正在自动修复，请稍候（约 30 秒）")
                return@setOnClickListener
            }
            // 运行中点即为"暂停"(0x1504, 可续)；其余(空闲/就绪/已暂停)都是"开始"(0x1503)，
            // 其中已暂停时车机会接着补齐剩余段 —— 也就是"继续"。
            if (resolveJobUi() == JobUiState.Running) pauseJob() else startJob()
        }
        // 结束作业（region_server 0x1509）: 与"暂停(可续)"不同 —— 车机作废已算好的段/进度/选区,
        // 后端选区缓存一并清空, 必须重新框选才能作业, 故加二次确认。
        binding.incBlock2.btnAbortWork.setOnClickListener {
            // 无 WS 数据时不拦：状态未知，宁可把"结束"发给后端裁决，也不能假装空闲
            val latest = RobotState.latestData
            if (latest != null && resolveJobUi(latest) == JobUiState.Idle) {
                toast("当前没有进行中的作业")
                return@setOnClickListener
            }
            SbConfirmDialog.show(
                context = requireContext(),
                title = "结束作业",
                message = "结束将清空当前进度与已选作业区域，之后需重新框选才能作业。确定结束？",
                confirmText = "确定结束",
                danger = true
            ) {
                // 确认框可能开了一会儿：期间作业可能已自然跑完，此时再 abort 会把
                // 刚完成的轨迹/路径/选区一起清掉，只提示不发送。
                // WS 断流（latestData=null）不算"已结束"，照常下发让后端裁决。
                val latestNow = RobotState.latestData
                if (latestNow != null && resolveJobUi(latestNow) == JobUiState.Idle) {
                    toast("作业已结束")
                } else {
                    doAbortJob()
                }
            }
        }
        // 左侧面板隐藏时，地图上的紧凑按钮复用同一套启停逻辑。
        binding.incBlock2.btnCompactStartWork.setOnClickListener {
            binding.incBlock2.btnStartWork.performClick()
        }
        binding.incBlock2.btnCompactAbortWork.setOnClickListener {
            binding.incBlock2.btnAbortWork.performClick()
        }
    }

    /** 当前作业状态（车机 /job_state 透传）：running/paused/ready/idle，无数据按 idle 处理 */
    private fun jobState(): String = RobotState.latestData?.jobState ?: "idle"

    /**
     * 是否处于车机定位自愈窗口（约 30s）：job_state=paused 且 pause_reason=loc_healing。
     *
     * 直接读 [RobotState.latestData]（不读界面缓存），页面被覆盖/刚重建时也能拦住发车。
     * 兼容灰度: 主控未同步升级时 pause_reason 可能是车机原始 JSON，一并认。
     */
    private fun isLocHealingNow(): Boolean {
        val d = RobotState.latestData ?: return false
        if (d.jobState != "paused") return false
        val code = d.pauseReason.orEmpty()
        return code == "loc_healing" || code.contains("\"loc_healing\"")
    }

    /**
     * 作业流程状态：开始/暂停/继续/结束的按钮文案、可用性、编辑锁与进度展示
     * 统一从这里取，避免各处重复拼 `jobState`/`robotMode` 字符串。
     *
     * 旧后端/车机重启边界可能 robot_mode 已进 job 而 job_state 仍是 idle，
     * 这种情况按 Running 处理（与历史 inJob 判定一致）。
     */
    private enum class JobUiState { Idle, Ready, Running, Paused }

    private fun resolveJobUi(data: RealtimeData? = RobotState.latestData): JobUiState = when {
        data?.jobState == "running" -> JobUiState.Running
        data?.jobState == "paused" -> JobUiState.Paused
        data?.robotMode == "job" -> JobUiState.Running
        data?.jobState == "ready" -> JobUiState.Ready
        else -> JobUiState.Idle
    }

    /**
     * 作业锁定：作业进行中禁止改「作业区域 / 路径方案」，结束后自动恢复。
     *
     * 判定直接复用 [updatePositionAndTask] 里的 `inJob`（robot_mode=job 或 job_state=paused）：
     * running 与暂停可续都算"没结束"，ready（有路径未开工）与 idle 才放开 —— 与
     * 主按钮三态、进度卡口径一致。区域/路径行保持正常颜色、只拦点击入口
     * （见 [openRegionPicker] / [showPathVariantDialog]），这样用户点得到"为什么不能改"的提示；
     * 工作宽度/车体宽度则直接禁用输入并弱化数值（见函数内）。
     */
    private fun applyEditLock(locked: Boolean) {
        if (_binding == null || locked == editLocked) return
        editLocked = locked
        // 工作宽度/车体宽度决定行距、边界内缩与路径，属于"开工前参数"：
        // 作业中锁住输入（点击/拖动都无效），避免界面值与车机实际规划不一致。
        listOf(binding.incBlock2.sbWorkWidth, binding.incBlock2.sbRobotWidth).forEach {
            it.dimWhenDisabled = true
            it.isEnabled = !locked
        }
    }

    /** 作业锁定时的统一提示 */
    private fun warnEditingLocked() = toast("作业进行中，结束后才能修改")

    /**
     * 点击瞬间的作业锁判定（不读 [editLocked] 缓存）。
     *
     * [editLocked] 只在本页可见时由 [updatePositionAndTask] 刷新；以下窗口它可能过期：
     * - 视图重建后、下一条 WS 到达前（最长约 0.5s，断线时更久）；
     * - 被全屏页（如选图页）覆盖期间，本页 STARTED 收集器已停。
     * 而 [RobotState.latestData] 由 WS 线程持续更新，与界面生命周期无关，故入口拦截用它。
     */
    private fun isJobLockedNow(): Boolean {
        val ui = resolveJobUi()
        return ui == JobUiState.Running || ui == JobUiState.Paused
    }

    /**
     * 作业完成检测 → 弹自定义完成框。
     *
     * 判定：本次作业跑过（出现过 running）+ 出现过段进度满(N/N 100%) + 当前已回到 idle。
     * 加"进度满"前置条件是为了区分两种同样回到 idle 的路径：
     * - 自然跑完：segment_planner 先发 "N/N 已完成 100%" 再发 job_state=idle → 弹框
     * - 结束作业(abort)：_reset_job 把进度清空为 ""、状态置 idle → 不弹框
     * 加"跑过"前置条件是为了避免刚进页面时用历史残留状态误弹。
     *
     * 不比较"上一拍是不是 running"：进度与状态分属两条 ROS 话题，合并快照里可能
     * 先后到达；若 idle 先到（此时进度还是 97%），比上一拍就会漏掉这次完成。
     *
     * @param seg 本拍段进度（同一拍只在 [updatePositionAndTask] 解析一次）
     */
    private fun detectJobComplete(data: RealtimeData?, seg: GrinderUtils.SegmentInfo) {
        val js = data?.jobState ?: "idle"
        // 必须带 100% 一起判：执行期进度只封顶到 99%，会出现 "47/47 已完成 99%" 这种
        // 分数满但未完成的报文，只看分数会把"最后一秒结束作业"误判成完成。
        if (seg.total > 0 && seg.current >= seg.total && seg.percent >= 100) jobProgressFull = true
        if (js == "running") {
            // 新一轮开始（idle/ready → running）才清标记：此时上一条作业的 100% 进度
            // 可能还没被新进度覆盖，先记满再清，避免误弹；running 期间不能无条件清，
            // 否则"进度满"与"job_state=idle"分两拍到达时会被清掉而漏弹。
            if (lastJobState != "running" && lastJobState != "paused") {
                jobProgressFull = false
                jobRanThisRound = false
            }
            jobRanThisRound = true
        }
        val finished = jobProgressFull && jobRanThisRound && js == "idle"
        lastJobState = js
        if (!finished) return

        jobProgressFull = false
        jobRanThisRound = false
        val ctx = context ?: return
        val area = (data?.regionStats ?: regionCache)?.totalAreaM2
        // 口径换算：/segment_progress 的分母是**段最大索引**（车机 len(segments)-1），
        // 弹框要的是段数，故 +1（同上文 startJob 里的 segCount）。分母不可用时传 0，
        // 弹框显示 "--" 而不是假的 "1 段"。
        JobCompleteDialog.show(ctx, if (seg.total > 0) seg.total + 1 else 0, area?.let { Fmt.area(it) })
        refreshJobRecord()
    }

    /**
     * 拉取后端最近一条作业记录，回填完成弹框的本次明细（作业时长/作业面积/完成段数）。
     *
     * 延时 1s 再拉：后端 sweep_record.tick() 每秒才跑一次收尾（写结束时刻 + 累加当日统计），
     * 完成信号到达 App 时记录可能还没收尾，立即拉会拿到 0 时长；弹框已关闭则忽略。
     */
    private fun refreshJobRecord() {
        viewLifecycleOwner.lifecycleScope.launch {
            delay(1000)
            val api = robotApi ?: return@launch
            // 只取最新一条（本次作业）；更早的记录是别的作业，不能拿来填本次明细
            val rec = when (val r = api.fetchSweepRecords(1)) {
                is ApiResult.Success -> r.data?.records?.firstOrNull()
                else -> null
            } ?: return@launch
            // 记录若仍在收尾（时长/面积为 0），后端返回 0 值，弹框那边只补有值的项。
            // 段数：后端 sweep_record.segment_total 已是"总段数"口径（写入时由 /segment_progress
            // 的分母 +1 得来，见 app/services/sweep_record.py），但它取自作业开始那一刻的进度，
            // 增量规划期间分母会一路变大 —— 记录值可能明显偏小。而此刻 /segment_progress
            // 已是收尾真实值（弹框弹出时就用它填过），故只在记录值不小于已知段数时才覆盖，
            // 避免把已经正确的段数改小。已知值取不到（=0）时不拦。
            val knownSegCount = if (navSegTotal > 0) navSegTotal + 1 else 0
            JobCompleteDialog.update(
                segments = rec.segmentTotal.takeIf { it >= knownSegCount } ?: 0,
                areaText = rec.areaM2.takeIf { it > 0 }?.let { Fmt.area(it) },
                durationText = formatDuration(rec.durationSec),
            )
            // 本次已收尾，刷新"每段耗时"基准，让下一次开始作业的预计时长吃到本次实测
            refreshJobPacing()
        }
    }

    /**
     * 「作业开始」确认框能否成立 —— 与后端 check_task_start_available 同一判据。
     *
     * job_state=ready 只说明车机手里有算好的段，不代表车机还接得了活：顶层模式非空闲
     * （手动/建图/导航/作业中/充电中/升级中）时后端 0x1503 会以 409 拒绝。两边必须同一
     * 判据，否则非空闲模式下弹框会一闪而过（弹出即被 [dismissJobStartIfStale] 关掉）。
     *
     * 模式未知（快照缺失）时不拦：WS 断流时 latestData 会被重置，照判会把刚弹出的框误关，
     * 那种情况交给后端裁决。
     */
    private fun canStartNewJob(): Boolean {
        if (jobState() != "ready") return false
        val mode = RobotState.latestData?.robotMode ?: return true
        return mode == "idle"
    }

    /**
     * 多平板并发：本机弹着「作业开始」确认框期间，另一台平板可能已经把作业开起来，或者
     * 把车机切去导航/建图/手动。此刻这份确认框里的段范围已经不成立，再点「开始作业」会把
     * 别人正在跑的作业整个顶掉 —— 所以门禁一失效就自行关闭。
     *
     * 为什么不能只看 job_state：/job_state 只由 segment_planner 发布，切导航/建图/手动
     * 根本不碰它（详见 [canStartNewJob]）。
     *
     * 快照缺失时不判定：WS 断流时 latestData 会被重置，
     * jobState() 退化成 "idle"，照判会把刚弹出的框误关掉。
     */
    private fun dismissJobStartIfStale(data: RealtimeData?) {
        if (!JobStartDialog.isShowing) return
        if (data == null) return
        if (canStartNewJob()) return
        LogUtils.d(
            "AutoFrag",
            "作业已被别处接管（job_state=${jobState()}, robot_mode=${data.robotMode}），自动关闭开始弹框"
        )
        JobStartDialog.dismiss()
    }

    /** 秒 → "HH:mm:ss"（作业时长明细用；<=0 返回 null 由弹框显示 "--"） */
    private fun formatDuration(sec: Double): String? {
        if (sec <= 0) return null
        val t = sec.toLong()
        return Fmt.hms((t / 3600).toInt(), ((t % 3600) / 60).toInt(), (t % 60).toInt())
    }

    /**
     * 开始 / 继续（region_server 0x1503）：已暂停时车机接着补齐剩余段，效果即"继续"
     *
     * 路径已就绪（job_state=ready）时先弹「开始作业」确认对话框，在框内把本次作业的
     * 开始段 / 结束段 / 停障 一次调好（见 [JobStartDialog]），确认后才真正下发。**只在新一轮
     * 作业时弹**：
     * - 已暂停继续（isResume）：参数要从断点现场恢复，再弹一次会把现场覆盖掉；
     * - 还没选好地图/区域、或路径尚未规划完成（job_state != ready）：不弹框也不下发，
     *   提示用户先选好地图与作业区域、等路径规划出来后再开始（见下方守卫）；
     * - 顶层模式非空闲（见 [canStartNewJob]）：车机正被导航/建图/手动占着，弹了也会被立刻
     *   关掉（[dismissJobStartIfStale]），直接下发让后端按同一判据拒绝并给出文案。
     */
    private fun startJob() {
        // 定位置信度不足（未标原点 / NDT 未收敛）时一律不开作业：作业要把"当前位姿 → 路径段"
        // 换算成起点，位姿不可信会直接跑偏，续作同理。拦在弹框之前 —— 不让「开始作业」参数框
        // 弹出来，直接提示先标原点，与地图上「未标原点」警告条同一口径。
        if (!RobotManager.isOriginSetForCurrentMap()) {
            ActionFailDialog.show(
                requireContext(),
                "定位可信度不足，请先设置机器人原点，再开始作业",
                "无法开始作业",
            )
            return
        }
        // 主按钮在"已暂停"时文案是"继续": 那种情况下必须保留轨迹, 否则会把本次作业
        // 前半程已走的轨迹抹掉。
        val isResume = jobState() == "paused"
        if (!isResume && canStartNewJob()) {
            // 段范围取 /segment_progress: 增量规划会一路变大, 收尾时 segment_planner 会
            // 补发一次真实值, 比 App 自己按路径长度估算准确。分子即断点段, 作为"起始段"默认值。
            val info = GrinderUtils.parseSegmentProgress(RobotState.latestData?.segmentProgress)
            // 注意口径: /segment_progress 的分母是**段最大索引**(车机 len(segments)-1, 见
            // segment_planner._publish_progress), 而 JobStartDialog 的 totalSegments 是
            // **段数**(= 段号最大值 + 1), 必须 +1 —— 否则段范围上限只到"段最大索引 - 1",
            // 最后一段(索引 = 分母)永远覆盖不到。分母 <= 0 时车机只是报不出(单段路径与
            // "没路径"同值), 传 0 让弹框退化成纯确认框, 不下发段范围。
            val segCount = if (info.total > 0) info.total + 1 else 0
            // 记下段最大索引：地图按段范围双色绘制时要用它把段号换算成折线点索引
            if (info.total > 0) navSegTotal = info.total
            // 预计时长的兜底依据：后端按"区域面积 / 有效幅宽 / 作业速度"估的整区域耗时，
            // 按总段数平摊。不含转弯与加减速，只在没有历史实测（首次使用）时用。
            val regionStats = RobotState.latestData?.regionStats ?: regionCache
            // 上次确认过段范围（[selSegTouched]）就按上次的值预填，否则起始段 = 当前进度段
            // （继续时即断点段）、结束段 = 末尾
            val defFrom = if (selSegTouched) selSegFrom else info.current
            val defTo = if (selSegTouched && selSegTo >= 0) selSegTo else segCount - 1
            val shown = JobStartDialog.show(
                requireContext(),
                totalSegments = segCount,
                defaultFrom = defFrom,
                defaultTo = defTo,
                obstacleMode = currentObstacleMode(),
                perSegmentSec = perSegmentSecCache,
                fallbackTotalSec = (regionStats?.estimatedDurationMin ?: 0.0) * 60.0,
            ) { res ->
                doStartJob(
                    isResume = false,
                    segFrom = res.segFrom,
                    segTo = res.segTo,
                    obstacleMode = res.obstacleMode,
                )
            }
            // 已有别的弹框占用（BaseDialog 同一时刻只允许一个）时提示重试, 不静默吞掉点击
            if (!shown) toast("请先关闭当前弹窗")
            return
        }
        // 新一轮作业但路径未就绪（没选地图/区域，或规划还没跑完）：不静默下发，
        // 明确要求先选好再开始。续作（isResume）不受此限 —— 那段路径是上次中断的现场，
        // 本就不需要重新规划。
        if (!isResume && jobState() != "ready") {
            toast("请先选择地图和作业区域，待路径规划完成后再开始")
            return
        }
        doStartJob(isResume, segFrom = null, segTo = null)
    }

    /** 当前左侧任务区「停障」chip 的选择（作业参数状态口径，与下发一致） */
    private fun currentObstacleMode(): String =
        if (binding.incBlock2.cgObstacle.checkedChipId == R.id.chipObsOff) Config.Grinder.OBSTACLE_OFF
        else Config.Grinder.OBSTACLE_STOP

    /**
     * 真正下发开始作业请求（region_server 0x1503）
     *
     * @param isResume 续作：不清轨迹（保留前半程已走的痕迹）
     * @param segFrom  起始段（绝对 0-based）；null = 不下发段范围，车机沿用当前现场
     * @param segTo    结束段；-1 = 到路径末尾
     * @param obstacleMode 停障模式；null = 不下发
     */
    private fun doStartJob(
        isResume: Boolean,
        segFrom: Int?,
        segTo: Int?,
        obstacleMode: String? = null,
    ) {
        viewLifecycleOwner.lifecycleScope.launch {
            guardedOperation(
                loadingMsg = "正在开始作业...",
                okText = "作业已开始",
                actionName = "开始作业",
                onLog = { type, msg -> getLogAdapter()?.addLog(msg, type) },
            ) {
                // 全图模式且本会话还没同步过选区时，先补发空多边形，
                // 让 segment_planner 生成全图路径，否则开始时后端无路径
                if (!ensureRegionSynced()) {
                    throw OperationFailedException("开始失败", "作业区域同步失败，请重试")
                }
                // 作业参数（宽度 + 速度）在开始前补推一次：执行端 path_follower / segment_planner
                // 的取值是内存值, 节点重启(部署/异常拉起)即回到参数默认, 而 App 侧显示的是自己的
                // 设置值 —— 不补推就会出现"界面显示 X, 实际跑 Y"。宽度还决定行距，必须在下发
                // regionStart 之前到达。失败不阻断开始(仅退用参数默认值, 其余照常)。
                robotApi?.setWorkingParams(
                    workingWidth = workingWidth,
                    robotWidth = robotWidth,
                    workSpeed = ControlSpeedStore.workSpeedMs(),
                    turnSpeed = ControlSpeedStore.workTurnSpeedRadS(),
                )
                obstacleMode?.let { robotApi?.setObstacleMode(it) }
                val r = robotApi?.regionStart(segFrom, segTo)
                if (r !is ApiResult.Success) {
                    throw OperationFailedException("开始失败", (r as? ApiResult.Error)?.message ?: "未连接")
                }
                // 本地状态同步为本次实际下发的参数：地图配色以 [selSegFrom]/[selSegTo] 为准
                // （见 refreshNavSegExec），顶部步骤条 Step 3/Step 4 也从这些值取。
                // 续作时保留上一次的段范围：车机暂停时也保留 _seg_to，覆盖成 0/-1 会让地图
                // 把断点前已完成的段重新画成"本次要执行"，与实际"从第 N 段继续"不一致。
                if (!isResume) {
                    selSegFrom = segFrom ?: 0
                    selSegTo = segTo ?: -1
                    selSegTouched = segFrom != null
                }
                obstacleMode?.let {
                    val id = if (it == Config.Grinder.OBSTACLE_OFF) R.id.chipObsOff else R.id.chipObsStop
                    if (binding.incBlock2.cgObstacle.checkedChipId != id) binding.incBlock2.cgObstacle.check(id)
                }
                refreshStep3Label()
                // 下发成功后地图立刻按新段范围双色显示，并在暂停/作业结束后一直保留，
                // 直到下次下发新范围或路径被清空/重新框选
                refreshNavSegExec()
                // 新一轮作业真正开始后才清轨迹(失败时保留上一轮痕迹, 便于排查)
                if (!isResume) clearTrail()
            }
        }
    }

    /**
     * 安全动作（暂停/结束）的统一下发：失败重试 3 次 × 300ms。
     *
     * 暂停/结束都是安全动作，一次 HTTP 抖动不能让机器人继续走 —— 后端 0x1504/0x1509
     * 已改为无条件执行，这里只兜"请求本身没到车机"。仍失败则抛业务异常，
     * 由 [guardedOperation] 弹必须手动关闭的失败框。
     */
    private suspend fun retryRegionCommand(
        failTitle: String,
        call: suspend () -> ApiResult<ApiResponse>?,
    ) {
        var lastErr = "未连接"
        var ok = false
        for (i in 0 until 3) {
            when (val r = call()) {
                is ApiResult.Success -> ok = true
                is ApiResult.Error -> lastErr = r.message ?: lastErr
                else -> lastErr = "未连接"
            }
            if (ok) break
            if (i < 2) delay(300)
        }
        if (!ok) throw OperationFailedException(failTitle, lastErr)
    }

    private fun markPendingJobOp(op: PendingJobOp) {
        pendingJobOp = op
        pendingJobOpAt = SystemClock.elapsedRealtime()
    }

    /**
     * 清理已确认/超时的本地过渡态。
     * @return true 表示指令仍在等待 WS 确认（按钮显示"…中"并禁用）
     */
    private fun resolvePendingJobOp(jobUi: JobUiState): Boolean {
        val op = pendingJobOp ?: return false
        val confirmed = when (op) {
            PendingJobOp.Pause -> jobUi == JobUiState.Paused || jobUi == JobUiState.Idle
            PendingJobOp.Abort -> jobUi == JobUiState.Idle
        }
        if (confirmed || SystemClock.elapsedRealtime() - pendingJobOpAt > JOB_OP_CONFIRM_TIMEOUT_MS) {
            pendingJobOp = null
            return false
        }
        return true
    }

    /** 暂停（region_server 0x1504）：段/进度/选区都保留，再点主按钮接着走 */
    private fun pauseJob() {
        viewLifecycleOwner.lifecycleScope.launch {
            guardedOperation(
                loadingMsg = "正在暂停作业...",
                okText = "作业已暂停",
                actionName = "暂停作业",
                safety = true,
                onLog = { type, msg -> getLogAdapter()?.addLog(msg, type) },
            ) {
                retryRegionCommand("暂停失败") { robotApi?.regionStop() }
                markPendingJobOp(PendingJobOp.Pause)
            }
        }
    }

    /**
     * 车机自动暂停的弹窗：job_state=paused 且 pauseReason 为车机下发的原因码时
     * 弹「原因 + 操作」对话框（继续作业 / 结束作业）。
     *
     * **判定唯一在车机**（region_server：置信度/定位状态看门狗，以及执行端
     * path_follower 自停上报），App 不再自判定 —— 历史教训：App 曾按 WS 推送的
     * percent 自判定并自己下发暂停，与车机看门狗形成双判定、口径错位
     * （2026-10-18 凌晨：App 单帧触发误停，车机看门狗按 5s 窗口判定却不该触发）。
     * 现在 App 只监听车机判定结果做人机交互。
     *
     * 原因码与车机 region_server._FAULT_PAUSE_MSG / path_follower.SELF_FAULT_REASONS 对应:
     * loc_conf_low 定位置信度低 / loc_status_low 定位状态位退化(分数可能仍高) /
     * loc_fault 位姿跳变未恢复 / loc_degraded 位姿降级。
     * row_end_dev 行末一致性失败只保留车机侧安全暂停与日志，App 不再弹模态提示；
     * 未知原因码同样不弹（宁可漏弹也不弹错原因）。
     *
     * 只能由**不跳过隐藏**的 realtimeData 收集器调用 —— 切到地图页时看门狗仍可能
     * 触发暂停，弹窗不能跟着丢。
     *
     * 触发后 [locGuardArmed] 置 false，只有离开 paused（用户选继续/终止，或新一轮作业）
     * 才重新武装：否则 paused 期间 WS 每帧都带 pauseReason，会反复弹框。
     */
    private fun checkLocPauseEvent(data: RealtimeData) {
        val js = data.jobState ?: "idle"

        // 离开暂停态（恢复作业/终止/新作业/车机停机）：重新武装，并立即收起过期的弹窗 ——
        // 否则作业已实际停止（如其它端结束、车机侧停机）时，本机仍挂着「作业已暂停」
        if (js != "paused") {
            locGuardArmed = true
            pauseRelocatePending = false
            if (LocLowPauseDialog.isShowing) LocLowPauseDialog.dismiss()
            return
        }
        if (!locGuardArmed) return

        // 车机自动暂停才弹窗；手动暂停（pauseReason 为空）不弹
        val rawReason = data.pauseReason ?: return
        // 兼容灰度: 主控(ros_twist)未同步升级时会把车机的 JSON 原样透传到这里，
        // 直接拿去匹配原因码会匹配不到 → 整个弹框被吞掉。这里就地解出 code/触发值。
        val embedded = if (rawReason.trimStart().startsWith("{")) {
            runCatching { Gson().fromJson(rawReason, PauseReasonDetailData::class.java) }.getOrNull()
        } else {
            null
        }
        val reason = embedded?.code ?: rawReason
        val detail = data.pauseReasonDetail ?: embedded
        val notice = autoPauseText(reason, detail) ?: return

        locGuardArmed = false
        LogUtils.i("AutoFrag", "车机自动暂停: ${notice.title} (reason=$reason)")
        getLogAdapter()?.addLog(notice.title, "stop")
        presentPauseDialog(notice)
    }

    /**
     * 弹出（或重弹）「自动暂停」对话框。
     *
     * 定位类故障多给一个「重新定位」入口：能走到这个弹框说明车机的自动自愈窗口已经失败，
     * 位姿不可信时「继续作业」会被车机按置信度门槛拒掉、或起步后立刻再停一次 ——
     * 原来只给「继续/结束」，文案却要求"重新定位后点继续作业"，而弹框是模态的、
     * 顶部定位徽章点不到，操作员实际上没有任何重定位入口。
     */
    private fun presentPauseDialog(notice: PauseNotice) {
        val ctx = context ?: return
        if (!isAdded) return
        lastPauseNotice = notice
        LocLowPauseDialog.show(
            context = ctx,
            title = notice.title,
            message = notice.message,
            onContinue = {
                // 续作直接下发 0x1503，不等 WS 把 job_state 翻回 paused（有推送延迟）
                doStartJob(isResume = true, segFrom = null, segTo = null)
            },
            onEndJob = { doAbortJob() },
            onRelocate = if (notice.canRelocate) {
                { startPauseRelocate() }
            } else {
                null
            },
        )
    }

    /**
     * 自动暂停提示：标题 + 正文 + 是否给「重新定位」入口（只有定位类故障才给）。
     * 定位类故障时位姿已不可信，「继续作业」基本没用，主操作必须是重新定位。
     */
    private data class PauseNotice(
        val title: String,
        val message: String,
        val canRelocate: Boolean,
    )

    /**
     * 车机自动暂停原因码 → 提示内容；未知码返回 null（不弹，避免显示错误原因）。
     * 文案与车机端保持同一口径：说明发生了什么 + 用户该怎么做。
     *
     * 数值只用 [detail] 里车机下发的**触发时刻**快照，不能现读 ndtConfidence：
     * 弹框时置信度可能已回升，会出现"92% 低于 80%"这种自相矛盾的提示。
     */
    private fun autoPauseText(reason: String, detail: PauseReasonDetailData?): PauseNotice? {
        // 定位类故障的统一处置：先重新标定机器人位置，再续跑。
        // "继续作业"保留（定位可能已自行恢复），但不能是唯一出路。
        val locHint = "点「重新定位」在地图上标出机器人实际位置，定位成功后会自动接着跑剩余段；" +
            "若定位已自行恢复，也可直接点「继续作业」；确认无法恢复请「结束作业」。"
        return when (reason) {
            "loc_conf_low" -> {
                val pct = detail?.percent
                val threshold = detail?.threshold
                val window = detail?.windowS
                val evidence = if (pct != null && threshold != null) {
                    "定位置信度${if (window != null) "持续 ${window} 秒" else ""}" +
                        "低于门槛 ${threshold}%（触发时 ${pct}%），已自动暂停作业。"
                } else {
                    "定位置信度已低于车机安全门槛，已自动暂停作业。"
                }
                PauseNotice("定位可信度低，作业已暂停", "$evidence\n$locHint", true)
            }
            "loc_status_low" -> {
                val status = when (detail?.status) {
                    "FOLLOWING_DR" -> "位姿已退化为 DR 递推"
                    "FAIL" -> "激光匹配失败"
                    "IDLE" -> "定位未就绪"
                    "INITIALIZING" -> "定位初始化中"
                    else -> "位姿不可信"
                }
                // 此原因下置信度分数可能仍然很高，文案不能提"可信度低"
                PauseNotice("定位状态异常，作业已暂停", "定位状态异常（$status），已自动暂停作业。\n$locHint", true)
            }
            "loc_fault" -> PauseNotice(
                "定位跳变未恢复，作业已暂停",
                "定位位姿跳变持续 3 秒未恢复，已自动暂停作业。\n$locHint",
                true,
            )
            "loc_degraded" -> PauseNotice(
                "定位偏差过大，作业已暂停",
                "定位位姿与控制基准偏差过大，已自动暂停作业。\n$locHint",
                true,
            )
            // 行末转向本身会产生横移，现有偏差判据在部分正常换行过程中会误报。
            // 保留车机侧暂停/自愈和故障日志，但不弹模态框打断操作员。
            "row_end_dev" -> null
            "chassis_no_feedback" -> PauseNotice(
                "底盘反馈中断，作业已暂停",
                "发出运动指令后未收到底盘轮速反馈，已自动暂停作业。\n" +
                    "请先确认底盘实际是否运动，再检查控制板电源、急停及 RS485 接线。" +
                    "排除后点「继续作业」，无法排除请「结束作业」。",
                false,
            )
            "chassis_not_moving" -> PauseNotice(
                "底盘未执行运动，作业已暂停",
                "底盘通信正常，但非零运动指令下车轮持续零速。\n" +
                    "请检查急停、驱动使能开关及底盘故障码，排除后点「继续作业」。" +
                    "无法排除请「结束作业」。",
                false,
            )
            else -> null
        }
    }

    /**
     * 新一轮作业已开始（含其它端发起）时收起上一轮遗留的「作业完成」弹框：
     * 该弹框只认「知道了」关闭，若用户一直没确认而作业已在别处重新开跑，
     * 会一直盖住运行中的作业界面。放在不跳过隐藏的收集器里，切页也能收起。
     */
    private fun dismissStaleJobComplete(data: RealtimeData) {
        val js = data.jobState
        if ((js == "running" || js == "paused") && JobCompleteDialog.isShowing) {
            JobCompleteDialog.dismiss()
        }
    }

    /** 断点续打操作对话框（0x1505 续打 / 0x1506 清除） */
    private fun showResumeDialog(resume: ResumeStatusData) {
        AlertDialog.Builder(requireContext())
            .setTitle("断点续打")
            .setItems(arrayOf("继续续打（剩余 ${resume.remainingPoints} 点）", "清除续打进度")) { _, which ->
                when (which) {
                    0 -> doStartResume()
                    1 -> doClearResume()
                }
            }
            .setNegativeButton("取消", null)
            .show()
    }

    /** 调 POST /api/v1/resume/start（region_server 0x1505） */
    private fun doStartResume() {
        viewLifecycleOwner.lifecycleScope.launch {
            guardedOperation(
                loadingMsg = "正在继续续打...",
                okText = "续打已开始",
                actionName = "续打",
                onLog = { type, msg -> getLogAdapter()?.addLog(msg, type) },
            ) {
                val r = robotApi?.startResume()
                if (r !is ApiResult.Success) {
                    throw OperationFailedException("续打失败", (r as? ApiResult.Error)?.message ?: "未连接")
                }
            }
        }
    }

    /** 调 POST /api/v1/resume/clear（region_server 0x1506） */
    private fun doClearResume() {
        viewLifecycleOwner.lifecycleScope.launch {
            guardedOperation(
                loadingMsg = "正在清除续打进度...",
                okText = "已清除续打进度",
                actionName = "清除续打",
                onLog = { type, msg -> getLogAdapter()?.addLog(msg, type) },
            ) {
                val r = robotApi?.clearResume()
                if (r !is ApiResult.Success) {
                    throw OperationFailedException("清除失败", (r as? ApiResult.Error)?.message ?: "未连接")
                }
                resumeInfo = null
                binding.incBlock2.tvTaskRemain.text = "--"
            }
        }
    }

    /** 调 POST /api/v1/region/abort（region_server 0x1509）：停车 + 作废车机现场 + 清后端选区 */
    private fun doAbortJob() {
        viewLifecycleOwner.lifecycleScope.launch {
            guardedOperation(
                loadingMsg = "正在结束作业...",
                okText = "作业已结束",
                actionName = "结束作业",
                safety = true,
                onLog = { type, msg -> getLogAdapter()?.addLog(msg, type) },
            ) {
                // 结束是安全动作: 同停止, 失败自动重试 3 次
                retryRegionCommand("结束失败") { robotApi?.regionAbort() }
                markPendingJobOp(PendingJobOp.Abort)
                // 结束作业 = 现场整体作废：地图上的已走轨迹、作业区域轮廓、规划路径与段号
                // 全部立刻清掉，不必等车机把空 full_path / 空选区推回来（WS 可能延迟或断流）
                clearTrail()
                clearNavPathDisplay()
                // 后端选区已清空: 本地缓存同步复位, 否则下一次"开始作业"的补推会把旧选区重推回车机
                wholeMapMode = true
                regionSynced = false
                regionCache = null
                selectedRegionPoints = null
                selectedRegionName = null
                // 车机推送的区域多边形缓存也要一起清: 否则 renderPreviewArea 会退回用它把旧轮廓画回来
                remoteRegionPoints = null
                lastRegionKey = null
                // 段范围/段数属于刚作废的那条路径，一并复位（下次开始按新路径第 1 段起算）
                selSegFrom = 0
                selSegTo = -1
                selSegTouched = false
                navSegTotal = 0
                navSegCurrent = 0
                persistLastRegionSelection(whole = true, points = null, name = null)
                clearAreaHighlight()
            }
        }
    }

    // ───────────────────────────────────────────────
    // 作业区域选择（全部地图 / 地图绘制 / 已有分区）
    // ───────────────────────────────────────────────
    private fun initRegionPicker() {
        binding.incBlock2.llRegionPicker.setOnClickListener { openRegionPicker() }
        binding.incBlock1.step2.setOnClickListener { showAutoJobSettings() }
    }

    /** 打开区域选择：一步面板（全部地图 / 在地图上绘制 / 已有分区内联） */
    private fun openRegionPicker(keepParent: Boolean = false) {
        // 点击瞬间按最新 WS 数据判定，不用 editLocked 缓存：页面重建后到下一帧之间、
        // 或被全屏页覆盖期间缓存可能过期（见 isJobLockedNow）
        if (isJobLockedNow()) {
            warnEditingLocked()
            return
        }
        val mapName = RobotManager.currentMapName.value
        if (mapName == null) {
            toast("未选择地图")
            return
        }
        // 面板先展示（分区列表以"正在加载分区…"占位），避免网络请求阻塞打开
        RobotAreaSelectDialog.show(
            requireContext(),
            RobotManager.formattedMapName ?: mapName,
            initialAreaName = selectedRegionName,
            onPreview = { previewArea(it) },
            onWholeMap = { selectWholeMap() },
            onSelectArea = { applyExistingArea(it) },
            keepParent = keepParent,
        )
        viewLifecycleOwner.lifecycleScope.launch {
            val api = robotApi
            if (api == null) {
                RobotAreaSelectDialog.setAreas(emptyList(), "未连接机器人")
                return@launch
            }
            val result = runCatching { api.fetchMapAreas(mapName) }.getOrNull()
            if (!isAdded) return@launch
            when (result) {
                is ApiResult.Success -> RobotAreaSelectDialog.setAreas(result.data ?: emptyList())
                else -> RobotAreaSelectDialog.setAreas(emptyList(), result?.message ?: "网络异常")
            }
        }
    }

    /** 面板内选中分区：地图上只画这一个分区（area=null 清空图层） */
    private fun previewArea(area: Map<String, Any>?) {
        previewAreaName = area?.get("name")?.toString()
        renderPreviewArea()
    }

    private fun clearAreaHighlight() {
        // 不再用 previewAreaName==null 短路：区域图层现在同时含分区预览与作业区域轮廓，
        // 结束作业/切全图时即便本来就没高亮分区，也得重画一次把作业区域抹掉。
        previewAreaName = null
        renderPreviewArea()
    }

    /**
     * 重建分区图层：作业区域轮廓 + 落在这个区域里的禁区。
     *
     * 分区默认不显示 —— 其余分区一律不画（否则满屏区域色块会盖住地图、障碍与规划路径），
     * 但**禁区必须画**：规划时要把它们当障碍绕开，不显示的话用户会以为整片区域都能磨到。
     * 作业区域为空（全图模式，图上没有作业区域轮廓）时视为整张图都是作业区，禁区全画。
     * 面板关闭或确认选择后 [previewAreaName] 置空，只影响分区预览那一层。
     */
    private fun renderPreviewArea() {
        if (!isAdded || _binding == null) return
        val highlight = previewAreaName
        // 配色必须与地图页一致：地图页走 MapRendererUtils.renderAreas → MapAreaUtils.getAreaColors(type)，
        // 这里不能再取主题 accentCyan（它会随皮肤变成红/蓝），否则同一个作业区域在
        // 「自动」页与「地图」页颜色不同。
        val workColors = MapAreaUtils.getAreaColors("WORKING")
        val list = mutableListOf<SbMapArea>()
        // 当前作业区域：本地框选优先（刚画完、车机可能还没把新选区推回来），
        // 本地为空则用车机下发的 —— 别的手机框选时本机就是靠这条画出来的。
        val regionPts = selectedRegionPoints ?: remoteRegionPoints
        val regionPoly = regionPts?.let { MapAreaUtils.parseAreaPoints(it) }
            ?.takeIf { it.size >= 3 }
        if (regionPoly != null) {
            list += SbMapArea(
                id = "selected_region",
                name = "作业区域",
                points = regionPoly,
                type = "WORKING",
                color = workColors[0],
                fillColor = workColors[1],
            )
        }
        list += forbiddenAreasIn(regionPoly)
        if (highlight != null) {
            list += latestAreas.filter { it["name"]?.toString() == highlight }.mapNotNull { area ->
                val type = MapAreaUtils.normalizeAreaType(area["type"])
                val pts = MapAreaUtils.parseAreaPoints(area["points"] as? List<*>)
                if (pts.size < 3) return@mapNotNull null
                // 预览的分区按它自己的类型取色，与地图页 renderAreas 口径一致
                val colors = MapAreaUtils.getAreaColors(type)
                SbMapArea(
                    id = area["id"]?.toString() ?: "area_$highlight",
                    name = highlight,
                    points = pts,
                    type = type,
                    color = colors[0],
                    fillColor = colors[1],
                )
            }
        }
        binding.incBlock2.mapContainer.setAreas(list)
    }

    /**
     * 作业区域里的禁区分区（[region] 为 null 表示全图模式 → 全部禁区都算）。
     *
     * 用相交而不是「完全在内」判定：与作业区域只搭一部分的禁区同样磨不到，
     * 也必须画出来。颜色取禁区语义色（红），由地图控件按主题明暗微调。
     */
    private fun forbiddenAreasIn(region: List<Pair<Double, Double>>?): List<SbMapArea> {
        val colors = MapAreaUtils.getAreaColors("FORBIDDEN")
        return latestAreas.mapNotNull { area ->
            if (MapAreaUtils.normalizeAreaType(area["type"]) != "FORBIDDEN") return@mapNotNull null
            val pts = MapAreaUtils.parseAreaPoints(area["points"] as? List<*>)
            if (pts.size < 3) return@mapNotNull null
            if (region != null && !MapAreaUtils.polygonsOverlap(pts, region)) return@mapNotNull null
            val name = area["name"]?.toString() ?: "禁区"
            SbMapArea(
                id = area["id"]?.toString() ?: "forbidden_$name",
                name = name,
                points = pts,
                type = "FORBIDDEN",
                color = colors[0],
                fillColor = colors[1],
            )
        }
    }

    /** 保证后端 segment_planner 已有当前选区路径。
     *  全图模式：静默补发空多边形（后端据此生成全图路径）。
     *  框选模式：车机重启会丢选区，用本地记住的多边形补推。 */
    private suspend fun ensureRegionSynced(): Boolean {
        if (regionSynced) return true
        if (wholeMapMode) {
            val r = runCatching { robotApi?.clearSelectedRegion() }.getOrNull()
            if (r is ApiResult.Success) {
                regionSynced = true
                return true
            }
            return false
        }
        val pts = selectedRegionPoints ?: run {
            // 本地无点（选区来自后端回填）→ 后端已有，视为已同步
            regionSynced = true
            return true
        }
        return pushSelectedRegion(pts)
    }

    /** 静默下发作业区域（不弹 loading/toast），供"开始作业/切方案"前补推使用 */
    private suspend fun pushSelectedRegion(points: List<List<Double>>): Boolean {
        val result = runCatching { robotApi?.postSelectedRegion(points, frameId = "map") }.getOrNull()
        return when (result) {
            is ApiResult.Success -> {
                result.data?.let { regionCache = it }
                wholeMapMode = false
                regionSynced = true
                true
            }
            else -> false
        }
    }

    /** 全部地图：清除框选 → 后端按整张已探明地图生成路径（不再自动弹方案） */
    private fun selectWholeMap() {
        // 已是全图模式也照样重发一次空多边形：车机 segment_planner 重启后选区会丢，
        // 而 App 侧 wholeMapMode 还停在旧值 → 原先直接弹方案框等于什么都没下发，
        // 用户以为切到了全图，车机/后端却还留着旧框选。0x1501 是幂等配置指令，
        // 重发无副作用（顺带把后端 region_polygon 也归零，两边一致）。
        viewLifecycleOwner.lifecycleScope.launch {
            val ok = guardedOperation(
                loadingMsg = "正在切换为全图模式...",
                okText = "已切换为全部地图",
                actionName = "清除作业区域",
                onLog = { type, msg -> getLogAdapter()?.addLog(msg, type) },
            ) {
                val result = runCatching { robotApi?.clearSelectedRegion() }.getOrElse { e ->
                    throw OperationFailedException("切换失败", e.message ?: "网络异常，请重试")
                }
                if (result is ApiResult.Error) {
                    throw OperationFailedException("切换失败", result.message ?: "请重试")
                }
                if (result == null) throw OperationFailedException("切换失败", "未连接机器人")
            }
            if (ok) {
                wholeMapMode = true
                regionSynced = true
                regionCache = null
                selectedRegionPoints = null
                selectedRegionName = null
                persistLastRegionSelection(whole = true, points = null, name = null)
                syncRegionName(RobotState.latestData)
                // 全图模式没有具体分区 → 清掉地图上的分区轮廓
                clearAreaHighlight()
                // 重新选区域 = 新一轮作业：上一轮的已走轨迹一并清掉
                clearTrail()
            }
        }
    }

    /** 已有分区：提交为作业区域（不再自动弹方案，用户可手动点「路径方案」） */
    private fun applyExistingArea(area: Map<String, Any>) {
        val pts = (area["points"] as? List<*>)?.mapNotNull { p ->
            when (p) {
                is List<*> -> p.mapNotNull { v -> (v as? Number)?.toDouble() }.takeIf { it.size >= 2 }
                else -> null
            }
        }
        if (pts.isNullOrEmpty() || pts.size < 3) {
            toast("分区坐标无效，无法作为作业区域")
            return
        }
        // 确定用这个分区作业：地图上继续保留它的轮廓（分区默认不显示，只显示选中的这个）
        previewArea(area)
        val name = area["name"]?.toString()
        viewLifecycleOwner.lifecycleScope.launch { submitSelectedRegion(pts, name) }
    }

    /** 提交作业区域到后端（[areaName] 非空表示来自已有分区），返回是否成功 */
    private suspend fun submitSelectedRegion(points: List<List<Double>>, areaName: String?): Boolean {
        if (!isAdded) return false
        val ok = guardedOperation(
            loadingMsg = "正在提交作业区域...",
            okText = "作业区域已更新",
            actionName = "提交作业区域",
            onLog = { type, msg -> getLogAdapter()?.addLog(msg, type) },
        ) {
            val result = runCatching {
                robotApi?.postSelectedRegion(points, frameId = "map")
            }.getOrElse { e ->
                throw OperationFailedException("提交失败", e.message ?: "网络异常，请重试")
            }
            when (result) {
                is ApiResult.Success -> {
                    result.data?.let { regionCache = it }
                    wholeMapMode = false
                    regionSynced = true
                }
                is ApiResult.Error -> throw OperationFailedException("提交失败", result.message ?: "请重试")
                null -> throw OperationFailedException("提交失败", "未连接机器人")
            }
        }
        if (ok) {
            selectedRegionPoints = points
            selectedRegionName = areaName
            persistLastRegionSelection(whole = false, points = points, name = areaName)
            syncRegionName(RobotState.latestData)
            renderPreviewArea()
            // 重新选区域 = 新一轮作业：上一轮的已走轨迹先清掉，避免与新作业轨迹连成一条线
            clearTrail()
        }
        return ok
    }

    // ───────────────────────────────────────────────
    // 上次选择记忆（重开页面/App 后回填，并在开始作业前与后端对齐）
    // ───────────────────────────────────────────────

    /**
     * 切图：作业区域选区属于上一张地图，会话状态与车机下发的区域轮廓都要整体复位，
     * 否则「开始作业」会带着旧图的框选点/已同步标志去规划新地图。
     * 复位后按新地图重放本地记忆（SP 按地图名隔离保存）；新地图没有记忆则回到全图模式。
     */
    private fun resetRegionForMapSwitch() {
        wholeMapMode = true
        regionSynced = false
        regionCache = null
        selectedRegionPoints = null
        selectedRegionName = null
        remoteRegionPoints = null
        lastRegionKey = null
        previewAreaName = null
        restoreLastRegionSelection()
        syncRegionName(RobotState.latestData)
        renderPreviewArea()
    }

    private fun persistLastRegionSelection(
        whole: Boolean,
        points: List<List<Double>>?,
        name: String?
    ) = regionStore.save(RobotManager.currentMapName.value, whole, points, name)

    private fun restoreLastRegionSelection() {
        val saved = regionStore.load(RobotManager.currentMapName.value) ?: return
        wholeMapMode = false
        // 本会话尚未下发；"开始作业/切方案"前由 ensureRegionSynced() 补推
        regionSynced = false
        selectedRegionPoints = saved.points
        selectedRegionName = saved.name
        syncRegionName(RobotState.latestData)
        renderPreviewArea()
    }

    /** 用 WS 推送的最新作业区域信息回填 UI：全图模式 / 已框选区域面积；Step 2 汇总随之刷新 */
    private fun syncRegionName(data: RealtimeData?) {
        val region = data?.regionStats ?: regionCache
        val text = when {
            !wholeMapMode && region != null && region.totalAreaM2 > 0 ->
                "区域 ${Fmt.area(region.totalAreaM2)}"
            !wholeMapMode && !selectedRegionName.isNullOrBlank() -> selectedRegionName!!
            !wholeMapMode -> "已框选作业区域"
            else -> "全部地图"
        }
        binding.incBlock2.tvRegionName.setTextIfChanged(text)
        AutoJobSettingsDialog.updateValues(
            regionText = text,
            variantText = binding.incBlock2.tvPathVariant.text?.toString().orEmpty(),
        )
        refreshStep2Label()
    }

    // ───────────────────────────────────────────────
    // 状态订阅
    // ───────────────────────────────────────────────
    private fun subscribeState() {
        // 整页刷新：隐藏时必须停（本页在地图 Tab 切换时仍处于 STARTED，见 FlowExt 注释）
        RobotState.stateFlow.collectLatestWhileVisible(viewLifecycleOwner, this) { _ ->
            updatePositionAndTask()
        }
        // WS 断线重连（含后端重启）后 seq 可能从头计数：清掉去重指纹，
        // 避免新会话的首帧撞上旧 seq 被误判为"已应用"而跳过
        RobotManager.connectionState.collectWhileStarted(viewLifecycleOwner) { connected ->
            if (connected) {
                mapDiffApplier.reset()
            }
        }
        // 每次人工/自动定位成功都建立了新的坐标基准。旧轨迹点属于旧基准，
        // 若继续保留会从历史位置向新位姿连出斜线，必须整体清空并复位去重游标。
        RobotManager.localizationSeq.collectWhileStarted(viewLifecycleOwner) { seq ->
            val previous = lastLocalizationSeq
            lastLocalizationSeq = seq
            if (previous != null && seq != previous && _binding != null) {
                clearTrail()
            }
        }
        // 作业期间地图实时更新（栅格/差分，与 RobotNavigationFragment 一致）。
        // 注意：这里**不能**加 isHidden 守卫 —— 后端 map_diff 是与上一帧逐像素比较得到的
        // 真增量（robot-controller/sbRos/core/gridmap.py: _diff_data），隐藏期间丢包等于永久丢格子；
        // 而切回来只能重放 realtimeData 里最后那一包，补不齐中间丢掉的增量。
        // 本页隐藏时地图引擎已被 setMapVisible(false) 暂停渲染，此处只剩写入 rawBytes 的开销。
        RobotManager.realtimeData.collectWhileStarted(viewLifecycleOwner) { data ->
            if (data != null && _binding != null) {
                // 作业中定位置信度保护：放在这条**不跳过隐藏**的收集器里 ——
                // 切到地图页时作业仍在跑，保护不能跟着停。
                checkLocPauseEvent(data)
                dismissStaleJobComplete(data)
                // 作业完成检测同样不能随隐藏跳过：整轮作业在其它 Tab 跑完时也要提示一次
                detectJobComplete(data, GrinderUtils.parseSegmentProgress(data.segmentProgress))
                updateGridmapFromWS(data.gridmap)
                updateMapDiff(data.mapDiff)
                // 规划路径 / 作业区域轮廓必须在这里也刷新（不带 this，隐藏时照常处理）：
                // 本页隐藏期间地图引擎被 setMapVisible(false) 销毁，但写进容器 state 的路径会在
                // 切回时由 replayTo 重放恢复。若只在 hidden 即跳过的 updatePositionAndTask 里刷新，
                // 隐藏期间到达的路径就永远补不回来 —— 后端对 full_path_pts/region_polygon 做了节流
                // （内容未变的下一次增量里不含这些大字段），而 mergeWith 是整对象替换 grinder，
                // 于是 latestData 里再也读不到那条刚推来的路径（syncNavPath(null) 直接 return）。
                // 这正是"地图页显示、自动页不显示"的根因：地图页的 observeNavPath 不做隐藏跳过。
                syncNavPath(data.grinder?.fullPathPts)
                syncRegionPolygon(data.grinder?.regionPolygon)
                syncSegmentLabels(data.grinder?.segmentLabels)
            }
        }
    }

    /**
     * 步骤条 Step 4 的段信息后缀：执行段范围「3~7段」（开始段~结束段）+ 作业中的「当前5段」，
     * 如 " 3~7段 · 当前5段"。段号一律省略「第…段」的冗词，只保留一处「段」。
     *
     * 范围取任务区段选择器 [selSegFrom]/[selSegTo]（作业开始后 [doStartJob] 已回写成实际下发
     * 范围，作业态下与实际执行范围一致），故"待作业"也能看到将要执行的范围；
     * "到末尾"（[selSegTo] = -1）直接显示当前末段号（= 段最大索引 + 1），不写「末尾」——
     * 车机增量规划补段后 [navSegTotal] 会变大，段号跟着长。
     * 段数未知（[navSegTotal] <= 0，即没有路径）时返回空串 —— 段号无从谈起。
     *
     * 当前段取 /segment_progress 的分子 [navSegCurrent]（0-based 段号），只在作业中显示：
     * 非作业态还挂着它，会让"待作业"看起来像正在跑。展示一律 +1，与任务区步进器、
     * 作业开始确认框「从第 1 段起」的口径一致。
     */
    private fun segRangeSuffix(inJob: Boolean): String {
        val total = navSegTotal
        if (total <= 0) return ""
        val f = selSegFrom + 1
        val t = if (selSegTo < 0) total + 1 else selSegTo + 1
        val range = "${f}~${t}段"
        if (!inJob) return " $range"
        val cur = (navSegCurrent + 1).coerceIn(1, total + 1)
        return " $range · 当前${cur}段"
    }

    private fun updatePositionAndTask() {
        val data = RobotState.latestData
        val mp = data?.mapPose
        val od = data?.odom
        // 本拍段进度只解析一次：进度卡、剩余段数等共用同一拍同一份值
        // （作业完成检测已移到不跳过隐藏的收集器，见 subscribeState）
        val seg = GrinderUtils.parseSegmentProgress(data?.segmentProgress)

        // 多平板：别的平板已经把作业开起来 / 车机被切走 → 关掉本机残留的「作业开始」确认框
        dismissJobStartIfStale(data)

        // 原点状态：仅未标时显示错误提示；同时把“开始”按钮置灰，
        // 避免操作员先看到可点击外观、点击后才被 toast 拦截。
        val originReady = RobotManager.isOriginSetForCurrentMap()
        binding.incBlock2.llOriginWarning.visibility =
            if (originReady) View.GONE else View.VISIBLE

        // 作业态判定（下方进度卡与已作业面积共用）：统一由 [resolveJobUi] 收敛，
        // 避免这里、按钮文案、编辑锁各写一套字符串判断。
        val jobUi = resolveJobUi(data)
        val inJob = jobUi == JobUiState.Running || jobUi == JobUiState.Paused
        // 定位自愈中：车机在 kill+重启滤波器并用最后健康位姿重新初始化（约 30s），期间
        // 车缓停、磨盘停转，作业不收尾，恢复后自动续跑。只做"友好告知"，不弹暂停框
        // （不需要人处理，见 checkLocPauseEvent 里 autoPauseText 对未知码返回 null）。
        // 兼容灰度: 主控未同步升级时 pause_reason 可能是车机原始 JSON，这里一并认。
        val pauseCode = data?.pauseReason.orEmpty()
        val healing = jobUi == JobUiState.Paused &&
            (pauseCode == "loc_healing" || pauseCode.contains("\"loc_healing\""))
        if (healing != healingNotified) {
            healingNotified = healing
            if (healing) {
                getLogAdapter()?.addLog("定位异常，正在自动修复，完成后自动继续作业", "info")
                toast("定位异常，正在自动修复（约 30 秒），完成后自动继续作业")
            }
        }
        // 横偏发散：执行端已自动降速 50%，作业仍在继续 → 只提示不弹框
        val latWarn = data?.lateralWarn == true
        if (latWarn != lateralWarnNotified) {
            lateralWarnNotified = latWarn
            if (latWarn) {
                val cm = ((data?.lateralCross ?: 0f) * 100f).toInt()
                val msg = "横向偏差持续偏大（${cm}cm），已自动降速 50%，作业继续"
                getLogAdapter()?.addLog(msg, "info")
                toast(msg)
            } else {
                getLogAdapter()?.addLog("横向偏差已回落，恢复正常速度", "info")
            }
        }
        // 上一条 pause/abort 是否还在等 WS 确认（决定按钮显示"…中"与可用性）
        val opPending = resolvePendingJobOp(jobUi)

        // 作业开始 → 锁住区域/路径/开始/结束；回到 idle（跑完或被"结束"）→ 解锁
        applyEditLock(inJob)

        // 已作业面积（进度卡）：标签是"已作业"，不能直接显示作业区域总面积 ——
        // 待作业（未开工）时已作业量应为 0.00 m²，只有作业中才按段进度折算：
        //   已作业面积 = 区域总面积 × 段进度百分比
        // 段进度用后端 percent（执行期封顶 99%，见 segment_planner._publish_progress），
        // 与进度条/完成判定同源，避免最后一段刚开始就把面积算满。
        // 无区域估算（全图模式/未选区域）时无面积可折算，保持 "--"。
        val region = data?.regionStats ?: regionCache
        val regionArea = region?.totalAreaM2?.takeIf { it > 0 }
        binding.incBlock2.tvTaskArea.setTextIfChanged(
            when {
                regionArea == null -> "--"
                !inJob -> Fmt.area(0.0)
                else -> Fmt.area(regionArea * seg.percent / 100.0)
            }
        )
        // 剩余段数（存在断点续打时优先显示续打提示）
        val resume = resumeInfo
        binding.incBlock2.tvTaskRemain.setTextIfChanged(
            if (resume != null && resume.remainingPoints > 0) {
                "续打 剩余 ${resume.remainingPoints} 点"
            } else {
                parseRemainSegments(seg)
            }
        )

        // 作业监控：研磨电流 / 研磨功率（与遥控界面一致）
        val vfd = data?.vfd
        val grinderCurrent = vfd?.currentA
        // setValue 内部已做「同值跳过」，等价于原 setTextIfChanged
        binding.incBlock2.cellAutoGrinderCurrent.setValue(Fmt.amp(grinderCurrent))
        binding.incBlock2.cellAutoGrinderPower.setValue(
            Fmt.kw(vfd?.let { ((it.busVoltageV ?: 0f) * (grinderCurrent ?: 0f)) / 1000f })
        )

        // 作业参数回填（不回发接口）
        syncWorkParams(data)
        // 作业区域回填
        syncRegionName(data)
        // 总段数（/segment_progress 的分母 = 段最大索引）：增量规划期间会一路变大，
        // 每拍跟着刷新，供 syncNavPath 里的段号→点索引换算用（"到末尾"的段范围依赖它）
        val segTotal = seg.total
        if (segTotal > 0 && segTotal != navSegTotal) {
            navSegTotal = segTotal
            // 段数变了：地图着色区间要按新段数重算（路径是增量规划出来的，分母会一路变大，
            // "到末尾"的段范围换算依赖它）
            refreshNavSegExec()
        }
        // 段进度分子（/segment_progress 的分子 = 已完成段数）：每拍跟着刷新，
        // 把"已走完"的段着色成完成色（[refreshNavSegExec] 按它换算 doneTo；0 = 还没有走完的段）
        val segCur = seg.current
        if (segCur != navSegCurrent) {
            navSegCurrent = segCur
            refreshNavSegExec()
        }
        // 作业规划路径（grinder.full_path_pts）/ 作业区域轮廓（grinder.region_polygon）
        // 不在这里刷新：它们由 subscribeState() 里那条**不做隐藏跳过**的 realtimeData 收集器
        // 统一驱动，否则本页隐藏期间到达的路径会丢失（见该处注释）。

        // 地图机器人
        if (mp?.available == true) {
            binding.incBlock2.mapContainer.robotX = mp.x
            binding.incBlock2.mapContainer.robotY = mp.y
            binding.incBlock2.mapContainer.robotAngle = mp.yaw
            addTrailPoint(mp.x, mp.y)
        } else if (od != null) {
            binding.incBlock2.mapContainer.robotX = od.x
            binding.incBlock2.mapContainer.robotY = od.y
            binding.incBlock2.mapContainer.robotAngle = od.yaw
            addTrailPoint(od.x, od.y)
        }

        // 作业/导航状态落定（供顶部步骤条 Step 4 复述；作业监控卡不再显示这些内容）：
        // 选点导航等直驱场景以导航状态为任务状态（后端 nav 推送）
        //  active:      导航中
        //  stage=arrived: 已到达（结束态会保持推送，只提示一次）
        //  stage=failed:  导航失败（同上）
        //  stage=idle:    取消/复位 → 待作业
        val nav = data?.nav
        // 作业态必须抢在 nav.active 之前判定：先判 nav.active 就会把"作业中/已暂停"
        // 错显成"导航中"，进度还会取 nav.progress(恒 0) 而不是段进度（inJob 已在函数开头算好）。
        when {
            inJob -> {
                lastNavStage = null
                setActiveStep(4)
                // 用后端 percent 而非 已下发段数/总段数：最后一段只是"下发"时后端仍封顶在 99%，
                // 100% 由 segment_planner.segment_done_callback 在全部段走完后补发。
                // 按分数折算会在最后一段刚开始时就跳 100%，必须是最后一段真正完成才显示 100%。
                val pct = if (seg.total > 0) seg.percent else -1
                setTaskProgress(pct.coerceAtLeast(0))
                binding.incBlock2.tvTaskPercent.setTextIfChanged(if (pct >= 0) "$pct%" else "--")
                binding.incBlock2.tvCurrentTask.setTextIfChanged(
                    when {
                        healing -> "定位自愈中"
                        jobUi == JobUiState.Paused -> "已暂停"
                        else -> "作业中"
                    }
                )
            }
            nav != null && nav.active -> {
                // 后端 nav_stage 在行进全程保持 rotating，到达才切 arrived，故此处不细分转向/行进
                binding.incBlock2.tvCurrentTask.setTextIfChanged("导航中")
                setTaskProgress(nav.progress)
                binding.incBlock2.tvTaskPercent.setTextIfChanged("${nav.progress}%")
                setActiveStep(4)
            }
            nav != null && nav.stage == "arrived" -> {
                if (lastNavStage != "arrived") {
                    lastNavStage = "arrived"
                    toast("已到达目标点")
                }
                binding.incBlock2.tvCurrentTask.setTextIfChanged("已到达")
                setTaskProgress(100)
                binding.incBlock2.tvTaskPercent.setTextIfChanged("100%")
                setActiveStep(4)
            }
            nav != null && nav.stage == "failed" -> {
                if (lastNavStage != "failed") {
                    lastNavStage = "failed"
                    toast("导航失败，请查看操作日志")
                }
                binding.incBlock2.tvCurrentTask.setTextIfChanged("导航失败")
                setTaskProgress(0)
                binding.incBlock2.tvTaskPercent.setTextIfChanged("--")
            }
            else -> {
                // 无导航无作业：idle（无路径）/ ready（有路径未开始）→ 待作业
                lastNavStage = null
                binding.incBlock2.tvCurrentTask.setTextIfChanged("待作业")
                setTaskProgress(0)
                binding.incBlock2.tvTaskPercent.setTextIfChanged("--")
            }
        }

        // 进度卡只在作业中/导航中展开：空闲时左列保持紧凑（原先三行常驻但内容全为 0/--）
        val showProgress = inJob || nav?.active == true
        val progressVisibility = if (showProgress) View.VISIBLE else View.GONE
        if (binding.incBlock2.llJobStatusRow.visibility != progressVisibility) {
            binding.incBlock2.llJobStatusRow.visibility = progressVisibility
            binding.incBlock2.pbTaskProgress.visibility = progressVisibility
        }
        // 已作业面积只对作业有意义（导航中显示 0.00 m² 会误导）
        val areaVisibility = if (inJob) View.VISIBLE else View.GONE
        if (binding.incBlock2.llTaskAreaRow.visibility != areaVisibility) {
            binding.incBlock2.llTaskAreaRow.visibility = areaVisibility
        }

        // 步骤条 Step 4 复述作业状态、进度与本次段范围：状态与进度直接取上面 when
        // 落定的两份文案，不再写第二套判断，否则两处迟早会出现不一致的描述。
        // 不带「作业监控：」前缀（步骤圈已有编号 4），给段信息留宽度。
        val taskText = binding.incBlock2.tvCurrentTask.text.toString()
        val taskPct = binding.incBlock2.tvTaskPercent.text.toString()
        binding.incBlock1.tvStep4Label.setTextIfChanged(
            taskText + (if (taskPct == "--") "" else " $taskPct") + segRangeSuffix(inJob)
        )

        // 物理停障对话框：stop 避障时执行端只是把速度归零，后端没有任何异常状态，
        // 不提示的话操作员只看到"机器人莫名不动"。仅在作业/导航进行中提示，避免
        // 执行端退出后残留；障碍消失后执行端自动续走并把 obstacleDetected 翻回
        // false（状态翻转后端会立即推 WS），对话框随之自动关闭，无需人工确认。
        val obstacleStop = nav != null && nav.obstacleDetected && (inJob || nav.active)
        if (obstacleStop) {
            ObstacleStopDialog.show(binding.root.context, Fmt.dist(nav?.obstacleDistance))
        } else {
            ObstacleStopDialog.dismiss()
        }

        // 主按钮三态：运行中 → 暂停(危险色) / 暂停后 → 继续 / 其余(空闲·就绪) → 开始
        // 指令刚下发、WS 还没翻转状态时显示"…中"并禁用，避免同一指令重复下发。
        val primaryLabel = when {
            pendingJobOp == PendingJobOp.Pause -> "暂停中…"
            pendingJobOp == PendingJobOp.Abort -> "结束中…"
            jobUi == JobUiState.Running -> "暂停"
            jobUi == JobUiState.Paused -> "继续"
            else -> "开始"
        }
        if (binding.incBlock2.btnStartWork.text != primaryLabel) {
            binding.incBlock2.btnStartWork.text = primaryLabel
            binding.incBlock2.btnStartWork.setBackgroundResource(
                if (primaryLabel == "暂停" || pendingJobOp != null) R.drawable.bg_button_danger
                else R.drawable.bg_button_primary
            )
        }
        val canPrimary = !opPending && (inJob || originReady)
        if (binding.incBlock2.btnStartWork.isEnabled != canPrimary) {
            binding.incBlock2.btnStartWork.isEnabled = canPrimary
            binding.incBlock2.btnStartWork.alpha = if (canPrimary) 1f else 0.6f
        }
        val primaryDanger = primaryLabel == "暂停" || pendingJobOp != null
        val primaryVisualKey = "$primaryLabel:$primaryDanger:${ThemeManager.currentCombinedIndex}"
        binding.incBlock2.btnCompactStartWork.apply {
            if (tag != primaryVisualKey) {
                tag = primaryVisualKey
                text = primaryLabel
                setCompoundDrawablesWithIntrinsicBounds(
                    if (primaryLabel.startsWith("暂停")) R.drawable.ic_job_pause
                    else R.drawable.ic_job_play,
                    0,
                    0,
                    0
                )
                setBackgroundResource(
                    if (primaryDanger) R.drawable.bg_map_job_pause
                    else R.drawable.bg_map_job_primary
                )
            }
            if (isEnabled != canPrimary) isEnabled = canPrimary
            val targetAlpha = if (canPrimary) 1f else 0.6f
            if (alpha != targetAlpha) alpha = targetAlpha
        }
        // 结束按钮：只有存在进行中/已就绪的作业时可用，避免空闲态误触清掉后端选区
        val canAbort = jobUi != JobUiState.Idle && !opPending
        if (binding.incBlock2.btnAbortWork.isEnabled != canAbort) {
            binding.incBlock2.btnAbortWork.isEnabled = canAbort
            binding.incBlock2.btnAbortWork.alpha = if (canAbort) 1f else 0.4f
        }
        val abortVisualKey = "$canAbort:${ThemeManager.currentCombinedIndex}"
        binding.incBlock2.btnCompactAbortWork.apply {
            if (tag != abortVisualKey) {
                tag = abortVisualKey
                val color = if (canAbort) {
                    ThemeManager.currentColors.accentRed
                } else {
                    ThemeManager.currentColors.textDim
                }
                setBackgroundResource(
                    if (canAbort) R.drawable.bg_map_job_end
                    else R.drawable.bg_map_job_end_idle
                )
                setTextColor(color)
                compoundDrawableTintList = ColorStateList.valueOf(color)
            }
            if (isEnabled != canAbort) isEnabled = canAbort
        }
    }

    /** 进度只在值变化时写，避免每拍触发进度条的 drawable 重绘 */
    private fun setTaskProgress(progress: Int) {
        val p = progress.coerceIn(0, 100)
        if (binding.incBlock2.pbTaskProgress.progress != p) binding.incBlock2.pbTaskProgress.progress = p
    }

    /** 从段进度解析剩余段数，如 "剩余 7 段"（分母 = 段最大索引，故差值即剩余段数） */
    private fun parseRemainSegments(seg: GrinderUtils.SegmentInfo): String {
        if (seg.total <= 0) return "--"
        return "剩余 ${(seg.total - seg.current).coerceAtLeast(0)} 段"
    }

    override fun onResume() {
        super.onResume()
        applyAutoPanelVisibility()
        if (!RobotManager.isConnected) RobotManager.connect()
        // Fragment hide 后生命周期仍是 RESUMED，onResume 依旧会被调用；
        // 必须跳过隐藏状态，否则会重新启动隐藏的地图引擎，抵消 onHiddenChanged 的暂停效果
        if (!isHidden) {
            runCatching { binding.incBlock2.mapContainer.onResume() }
        }
    }

    override fun onPause() {
        super.onPause()
        runCatching { binding.incBlock2.mapContainer.onPause() }
    }

    override fun onHiddenChanged(hidden: Boolean) {
        super.onHiddenChanged(hidden)
        // Fragment hide/show 不会触发 onPause/onResume，必须在此暂停/恢复地图引擎，
        // 否则隐藏的 OSM+GL 双层引擎持续渲染并跑 Choreographer 逐帧同步，占满主线程导致点击超时
        runCatching { binding.incBlock2.mapContainer.setMapVisible(!hidden) }
        // 停障对话框是本页的提示，切走就不该再挂着；回到本页且障碍未清会由 WS 推送重新弹出
        if (hidden) {
            ObstacleStopDialog.dismiss()
            // 「开始作业」确认框属于本页操作，切走即失效：隐藏期间 updatePositionAndTask
            // 不再运行，dismissJobStartIfStale 也停摆，别处开了作业它不会自动关闭。
            // （LocLowPauseDialog 不能关：那是车机安全暂停提醒，用户可能正在别的页看地图）
            JobStartDialog.dismiss()
        } else {
            applyAutoPanelVisibility()
            ensureMapDataLoaded()
            // 隐藏期间订阅不再跳过（见上方不带 this 的收集器）：增量已由
            // SbMapHostContainer 累积进 state，并在上面 setMapVisible(true) 重建引擎时
            // 由 replayTo 补放，开关边界上的丢格问题已消除。
            // 只剩累积溢出一种情况：超过上限后增量被整体丢弃（无法再还原），
            // 用最近一次整图重建；复位栅格指纹保证 setMapData 不被去重挡掉。
            if (binding.incBlock2.mapContainer.consumePendingDiffOverflow()) {
                lastGridW = -1
                lastGridH = -1
                lastGridHash = 0
                RobotManager.getCurrentMapGrid()?.let { binding.incBlock2.mapContainer.setMapData(it) }
            }
            // 补一次整页状态与栅格（隐藏期间若控件尚未完成布局，上面那次会被宽度检查挡掉）
            RobotManager.realtimeData.value?.let { data ->
                updateGridmapFromWS(data.gridmap)
                updateMapDiff(data.mapDiff)
            }
            updatePositionAndTask()
            restoreJobOverlays()
        }
    }

    override fun onDestroyView() {
        ObstacleStopDialog.dismiss()
        LocLowPauseDialog.dismiss()
        locGuardArmed = true
        ThemeManager.removeChangeListener(themeListener)
        runCatching { binding.incBlock2.mapContainer.onDestroy() }
        super.onDestroyView()
        _binding = null
        // 视图重建后控件都是"可用"初值，锁标记必须一起复位，否则 applyEditLock 会因为
        // "值没变"被短路 —— 作业还在跑，区域/路径却成了可编辑
        editLocked = false
    }
}

/** 文案未变化时不 setText：本页每条 WS（约 2Hz）都会整页刷新，避免重复触发布局 */
private fun TextView.setTextIfChanged(value: CharSequence) {
    if (text?.toString() == value.toString()) return
    text = value
}

/** pause/abort 下发后等待 WS 翻转状态的最长时间；超时恢复按钮，避免 WS 断流把界面锁死 */
private const val JOB_OP_CONFIRM_TIMEOUT_MS = 3000L
