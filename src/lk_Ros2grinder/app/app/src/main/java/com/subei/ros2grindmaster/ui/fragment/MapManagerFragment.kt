package com.subei.ros2grindmaster.ui.fragment

import com.subei.ros2grindmaster.widget.dialog.SbConfirmDialog
import android.content.Intent
import android.os.Bundle
import android.view.LayoutInflater
import android.view.View
import android.view.ViewGroup
import androidx.lifecycle.lifecycleScope
import androidx.recyclerview.widget.LinearLayoutManager
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseFragment
import com.subei.ros2grindmaster.data.model.MapItem
import com.subei.ros2grindmaster.data.model.RobotState
import com.subei.ros2grindmaster.databinding.FragmentMapManagerBinding
import com.subei.ros2grindmaster.network.api.ApiResult
import com.subei.ros2grindmaster.ui.activity.MapManageActivity
import com.subei.ros2grindmaster.ui.activity.MapManageSlamActivity
import com.subei.ros2grindmaster.ui.adapter.MapListAdapter
import com.subei.ros2grindmaster.utils.GrinderUtils
import com.subei.ros2grindmaster.widget.dialog.ActionFailDialog
import com.subei.ros2grindmaster.widget.dialog.OperationFailedException
import com.subei.ros2grindmaster.widget.dialog.guardedOperation
import com.subei.ros2grindmaster.widget.dialog.isGuardedOperationRunning
import com.subei.ros2grindmaster.widget.dialog.orThrow
import com.subei.ros2grindmaster.widget.util.applyListEntrance
import com.subei.ros2grindmaster.widget.dialog.robot.PathPlanDialog
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.manager.applyMapTheme
import com.subei.ros2grindmaster.widget.sbMapCommon.engine.sbMapGl.MapRendererUtils
import com.subei.ros2grindmaster.widget.sbMapCommon.ui.MapAreaEditor
import com.subei.sbtools.common.LogUtils
import com.subei.ros2grindmaster.widget.util.collectWhileStarted
import com.subei.ros2grindmaster.widget.util.collectWhileVisible
import com.subei.ros2grindmaster.widget.util.displayPose
import kotlinx.coroutines.launch

/**
 * 地图管理页面 — 参考先锋860风格
 *
 * 布局：左(地图列表+Tab) | 中(地图预览) | 右(路径列表)
 */
class MapManagerFragment : BaseFragment() {

    private var _binding: FragmentMapManagerBinding? = null
    private val binding get() = _binding!!

    private lateinit var mapListAdapter: MapListAdapter

    private var selectedMapName: String? = null

    /** 当前选中的路径方案编号（1~24），null 表示未选过 */
    private var selectedPathVariant: Int? = null

    /** 车机下发的当前作业区域多边形（grinder.region_polygon）：作为附加区域随分区图层一起渲染，
     *  与自动页 [AutoFragment] 的区域轮廓对齐。null/空表示车机当前无选区。 */
    private var regionPolygon: List<List<Double>>? = null
    private var lastRegionKey: String? = null

    /** true=未框选区域，对整张地图出路径（后端空多边形=全图模式）；false=已框选 */
    private var wholeMapMode = true

    /** 后端 segment_planner 是否已收到当前选区（全图/框选）并生成过路径 */
    private var regionSynced = false

    /** 选区会话所属的地图名：与当前地图不同即视为切图，会话状态需复位 */
    private var syncedRegionMapName: String? = null

    /** 地图区域绘制器（点路径先选区域：支持直接在地图界面绘制作业区域） */
    private lateinit var areaEditor: MapAreaEditor

    /** 区域绘制模式（跨次打开保留上次选择：多边形逐点 / 矩形框选） */
    private var regionDrawMode = MapAreaEditor.DrawMode.POLYGON

    /** 主题变化监听器：统一地图配色随主题深浅（见 applyMapTheme） */
    private val themeListener: () -> Unit = {
        if (_binding != null) binding.mapContainer.applyMapTheme()
    }

    override fun onCreateView(inflater: LayoutInflater, container: ViewGroup?, savedInstanceState: Bundle?): View {
        _binding = FragmentMapManagerBinding.inflate(inflater, container, false)
        return binding.root
    }

    override fun onViewCreated(view: View, savedInstanceState: Bundle?) {
        super.onViewCreated(view, savedInstanceState)
        initMapList()
        initMap()
        // 初始 add().hide() 同事务提交时 onHiddenChanged 时序不可靠（可能在 view 创建前触发，
        // 此时 binding 为空被 runCatching 吞掉），必须在此确定性暂停隐藏的地图引擎；
        // 否则 Choreographer 逐帧同步循环空转占满主线程导致 ANR（Input dispatching timed out）
        if (isHidden) {
            binding.mapContainer.setMapVisible(false)
        }
        setupActions()
        initRegionDrawing()
        loadMaps()
        observeMapList()
        observeCurrentMap()
        observeCurrentMapGrid()
        observeAreas()
        observeRegionPolygon()
        observeNavProgress()
    }

    private fun initMapList() {
        mapListAdapter = MapListAdapter(onItemClick = { map -> onMapItemClicked(map) })
        binding.rvMapList.layoutManager = LinearLayoutManager(requireContext())
        binding.rvMapList.adapter = mapListAdapter
        binding.rvMapList.applyListEntrance()
    }

    /**
     * 列表项点击：点的已是当前地图则只刷新预览；
     * 否则弹确认框 —— 点「切换」才真正切换当前地图，点「取消」不做任何改变
     * （列表选中态与中间地图都保持原样）。
     */
    private fun onMapItemClicked(map: MapItem) {
        if (map.name == RobotManager.currentMapName.value) {
            selectMap(map)
            return
        }
        val label = map.displayName.ifEmpty { map.name }
        SbConfirmDialog.show(
            context = requireContext(),
            title = "切换地图",
            message = "是否切换到地图「$label」？",
            confirmText = "切换"
        ) { switchToMap(map, label) }
    }

    /** 确认后真正切换当前地图（WS select_map）；成功后由 [observeCurrentMap] 把列表选中态与预览切到新地图 */
    private fun switchToMap(map: MapItem, label: String) {
        viewLifecycleOwner.lifecycleScope.launch {
            if (!isAdded) return@launch
            guardedOperation(
                loadingMsg = "切换地图中...",
                okText = "已切换到: $label",
                actionName = "切换地图",
                onLog = { type, msg -> getLogAdapter()?.addLog(msg, type) },
            ) {
                try {
                    RobotManager.switchMap(map.name)
                } catch (e: Exception) {
                    throw OperationFailedException("切换地图失败", e.message ?: "网络异常，请重试")
                }
            }
        }
    }

    private fun initMap() {
        binding.mapContainer.mode = com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapMode.MAP_MANAGEMENT
        binding.mapContainer.showZoomToolbar = true
        // 选点导航：显示机器人实时位置
        binding.mapContainer.showRobot = true
        // 白色地图底：关闭透明叠加（透明 GLSurfaceView 在部分设备上合成失败会整块发黑），
        // 改为不透明渲染 + 白色清屏，使地图区域恒定白底 + 深色障碍物
        binding.mapContainer.transparentBackground = false
        binding.mapContainer.applyMapTheme()
        ThemeManager.addChangeListener(themeListener)
        observeRobotPose()
        areaEditor = MapAreaEditor(binding.mapContainer)
    }

    private fun setupActions() {
        binding.btnCreateMap.setOnClickListener {
            openMapManage(MapManageSlamActivity::class.java)
        }

        // 管理按钮：跳转到地图管理页（卡片式入口：建图/标点/区域/编辑）
        binding.btnManageMap.setOnClickListener {
            openMapManage(MapManageActivity::class.java)
        }

        // 导航进度浮层上的「取消导航」：中断当前导航，让机器人回到空闲（固件升级的前置条件）
        binding.btnNavCancel.setOnClickListener {
            viewLifecycleOwner.lifecycleScope.launch {
                if (!isAdded) return@launch
                // 与竖屏导航页同一口径：走 guardedOperation —— 取消指令未送达（后端 Error /
                // 未连接）时弹框提示，只有成功才记日志，避免"车还在走、界面却显示已取消"的漏判
                val ok = guardedOperation(
                    loadingMsg = "正在取消导航...",
                    okText = "导航已取消",
                    actionName = "取消导航",
                    onLog = { type, msg -> getLogAdapter()?.addLog(msg, type) },
                ) {
                    RobotManager.apiClient?.cancelNav().orThrow()
                }
                if (ok) {
                    getLogAdapter()?.addLog("导航已取消", "stop")
                    // 立即收起工具条，不等下一拍推送（后端复位 nav/robot_mode 有延迟）
                    binding.llNavProgressBar.visibility = View.GONE
                }
            }
        }
    }

    /**
     * 持续订阅机器人实时位姿，驱动预览地图上的机器人位置
     */
    private fun observeRobotPose() {
        // 本页在地图 Tab 切换时常驻 STARTED：隐藏时必须跳过整段重算（见 FlowExt 注释），
        // 否则后台仍按推送频率更新机器人位姿并 invalidate。切回可见后由下一拍推送自然补上。
        RobotManager.realtimeData.collectWhileVisible(viewLifecycleOwner, this) { data ->
            val pose = data.displayPose() ?: return@collectWhileVisible
            // 位姿未变化时跳过重绘，避免 WS 高频推送空转
            if (binding.mapContainer.robotX == pose.x && binding.mapContainer.robotY == pose.y && binding.mapContainer.robotAngle == pose.yaw) return@collectWhileVisible
            binding.mapContainer.robotX = pose.x
            binding.mapContainer.robotY = pose.y
            binding.mapContainer.robotAngle = pose.yaw
            binding.mapContainer.invalidate()
        }
    }

    // ───────────────────────────────────────────────
    // 路径规划（作业区域 + 路径方案，一个自定义对话框完成）
    // ───────────────────────────────────────────────

    /**
     * 「路径」入口：在 [PathPlanDialog] 一个自定义界面里同时选作业区域与路径方案，
     * 确认后一次性同步区域 + 下发方案，替代"先弹系统对话框选区域、再弹方案对话框"的两段式流程。
     *
     * @param initialRegion 打开时的区域状态（绘完区域回来时传 Drawn，否则按 wholeMapMode 推断）
     */
    private fun showPathPlanDialog(initialRegion: PathPlanDialog.Region? = null) {
        val mapName = RobotManager.currentMapName.value
        if (mapName.isNullOrEmpty()) {
            toast("请先创建地图")
            return
        }
        // 路径规划只作用于当前地图：预览非当前地图时框选的世界坐标不属于当前图，禁止提交
        if (selectedMapName != mapName) {
            ActionFailDialog.show(requireContext(), "仅当前地图可规划路径，请在列表中选中当前地图", "无法规划路径")
            return
        }
        viewLifecycleOwner.lifecycleScope.launch {
            val api = RobotManager.apiClient
            if (api == null) {
                toast("未连接机器人，无法获取分区列表")
                return@launch
            }
            val result = runCatching { api.fetchMapAreas(mapName) }.getOrNull()
            val areas = when (result) {
                is ApiResult.Success -> result.data ?: emptyList()
                else -> {
                    toast("获取分区列表失败: ${result?.message ?: "网络异常"}")
                    return@launch
                }
            }
            if (!isAdded || _binding == null) return@launch
            val current = selectedPathVariant
                ?: GrinderUtils.variantFromBackend(RobotState.latestData?.pathVariant ?: 0).coerceIn(1, 24)
            PathPlanDialog.show(
                context = requireContext(),
                mapName = RobotManager.formattedMapName ?: mapName,
                areas = areas,
                initialRegion = initialRegion ?: if (wholeMapMode) PathPlanDialog.Region.WholeMap else null,
                currentVariant = current,
                onDrawRegion = { startRegionDrawing() },
                onConfirm = { applyPathPlan(it) },
            )
        }
    }

    /** 分区对象 → 顶点列表 [[x,y],...]（坐标缺失的顶点直接丢弃） */
    private fun areaPoints(area: Map<String, Any>): List<List<Double>> =
        (area["points"] as? List<*>)?.mapNotNull { p ->
            (p as? List<*>)?.mapNotNull { v -> (v as? Number)?.toDouble() }
                ?.takeIf { it.size >= 2 }
        } ?: emptyList()

    /** 地图直接绘制：进入绘制模式（按钮集成在地图画布浮层上） */
    private fun initRegionDrawing() {
        binding.mapContainer.onMapClicked = { wx, wy ->
            if (areaEditor.isDrawing) {
                binding.mapContainer.post { areaEditor.addPoint(wx, wy) }
            }
        }
        // 顶点数随绘制/拖动实时变化（矩形框选、拖角点等路径不经过点击事件，必须靠回调驱动）
        areaEditor.onPointsChanged = {
            val b = _binding
            if (b != null) {
                val text = "${areaEditor.pointCount} 个顶点"
                if (b.tvRegionDrawCount.text != text) b.tvRegionDrawCount.text = text
            }
        }
        binding.btnRegionDrawMode.setOnClickListener { toggleRegionDrawMode() }
        binding.btnRegionDrawUndo.setOnClickListener { areaEditor.undoLastPoint() }
        binding.btnRegionDrawCancel.setOnClickListener { exitRegionDrawing() }
        binding.btnRegionDrawFinish.setOnClickListener { finishRegionDrawing() }
    }

    private fun startRegionDrawing() {
        areaEditor.startDrawing(regionDrawMode)
        applyRegionDrawModeTexts()
        binding.llRegionDrawBar.visibility = View.VISIBLE
    }

    /** 在「多边形」与「矩形」之间切换绘制模式（切换会清空本次已放置的顶点） */
    private fun toggleRegionDrawMode() {
        regionDrawMode = if (regionDrawMode == MapAreaEditor.DrawMode.RECT) {
            MapAreaEditor.DrawMode.POLYGON
        } else {
            MapAreaEditor.DrawMode.RECT
        }
        areaEditor.setDrawMode(regionDrawMode)
        applyRegionDrawModeTexts()
    }

    /** 同步浮层上的提示文本与模式按钮文案 */
    private fun applyRegionDrawModeTexts() {
        val rect = regionDrawMode == MapAreaEditor.DrawMode.RECT
        binding.tvRegionDrawHint.text =
            if (rect) "● 按住地图拖拽框选矩形，框好后可拖四周手柄整体缩放"
            else "● 点击地图加顶点 / 拖边中点加密，满 3 点后可拖四周手柄整体缩放"
        binding.btnRegionDrawMode.text = if (rect) "模式: 矩形" else "模式: 多边形"
        binding.tvRegionDrawCount.text = "${areaEditor.pointCount} 个顶点"
    }

    private fun exitRegionDrawing() {
        if (::areaEditor.isInitialized && areaEditor.isDrawing) areaEditor.cancelDrawing()
        binding.llRegionDrawBar.visibility = View.GONE
    }

    /** 完成绘制：多边形 ≥3 顶点 / 矩形已框选 → 提交为作业区域 → 回到路径规划对话框选方案 */
    private fun finishRegionDrawing() {
        if (!areaEditor.canFinish()) {
            toast(if (regionDrawMode == MapAreaEditor.DrawMode.RECT) "请按住地图拖拽框选一个矩形" else "至少需要 3 个顶点才能构成区域")
            return
        }
        val pts = areaEditor.getPoints().map { listOf(it.first, it.second) }
        exitRegionDrawing()
        viewLifecycleOwner.lifecycleScope.launch {
            if (submitSelectedRegion(pts)) showPathPlanDialog(PathPlanDialog.Region.Drawn(pts))
        }
    }

    /** 提交作业区域到后端，返回是否成功 */
    private suspend fun submitSelectedRegion(points: List<List<Double>>): Boolean {
        if (!isAdded) return false
        return guardedOperation(
            loadingMsg = "正在提交作业区域...",
            okText = "作业区域已更新",
            actionName = "提交作业区域",
            onLog = { type, msg -> getLogAdapter()?.addLog(msg, type) },
        ) {
            val result = runCatching {
                RobotManager.apiClient?.postSelectedRegion(points, frameId = "map")
            }.getOrElse { e ->
                throw OperationFailedException("提交失败", e.message ?: "网络异常，请重试")
            }
            when (result) {
                is ApiResult.Success -> {
                    wholeMapMode = false
                    regionSynced = true
                }
                is ApiResult.Error -> throw OperationFailedException("提交失败", result.message ?: "请重试")
                null -> throw OperationFailedException("提交失败", "未连接机器人")
            }
        }
    }

    /** 确认路径规划：先同步作业区域到后端，再下发方案（本页地图不绘制作业路径） */
    private fun applyPathPlan(plan: PathPlanDialog.Result) {
        val prevVariant = selectedPathVariant
        selectedPathVariant = plan.variant
        viewLifecycleOwner.lifecycleScope.launch {
            if (!isAdded) return@launch
            val ok = guardedOperation(
                loadingMsg = "正在下发路径方案${plan.variant}...",
                okText = "路径方案${plan.variant}下发成功",
                actionName = "下发路径方案",
                onLog = { type, msg -> getLogAdapter()?.addLog(msg, type) },
            ) {
                // ① 同步作业区域（Drawn 在绘制完成时已提交，跳过以免重复下发）
                when (val region = plan.region) {
                    is PathPlanDialog.Region.WholeMap -> {
                        // 首次切全图或此前是本会话首次规划：补发空多边形，触发后端全图路径
                        if (!wholeMapMode || !regionSynced) {
                            val r = runCatching { RobotManager.apiClient?.clearSelectedRegion() }.getOrElse { e ->
                                throw OperationFailedException("作业区域同步失败", e.message ?: "网络异常，请重试")
                            }
                            if (r !is ApiResult.Success) {
                                throw OperationFailedException(
                                    "作业区域同步失败",
                                    (r as? ApiResult.Error)?.message ?: "未连接机器人"
                                )
                            }
                        }
                        wholeMapMode = true
                        regionSynced = true
                    }

                    is PathPlanDialog.Region.Existing -> {
                        val pts = areaPoints(region.area)
                        if (pts.size < 3) {
                            throw OperationFailedException("作业区域无效", "分区顶点不足 3 个")
                        }
                        val r = runCatching { RobotManager.apiClient?.postSelectedRegion(pts, frameId = "map") }
                            .getOrElse { e ->
                                throw OperationFailedException("作业区域同步失败", e.message ?: "网络异常，请重试")
                            }
                        if (r !is ApiResult.Success) {
                            throw OperationFailedException(
                                "作业区域同步失败",
                                (r as? ApiResult.Error)?.message ?: "未连接机器人"
                            )
                        }
                        wholeMapMode = false
                        regionSynced = true
                    }

                    is PathPlanDialog.Region.Drawn -> {
                        wholeMapMode = false
                        regionSynced = true
                    }
                }
                // ② 下发路径方案：仅下发，不在本页地图绘制作业路径（作业路径只在自动页显示）
                val backendVariant = GrinderUtils.variantToBackend(plan.variant)
                val result = RobotManager.apiClient?.setPathVariant(backendVariant, plan.edgeSweep)
                if (result is ApiResult.Error) {
                    throw OperationFailedException("方案下发失败", result.message ?: "请检查机器人连接后重试")
                }
                if (result !is ApiResult.Success) {
                    throw OperationFailedException("方案下发失败", "后端无响应，请检查机器人连接后重试")
                }
            }
            // 下发失败（如作业进行中被后端 409 拒绝）：回滚选中态，避免显示成已切换
            if (!ok) selectedPathVariant = prevVariant
        }
    }

    private fun loadMaps() {
        viewLifecycleOwner.lifecycleScope.launch {
            if (!RobotManager.isConnected) {
                toast("未连接机器人")
                return@launch
            }
            // 统一走 RobotManager 刷新：同时更新全局地图列表缓存（「自动」页的地图选择、
            // 左上角尺寸卡都读这份缓存），避免本页自己 fetch 导致"页面已刷新、全局缓存还是旧的"
            RobotManager.loadMapList()
            if (RobotManager.mapListResponse.value?.data == null) {
                LogUtils.e("MapManager", "加载地图列表失败")
                toast("加载地图列表失败")
                return@launch
            }
            renderMapList()
        }
    }

    /**
     * 把全局地图列表缓存渲染到左侧列表 + 数量 + 当前地图标记。
     *
     * 单独抽出来是因为它有两条触发路径：本页主动拉取（[loadMaps]）和缓存被别处更新
     * （[observeMapList]）。结束建图是在**建图页**里调 [RobotManager.loadMapList] 的，
     * 本页此时可能还隐藏着（生命周期封顶在 STARTED，onResume 不会触发）；
     * 只靠 onResume 重拉会漏掉那次更新，新保存的地图要等用户切回本页才出现。
     */
    private fun renderMapList() {
        val data = RobotManager.mapListResponse.value?.data ?: return
        val maps = data.maps ?: emptyList()
        mapListAdapter.submitList(maps)
        // 地图总数量
        val total = data.count?.takeIf { it > 0 } ?: maps.size
        binding.tvMapCount.text = "共 $total 张地图"
        // 标记当前地图并默认选中它；切换当前地图只在用户点列表项并确认后发生
        val current = RobotManager.currentMapName.value
        mapListAdapter.setCurrentName(current)
        if (maps.isNotEmpty() && selectedMapName == null) {
            val target = maps.firstOrNull { it.name == current } ?: maps[0]
            selectMap(target)
        }
    }

    /** 订阅全局地图列表缓存：任何页面刷新了列表（如结束建图保存新图）都在本页立即生效 */
    private fun observeMapList() {
        RobotManager.mapListResponse.collectWhileStarted(viewLifecycleOwner) { renderMapList() }
    }

    private fun selectMap(map: MapItem) {
        selectedMapName = map.name
        mapListAdapter.setSelectedName(map.name)

        viewLifecycleOwner.lifecycleScope.launch {
            runCatching {
                val grid = if (map.name == RobotManager.currentMapName.value) {
                    RobotManager.ensureCurrentMapDataLoaded()
                    RobotManager.getCurrentMapGrid()
                } else {
                    RobotManager.getMapGrid(map.name)
                }
                grid?.let { binding.mapContainer.setMapData(it) }
            }.onFailure {
                LogUtils.e("MapManager", "加载地图数据失败: ${it.message}")
            }
            // 区域覆盖层：分区数据只属于当前地图，预览其他地图时清空
            if (map.name == RobotManager.currentMapName.value) {
                // 重连场景：车机作业区域轮廓可能已随首帧全量快照到达，而本页订阅建立时
                // selectedMapName 尚未确定被判为"非当前地图"跳过、指纹被复位；
                // 选中当前地图后立即按最新快照补一次绘制，不必等后续 WS 推送（空闲时最慢 10s 心跳）
                backfillJobGeometry()
                renderMapLayers(RobotManager.mapAreas.value)
            } else {
                binding.mapContainer.clearAreas()
            }
        }
    }

    /** 按 RobotManager 最新快照回填当前地图上的作业区域轮廓（重连后立即显示） */
    private fun backfillJobGeometry() {
        val grinder = RobotManager.realtimeData.value?.grinder
        grinder?.regionPolygon?.let { poly ->
            lastRegionKey = poly.toString()
            regionPolygon = poly
        }
    }

    /** 当前地图变化（切换/回填）时刷新列表"当前"徽标，并把列表选中态与预览切到当前地图 */
    private fun observeCurrentMap() {
        RobotManager.currentMapName.collectWhileStarted(viewLifecycleOwner) { name ->
            if (!isAdded || _binding == null) return@collectWhileStarted
            // 切图：作业区域同步标志与旧图下发的目标点/原点标记都属于上一张地图，
            // 必须复位，否则新图上会沿用旧图的"已同步"标志而跳过选区补发，并画出旧坐标系标记
            if (name != syncedRegionMapName) {
                val prev = syncedRegionMapName
                syncedRegionMapName = name
                resetRegionSessionForMapSwitch(prev, name)
            }
            mapListAdapter.setCurrentName(name)
            // 选中态与预览始终跟随当前地图（切换只在用户确认后发生）；
            // 列表加载早于当前地图回填时（currentMapName 曾为 null）也在此校正
            if (name != null && name != selectedMapName) {
                val map = mapListAdapter.currentList.firstOrNull { it.name == name }
                if (map != null) selectMap(map)
            }
        }
    }

    /**
     * 切图：作业区域选区同步标志属于上一张地图，复位为"未同步"，
     * 让新地图首次规划时重新下发选区；同时清掉旧图坐标系下已画的
     * 作业区域轮廓 / 目标点 / 原点标记 —— 新图不该显示任何旧图内容。
     *
     * 注意：这里不复位 [lastRegionKey]。新建地图后车机侧旧图的 region_polygon 仍会原样推送
     * （内容不变），指纹保持不变才能让 [observeRegionPolygon] 判为"无变化"而不把旧图内容
     * 重新画到新图上。
     *
     * @param prevName 切换前的地图名，[newName] 为切换后的地图名。仅当"确有切换"
     *   （prevName 非空且与新名不同）时才清空已画内容 —— `null → 地图A` 只是当前地图的
     *   首次回填（App 重开连上机器人的重连场景），并非切换：此时若清掉刚落图的作业区域轮廓，
     *   而 [lastRegionKey] 已由 [backfillJobGeometry] 写入、[observeRegionPolygon] 会判为
     *   "无变化"跳过，区域轮廓将永久空白。
     */
    private fun resetRegionSessionForMapSwitch(prevName: String?, newName: String?) {
        wholeMapMode = true
        regionSynced = false
        if (prevName != null && prevName != newName) {
            binding.mapContainer.clearNav()
            regionPolygon = null
        }
        renderMapLayers(RobotManager.mapAreas.value)
    }

    /**
     * 当前地图栅格变化（改图提交后由 fetchAllMapData 回填）时刷新预览底图。
     * 自动页 / 导航页都订阅 currentMapData，本页此前只在选中列表项时渲染，
     * 导致改完图返回后预览仍是旧图。
     */
    private fun observeCurrentMapGrid() {
        RobotManager.currentMapData.collectWhileStarted(viewLifecycleOwner) { mapData ->
            if (mapData?.available != true || !isAdded || _binding == null) return@collectWhileStarted
            // 只刷新正在预览的那张图；改图只作用于当前地图，预览别的图时不动
            val previewed = selectedMapName ?: return@collectWhileStarted
            if (previewed != RobotManager.currentMapName.value) return@collectWhileStarted
            viewLifecycleOwner.lifecycleScope.launch {
                runCatching {
                    val grid = RobotManager.getMapGrid(previewed)
                    grid?.let { binding.mapContainer.setMapData(it) }
                }.onFailure {
                    LogUtils.e("MapManager", "刷新地图预览失败: ${it.message}")
                }
            }
        }
    }

    /**
     * 区域数据变化（区域管理页新建/编辑/删除后由 RobotManager 广播）时刷新地图上的区域，
     * 使本页在显示当前地图时与自动页一样自动刷新。
     * 只作用于正在预览的当前地图：RobotManager.mapAreas 只保存当前地图的分区，
     * 预览其他地图时不动（与 [observeCurrentMapGrid] 一致）。
     */
    private fun observeAreas() {
        RobotManager.mapAreas.collectWhileStarted(viewLifecycleOwner) { areas ->
            if (!isAdded || _binding == null) return@collectWhileStarted
            val previewed = selectedMapName ?: return@collectWhileStarted
            if (previewed != RobotManager.currentMapName.value) return@collectWhileStarted
            renderMapLayers(areas)
        }
    }

    /**
     * 车机下发的作业区域轮廓（grinder.region_polygon）变化时叠加到区域图层上。
     * 这样别的手机框选后，本页也能看到同一个作业区域；本地不保存该多边形，完全以车机为准。
     * 区域属于当前地图：预览其他地图时不画（与 [observeAreas]/[observeNavPath] 一致）。
     */
    private fun observeRegionPolygon() {
        RobotManager.realtimeData.collectWhileVisible(viewLifecycleOwner, this) { data ->
            if (!isAdded || _binding == null) return@collectWhileVisible
            if (selectedMapName != RobotManager.currentMapName.value) {
                if (regionPolygon != null) {
                    regionPolygon = null
                    lastRegionKey = null
                    renderMapLayers(RobotManager.mapAreas.value)
                }
                return@collectWhileVisible
            }
            val pts = data?.grinder?.regionPolygon
            val key = pts.toString()
            if (key == lastRegionKey) return@collectWhileVisible
            lastRegionKey = key
            regionPolygon = pts
            renderMapLayers(RobotManager.mapAreas.value)
        }
    }

    /**
     * 导航进度工具条：本页可发起「选点导航/标点导航」，导航中在浮层上显示进度并
     * 提供「取消导航」；导航结束(到达/失败/取消)后自动隐藏。
     *
     * 显示条件 = 导航中(nav.active) 或 robot_mode=navigation（顶栏徽章显示「导航」的口径），
     * 两者取或：WS 增量帧偶尔不带 nav 字段，只认 nav.active 会出现"顶栏显示导航中、
     * 地图页却没有取消入口"的漏判；作业中(robot_mode=job / job_state=paused)仍不显示，
     * 作业的中断入口在「自动」页(暂停/停止)，此处不该出现取消导航。
     */
    private fun observeNavProgress() {
        RobotManager.realtimeData.collectWhileVisible(viewLifecycleOwner, this) { data ->
            if (!isAdded || _binding == null) return@collectWhileVisible
            val nav = data?.nav
            val navigating = nav?.active == true || data?.robotMode == "navigation"
            // 作业中一律不显示导航进度条：robot_mode 可能未切到 job（旧版后端/重启），
            // 用 job_state 兜底，避免作业中在地图页冒出"取消导航"
            val inJob = data?.robotMode == "job" ||
                data?.jobState == "running" || data?.jobState == "paused"
            if (!navigating || inJob) {
                if (binding.llNavProgressBar.visibility != View.GONE) {
                    binding.llNavProgressBar.visibility = View.GONE
                }
                return@collectWhileVisible
            }
            binding.llNavProgressBar.visibility = View.VISIBLE
            // nav 缺失时保留上一拍进度，避免进度条忽归零
            if (nav != null) {
                val percent = nav.progress.coerceIn(0, 100)
                binding.pbNavProgress.progress = percent
                binding.tvNavProgressPercent.text = "$percent%"
            }
        }
    }

    /**
     * 分区图层 + 车机作业区域轮廓合并渲染。
     * [MapRendererUtils.renderAreas] 内部先 clearAreas 再逐个 addArea，所以两者必须合成一次调用 ——
     * 分两次画的话后一次会把前一次清掉。
     */
    private fun renderMapLayers(areas: List<Map<String, Any>>) {
        val pts = regionPolygon
        val merged = if (pts == null || pts.size < 3) areas else areas + mapOf<String, Any>(
            "id" to "selected_region",
            "name" to "作业区域",
            "type" to "WORKING",
            "points" to pts,
        )
        MapRendererUtils.renderAreas(binding.mapContainer, merged)
    }

    private fun openMapManage(target: Class<out android.app.Activity>) {
        if (!RobotManager.isConnected) RobotManager.connect()
        startActivity(Intent(requireContext(), target))
    }

    override fun onResume() {
        super.onResume()
        if (!RobotManager.isConnected) RobotManager.connect()
        // 从建图页保存地图返回时刷新列表，确保新地图显示。
        // 但受保护操作（如选点导航下发 /nav/goal）进行中不刷新——
        // 该操作未返回前又插入 GET /slam/maps，会与导航指令并发打到后端
        if (!isHidden && !isGuardedOperationRunning()) loadMaps()
        // Fragment hide 后生命周期仍是 RESUMED，onResume 依旧会被调用；
        // 必须跳过隐藏状态，否则会重新启动隐藏的地图引擎，抵消 onHiddenChanged 的暂停效果
        if (!isHidden) runCatching {
            // 重新应用白底主题：不能调 applyAppTheme（会用默认主题覆盖白底，深色主题下地图变黑）
            binding.mapContainer.applyMapTheme()
            binding.mapContainer.onResume()
        }
    }

    override fun onPause() {
        super.onPause()
        runCatching { binding.mapContainer.onPause() }
    }

    override fun onHiddenChanged(hidden: Boolean) {
        super.onHiddenChanged(hidden)
        // Fragment hide/show 不会触发 onPause/onResume，必须在此暂停/恢复地图引擎，
        // 否则隐藏的 OSM+GL 双层引擎持续渲染并跑 Choreographer 逐帧同步，占满主线程导致点击超时
        runCatching { binding.mapContainer.setMapVisible(!hidden) }
        // 主题可能已在后台（设置页）切换：引擎懒加载时 currentEngine 可能为 null，
        // 主题切换的 themeListener 会落空；每次页面重新可见时强制刷新地图配色。
        // （引擎创建后 replayTo 也会兜底应用主题，此处双保险）
        if (!hidden) runCatching { binding.mapContainer.applyMapTheme() }
    }

    override fun onDestroyView() {
        ThemeManager.removeChangeListener(themeListener)
        runCatching { binding.mapContainer.onDestroy() }
        super.onDestroyView()
        _binding = null
    }
}
