package com.subei.ros2grindmaster.ui.activity

import android.Manifest
import android.content.Context
import android.content.Intent
import android.content.SharedPreferences
import android.content.pm.PackageManager
import android.os.Build
import android.os.Bundle
import android.view.View
import android.widget.FrameLayout
import android.widget.ImageView
import android.widget.LinearLayout
import android.widget.TextView

import androidx.fragment.app.Fragment
import androidx.activity.result.contract.ActivityResultContracts
import androidx.core.content.ContextCompat
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.ViewModelProvider
import androidx.lifecycle.lifecycleScope
import kotlinx.coroutines.launch
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.config.Config
import com.subei.ros2grindmaster.ui.adapter.RobotLogAdapter
import com.subei.ros2grindmaster.network.api.ApiClient
import com.subei.ros2grindmaster.base.BaseActivity
import com.subei.ros2grindmaster.data.model.RealtimeData
import com.subei.ros2grindmaster.data.model.RobotState
import com.subei.ros2grindmaster.databinding.ActivityMainGrinderBinding
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.ros2grindmaster.widget.manager.PermissionManager
import com.subei.ros2grindmaster.widget.manager.Permissions
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.common.SbSidebarNavItem
import com.subei.ros2grindmaster.widget.common.SbSidebarStatRow
import com.subei.ros2grindmaster.widget.common.SidebarVisibilityPref
import com.subei.ros2grindmaster.widget.dialog.RobotConnectFailDialog
import com.subei.ros2grindmaster.widget.dialog.RobotConnectLoadingDialog
import com.subei.ros2grindmaster.widget.dialog.common.CommonToast
import com.subei.ros2grindmaster.widget.dialog.robot.JobInProgressDialog
import com.subei.ros2grindmaster.widget.dialog.createLoadingDialog
import com.subei.ros2grindmaster.widget.dialog.dismissWithMinDuration
import com.subei.ros2grindmaster.widget.dialog.showResult
import com.subei.ros2grindmaster.widget.util.collectLatestWhileStarted
import com.subei.ros2grindmaster.widget.util.collectWhileStarted
import com.subei.ros2grindmaster.widget.util.invisibleIf
import com.subei.ros2grindmaster.widget.util.slideDown
import com.subei.ros2grindmaster.widget.util.slideUp
import com.subei.ros2grindmaster.widget.util.visibleIf
import com.subei.ros2grindmaster.contract.FragmentCallback
import com.subei.ros2grindmaster.ui.fragment.AutoFragment
import com.subei.ros2grindmaster.ui.fragment.CameraFragment
import com.subei.ros2grindmaster.ui.fragment.ControlFragment
import com.subei.ros2grindmaster.ui.fragment.DeviceFragment
import com.subei.ros2grindmaster.ui.fragment.MapManagerFragment
import com.subei.ros2grindmaster.ui.fragment.RecordFragment
import com.subei.ros2grindmaster.ui.fragment.SystemFragment
import com.subei.ros2grindmaster.ui.viewmodel.MainUiEvent
import com.subei.ros2grindmaster.ui.viewmodel.MainViewModel
import com.subei.ros2grindmaster.utils.Fmt
import com.subei.ros2grindmaster.widget.manager.TokenManager
import com.subei.sbtools.common.LogUtils
import com.subei.ros2grindmaster.network.api.ApiResult

class MainActivity : BaseActivity(), FragmentCallback {

    /** 研磨机横屏 7-模块绑定（竖屏 4-tab 形态已随 APP_MODE_GRINDER_LANDSCAPE 常量化而移除） */
    private var bindingLandscape: ActivityMainGrinderBinding? = null

    private lateinit var prefs: SharedPreferences
    private lateinit var viewModel: MainViewModel

    override val apiClient: ApiClient? get() = RobotManager.apiClient
    override val logAdapter: RobotLogAdapter = RobotLogAdapter()


    override fun onNavigationMapNameChanged(mapName: String) {
        LogUtils.d(TAG, "onNavigationMapNameChanged: mapName=$mapName, curManagerMap=${RobotManager.currentMapName.value}")
        if (mapName == RobotManager.currentMapName.value) return
        // 已结束/销毁时不再创建 loading：对非运行中的 Activity show() 会抛 BadTokenException
        if (isFinishing || isDestroyed) return
        val loading = createLoadingDialog(this, "切换地图中...")
        loading.show()
        lifecycleScope.launch {
            try {
                RobotManager.switchMap(mapName)
                if (isFinishing || isDestroyed) return@launch
                loading.showResult("切换成功")
            } catch (e: Exception) {
                if (isFinishing || isDestroyed) return@launch
                loading.dismissWithMinDuration()
                showErrorDialog("切换地图失败", e.message ?: "未知错误")
            }
        }
    }

    private val fragments = mutableMapOf<Int, Fragment>()
    private var currentNavItemId: Int = R.id.navigation_device
    private val notificationPermissionLauncher = registerForActivityResult(
        ActivityResultContracts.RequestPermission()
    ) {}

    /** 错误回复对话框是否正在显示 */
    private var isReplyErrorDialogShowing = false

    /** 是否正在首次连接过程中 */
    private var isFirstConnecting = false

    /** 是否已启动后台数据预加载（仅一次） */
    private var dataPreloadStarted = false

    /** 本次启动是否已就"当前有作业中"提示过（避免连上后每拍 WS 推送都弹） */
    private var jobInProgressPrompted = false

    companion object {
        private const val TAG = "MainActivity"
        private const val KEY_NOTIFICATION_PERMISSION_ASKED = "notification_permission_asked"
        /**
         * 侧边栏 7 模块（看板 → 遥控 → 自动 → 地图 → 状态 → 监控 → 设置）。
         * Pair<逻辑导航 id, 侧边栏导航项 View id>；
         * 模块标题由导航项自身的 `app:sni_text` 显示，选中态由 [updateSidebarStyles] 表达，
         * 因此这里不需要再保存标题资源。
         */
        private val GRINDER_SIDEBAR_ITEMS: List<Pair<Int, Int>> = listOf(
            R.id.navigation_device          to R.id.nav_device,
            R.id.navigation_grinder_control to R.id.nav_control,
            R.id.navigation_grinder_task    to R.id.nav_task,
            R.id.navigation_grinder_map     to R.id.nav_map,
            R.id.navigation_record          to R.id.nav_record,
            R.id.navigation_camera          to R.id.nav_camera,
            R.id.navigation_system          to R.id.nav_system,
        )
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        // APP_MODE_GRINDER_LANDSCAPE 为编译期常量 true，只保留横屏形态
        val b = ActivityMainGrinderBinding.inflate(layoutInflater)
        bindingLandscape = b
        setContentView(b.root)

        viewModel = ViewModelProvider(this)[MainViewModel::class.java]

        prefs = getSharedPreferences(Config.PREFS_NAME, Context.MODE_PRIVATE)

        // 热点连接时登录页刻意不把 192.168.90.1 写回偏好（避免覆盖用户保存的地址），
        // 只读偏好可能拿到空地址，构建 Retrofit baseUrl 会抛 IllegalArgumentException 致启动崩溃。
        // 登录时已把实际地址配置进 RobotManager，优先取它，偏好仅作兜底。
        val host = RobotManager.host.ifEmpty { TokenManager.getHost() }
        val port = if (RobotManager.host.isNotEmpty()) RobotManager.port else TokenManager.getPort()

        RobotManager.configure(host, port)
        updateConnectionStatus(RobotManager.isConnected)
        updateHostDisplay(host, port)

        logAdapter.addLog("🚀 应用启动，目标: $host:$port", "info")

        // ── 通过 ViewModel 处理实时数据（弹窗、Tab 切换等 Activity 层级逻辑） ──
        // 同一条实时流原先在 Activity 里订阅了两次（processRealtimeData 与
        // maybePromptJobInProgress），合并为一次收集，避免每拍 WS 推送重复回调。
        viewModel.realtimeData.collectWhileStarted(this) { data ->
            if (data != null) {
                viewModel.processRealtimeData(data)
            }
            // 重连后回读当前作业：平板重开 App 连上机器人时，若机器人已在作业中，
            // 弹一次「当前有作业进行中，是否进入自动界面」提示（本次启动只弹一次）。
            maybePromptJobInProgress(data)
        }

        // ── 订阅 ViewModel 的 UI 事件（弹窗） ──
        viewModel.uiEvent.collectWhileStarted(this) { event ->
            handleUiEvent(event)
        }

        // ── 订阅 ViewModel 的 Tab 导航事件（自动切换到导航页） ──
        viewModel.navigateToTab.collectWhileStarted(this) { navId ->
            if (navId != null && currentNavItemId != navId) {
                selectTab(navId)
                viewModel.consumeNavigateTab()
            }
        }

        // 订阅连接状态
        RobotManager.connectionState.collectWhileStarted(this) { connected ->
            updateConnectionStatus(connected)
            if (connected) {
                RobotConnectFailDialog.dismiss()
                viewModel.resetDetectionState()
                // 连接成功后后台预加载数据（登录页不再等待数据加载完成）
                startDataPreloadIfNeeded()
                if (isFirstConnecting) {
                    RobotConnectLoadingDialog.updateStatus("连接成功，加载地图中...")
                }
            }
        }

        RobotManager.dataLoaded.collectWhileStarted(this) { loaded ->
            if (loaded && isFirstConnecting) {
                isFirstConnecting = false
                RobotConnectLoadingDialog.dismiss()
            }
        }

        // 重连后回读当前作业信息：已在上面同一条 realtimeData 收集中处理（maybePromptJobInProgress），
        // 此处不再重复订阅，避免同一拍推送触发两次回调。

        RobotManager.replyError.collectWhileStarted(this) { errorMsg ->
            if (isFinishing || isDestroyed) return@collectWhileStarted
            showReplyErrorDialog(errorMsg)
        }

        RobotManager.connectionError.collectWhileStarted(this) { msg ->
            if (isFinishing || isDestroyed) return@collectWhileStarted
            isFirstConnecting = false
            val formattedMsg = formatErrorMessage(msg)
            RobotConnectLoadingDialog.showError(formattedMsg,
                onRetry = {
                    isFirstConnecting = true
                    RobotManager.connect()
                },
                onSwitchRobot = {
                    startActivity(Intent(this@MainActivity, MyLoginActivity::class.java))
                    finish()
                }
            )
        }

        if (TokenManager.getToken().isNullOrEmpty()) {
            startActivity(Intent(this, MyLoginActivity::class.java))
            finish()
            return
        }

        if (savedInstanceState == null) {
            initFragments()
        } else {
            restoreFragments()
        }

        setupSidebarNavigation()
        // 顶栏状态徽章等入口带过来的目标 Tab（新建实例时 onNewIntent 不会走，这里消费）
        intent.getIntExtra("jump_grinder_nav", 0).takeIf { it != 0 }?.let { navId ->
            selectTab(navId)
            intent.removeExtra("jump_grinder_nav")
        }

        // 登录成功后在主页显示 Toast 提示
        if (intent.getBooleanExtra("logged_in", false)) {
            intent.removeExtra("logged_in")
            CommonToast.show(this, "✅ 登录成功")
        }

        bindingLandscape?.root?.post { requestNotificationPermissionIfNeeded() }
    }

    /** Android 13+ 的更新下载通知需要运行时授权；只询问一次，拒绝后不反复打扰。 */
    private fun requestNotificationPermissionIfNeeded() {
        if (Build.VERSION.SDK_INT < Build.VERSION_CODES.TIRAMISU) return
        if (ContextCompat.checkSelfPermission(this, Manifest.permission.POST_NOTIFICATIONS) ==
            PackageManager.PERMISSION_GRANTED
        ) return
        if (prefs.getBoolean(KEY_NOTIFICATION_PERMISSION_ASKED, false)) return
        prefs.edit().putBoolean(KEY_NOTIFICATION_PERMISSION_ASKED, true).apply()
        notificationPermissionLauncher.launch(Manifest.permission.POST_NOTIFICATIONS)
    }

    /** 连接成功后后台预加载数据（地图列表/版本/栅格等），不阻塞进入主页 */
    private fun startDataPreloadIfNeeded() {
        if (dataPreloadStarted) return
        dataPreloadStarted = true
        lifecycleScope.launch {
            // 登录页已等待数据加载完成（dataLoaded=true）时跳过，避免重复请求所有接口
            if (!RobotManager.dataLoaded.value) {
                RobotManager.preloadAllData()
            }
        }
    }

    /**
     * 平板重开 App 连上机器人时的「当前有作业进行中」提示。
     *
     * 为什么需要：连接建立后自动页/地图页可能都是隐藏的，用户看到的是看板页，
     * 机器人却已经带着一份作业在跑；不主动提示的话，用户不知道当前有作业，
     * 也不会切到自动界面去查看作业路径与进度。
     *
     * 判定口径与自动页 [AutoFragment] 的 `inJob` 一致：robot_mode=job（begin_job 置位，
     * 覆盖 running 与 paused）或 job_state=running/paused。首帧全量到达前（robot_mode 与
     * job_state 都为空）不下结论，等下一拍；确认非作业态则给本次启动打上"已处理"标记，
     * 避免用户之后手动开始作业时又被这条重连提示打断。
     *
     * 本次启动只弹一次（[jobInProgressPrompted]）；数据加载弹框 / 本框自身已显示时不叠加，
     * 由后续 WS 推送（作业中约 2Hz）触发重试。
     */
    private fun maybePromptJobInProgress(data: RealtimeData?) {
        if (isFinishing || isDestroyed) return
        if (data == null) return
        val mode = data.robotMode
        val js = data.jobState
        // 快照未到：robot_mode 与 job_state 都为空，此时不下结论
        if (mode == null && js == null) return
        val inJob = mode == "job" || js == "running" || js == "paused"
        if (!inJob) {
            // 作业已结束（本机/其它端结束、车机停机）：收起过期的「作业进行中」提示
            if (JobInProgressDialog.isShowing) JobInProgressDialog.dismiss()
            // 连上后确认不在作业中：本次启动不再就此事打扰
            jobInProgressPrompted = true
            return
        }
        if (jobInProgressPrompted) return
        // 已在自动页 / 首次连接的数据加载弹框还挂着：不叠加弹出，等下一拍
        if (currentNavItemId == R.id.navigation_grinder_task) {
            jobInProgressPrompted = true
            return
        }
        if (RobotConnectLoadingDialog.isShowing || JobInProgressDialog.isShowing) return
        val statusText = if (js == "paused") "已暂停" else "作业中"
        val shown = JobInProgressDialog.show(
            this,
            statusText = statusText,
            progressText = data.segmentProgress,
            onEnterAuto = { switchToModule(R.id.navigation_grinder_task) },
        )
        // 弹出失败（如被别的弹框占用）时保持未提示，下一拍再试
        if (shown) jobInProgressPrompted = true
    }

    /** 统一处理 ViewModel 发出的 UI 事件 */
    private fun handleUiEvent(event: MainUiEvent) {
        when (event) {
            is MainUiEvent.ShowReplyError -> {
                showReplyErrorDialog(event.message)
            }
            is MainUiEvent.NavigateToNavigation -> {
                // 地图数据变化时自动跳到侧边栏「地图」模块
                selectTab(R.id.navigation_grinder_map)
            }
        }
    }

    private fun updateConnectionStatus(connected: Boolean) {
        logAdapter.addLog(
            if (connected) "🔗 WebSocket 已连接" else "🔌 WebSocket 已断开",
            if (connected) "connect" else "disconnect"
        )
        // 全局连接状态横幅：断连时顶部出现红色 ERROR 横幅
        val banner = bindingLandscape?.bannerConnection ?: return
        if (connected) {
            banner.slideUp()
        } else {
            banner.setType(com.subei.ros2grindmaster.widget.common.SbInfoBannerView.Type.ERROR)
            banner.setTitle("机器人连接已断开")
            banner.setSubtitle("部分功能（远程控制、状态监控）不可用")
            banner.setAction("重连") { RobotManager.connect() }
            banner.slideDown()
        }
    }

    private fun updateHostDisplay(host: String, port: Int) {
        // 主机信息已由 RobotManager 的 connectionState 等 StateFlow 管理
    }

    private fun initFragments() {
        // 首屏只创建当前模块。其余页面在首次进入时再 inflate，避免启动阶段一次性创建
        // 六个常驻页面（近千个 View）以及它们的地图/图表/实时订阅。
        val defaultFragment = createFragment(currentNavItemId) ?: return
        fragments[currentNavItemId] = defaultFragment
        supportFragmentManager.beginTransaction()
            .setReorderingAllowed(true)
            .add(R.id.main_fragment_container, defaultFragment, defaultFragment.javaClass.simpleName)
            .setMaxLifecycle(defaultFragment, Lifecycle.State.RESUMED)
            .commitNow()
    }

    private fun restoreFragments() {
        val fm = supportFragmentManager
        fragments.clear()
        for (navId in GRINDER_SIDEBAR_ITEMS.map { it.first }) {
            val fragment = createFragment(navId) ?: continue
            fm.findFragmentByTag(fragment.javaClass.simpleName)?.let { fragments[navId] = it }
        }
        currentNavItemId = prefs.getInt(Config.KEY_CURRENT_GRINDER_TAB, R.id.navigation_device)
            .takeIf { navId -> GRINDER_SIDEBAR_ITEMS.any { it.first == navId } }
            ?: R.id.navigation_device
        val target = fragments[currentNavItemId]
            ?: createFragment(currentNavItemId)?.also { fragments[currentNavItemId] = it }
            ?: return
        val transaction = fm.beginTransaction().setReorderingAllowed(true)
        if (!target.isAdded) {
            transaction.add(R.id.main_fragment_container, target, target.javaClass.simpleName)
        }
        for ((_, fragment) in fragments) {
            if (fragment === target) continue
            transaction.hide(fragment)
            transaction.setMaxLifecycle(fragment, Lifecycle.State.STARTED)
        }
        transaction.show(target)
        transaction.setMaxLifecycle(target, Lifecycle.State.RESUMED)
        transaction.commitNow()
    }

    /** 研磨机横屏侧边栏：点击 + 初始态样式刷新 */
    private fun setupSidebarNavigation() {
        val b = bindingLandscape ?: return
        // 应用名（include_sidebar 内）
        b.root.findViewById<TextView>(R.id.sidebar_app_name)?.text = getString(R.string.app_name)
        // 主界面使用全局信息条，不显示页面标题
        b.root.findViewById<View>(R.id.tvTopBarTitle)?.visibility = View.GONE
        b.root.findViewById<View>(R.id.global_info_bar)?.visibility = View.VISIBLE
        // 主界面不需要返回按钮
        b.root.findViewById<View>(R.id.btnBack)?.visibility = View.GONE

        for ((navId, itemId) in GRINDER_SIDEBAR_ITEMS) {
            // 导航项已组件化为 SbSidebarNavItem，XML 里默认可见，无需在此 VISIBLE
            val itemView = b.root.findViewById<SbSidebarNavItem>(itemId)
                ?: continue
            itemView.setOnClickListener {
                selectTab(navId)
            }
        }
        updateSidebarStyles(currentNavItemId)
        bindSidebarChassisStatus()
        bindSidebarRobotType()

        // 侧栏可隐藏；顶栏菜单常驻并提供恢复入口。通用设置页保存偏好后，
        // onResume 会重新应用，保证两个入口看到的是同一状态。
        b.root.findViewById<View>(R.id.btnSidebarToggle)?.setOnClickListener {
            setSidebarVisible(!SidebarVisibilityPref.isVisible(this))
        }
        applySavedSidebarVisibility()
    }

    /** 通用设置返回主界面或 App 启动时，按本地偏好恢复侧栏显示状态。 */
    private fun applySavedSidebarVisibility() {
        updateSidebarVisibility(SidebarVisibilityPref.isVisible(this))
    }

    /** 切换侧栏并持久化，供顶栏按钮与后续页面入口统一调用。 */
    fun setSidebarVisible(visible: Boolean) {
        SidebarVisibilityPref.setVisible(this, visible)
        updateSidebarVisibility(visible)
    }

    private fun updateSidebarVisibility(visible: Boolean) {
        bindingLandscape?.root
            ?.findViewById<View>(R.id.sidebar_root)
            ?.visibility = if (visible) View.VISIBLE else View.GONE
    }

    /** 侧边栏底部底盘状态：速度 / 角度 / 坐标，随实时数据全局刷新 */
    private fun bindSidebarChassisStatus() {
        val root = bindingLandscape?.root ?: return
        val rowSpeed = root.findViewById<SbSidebarStatRow>(R.id.sidebar_speed) ?: return
        val rowAngle = root.findViewById<SbSidebarStatRow>(R.id.sidebar_angle) ?: return
        val rowPosX = root.findViewById<SbSidebarStatRow>(R.id.sidebar_pos_x) ?: return
        val rowPosY = root.findViewById<SbSidebarStatRow>(R.id.sidebar_pos_y) ?: return
        val empty = getString(R.string.value_placeholder)

        RobotState.stateFlow.collectLatestWhileStarted(this) { snap ->
            val data = RobotState.latestData
            if (!snap.connected || data == null) {
                rowSpeed.setValue(empty)
                rowAngle.setValue(empty)
                rowPosX.setValue(empty)
                rowPosY.setValue(empty)
                return@collectLatestWhileStarted
            }
            // 底盘速度 / 航向取自里程计实测，坐标取自地图定位（与遥控页底盘信息一致）
            rowSpeed.setValue(Fmt.vel2(data.odom?.linearActual))
            rowAngle.setValue(Fmt.degree(data.odom?.yawDeg))
            rowPosX.setValue(Fmt.dist2(data.mapPose?.x))
            rowPosY.setValue(Fmt.dist2(data.mapPose?.y))
        }
    }

    /** 侧边栏底部机型：取 /api/v1/robot/info 的 robot_type（车机侧可远程配置，随刷新更新） */
    private fun bindSidebarRobotType() {
        val root = bindingLandscape?.root ?: return
        val row = root.findViewById<SbSidebarStatRow>(R.id.sidebar_robot_type_row) ?: return

        RobotManager.robotInfo.collectWhileStarted(this) { info ->
            row.setValue(
                Fmt.robotType(info?.robotType).ifEmpty { getString(R.string.value_placeholder) }
            )
        }
    }

    private fun selectTab(navId: Int) {
        val target = fragments[navId] ?: createFragment(navId)?.also { fragments[navId] = it } ?: return
        // 已在该页并且确实可见 → 无需切换。
        // 这里用 Fragment 的真实可见性兜底，不能只比 currentNavItemId：一旦出现
        // "记录值与实际显示的页不一致"，只比记录会把用户挡在门外（点了没反应）。
        if (navId == currentNavItemId && target.isVisible) return
        // 建图中不允许切到其它页面：先结束建图才能离开建图界面（点顶栏「建图」徽章可回建图页）
        if (RobotManager.isMappingActive) {
            CommonToast.show(this, "建图中，请先结束建图")
            return
        }
        performTabSwitch(navId)
    }

    /** 供看板快捷入口调用：切换到横屏侧边栏模块 */
    fun switchToModule(navId: Int) {
        selectTab(navId)
    }

    private fun performTabSwitch(navId: Int) {
        val toShow = fragments[navId] ?: createFragment(navId)?.also { fragments[navId] = it } ?: return
        val transaction = supportFragmentManager.beginTransaction()

        // ── 关键 1：开启 reorder（让 setMaxLifecycle 生效，状态保存优化）──
        transaction.setReorderingAllowed(true)
        if (!toShow.isAdded) {
            transaction.add(R.id.main_fragment_container, toShow, toShow.javaClass.simpleName)
        }

        // 不使用切换动画：退出动画会让隐藏页停在 alpha=0 的过渡态，visibility 必须等动画
        // 回调结束才置 GONE；回调一旦不执行，页面就停在"看不见但仍 VISIBLE"的状态，
        // 触摸照常分发，表现为点击穿透到已经切走的页面。无动画则 hide() 立即生效。

        // ── 关键 2：除目标页外全部 hide + 暂停到 STARTED ──
        // 必须遍历全部而不能只 hide「currentNavItemId 那一页」：一旦记录值和实际显示的页不一致，
        // 漏掉的页会透明地压在目标页之上——看不见却仍能接收触摸（例如在自动页点到遥控页的急停）。
        for ((_, fragment) in fragments) {
            if (fragment === toShow) continue
            transaction.hide(fragment)
            transaction.setMaxLifecycle(fragment, Lifecycle.State.STARTED)
        }

        // ── 关键 3：显示目标页并恢复 RESUMED ──
        transaction.show(toShow)
        transaction.setMaxLifecycle(toShow, Lifecycle.State.RESUMED)

        // 同步提交（commitNow）：
        // 1) 事务当场执行，切页结果立即确定，不会出现多次 commit 排队导致的状态错乱；
        // 2) 失败时（Activity 已保存状态 / FragmentManager 正在执行其它事务）直接抛错，
        //    被下面兜住并且【不更新 currentNavItemId】。否则会出现"页面没切、记录却已改"
        //    的卡死：后续点击全被 selectTab 判成"已在该页"，表现为怎么点都切不过去。
        try {
            transaction.commitNow()
        } catch (e: Exception) {
            LogUtils.e(TAG, "Tab 切换失败 navId=$navId: ${e.message}")
            return
        }

        currentNavItemId = navId
        updateSidebarStyles(navId)

        // 切换过渡：对容器做淡入，旧页已被 hide（GONE）不会触摸穿透，仅新页可见区渐显。
        // 注意：不能用 FragmentTransaction.setCustomAnimations，单一 fragment 退出动画会让隐藏页
        // 停在 alpha=0 过渡态且 visibility 未立即置 GONE，造成点击穿透到已切走的页面。
        findViewById<View>(R.id.main_fragment_container)?.apply {
            clearAnimation()
            alpha = 0f
            animate().alpha(1f).setDuration(160L)
                .withEndAction { alpha = 1f }
                .start()
        }
    }

    /**
     * 刷新侧边栏选中态。
     *
     * 原先子 View 的 id 靠 `getIdentifier("${itemId}_indicator")` 反射拼名去取，
     * 每次切页都要做 3 次字符串查表；组件化后由 [SbSidebarNavItem.applySelectedState]
     * 内部直接持有引用，既省掉反射也杜绝拼名出错。
     */
    private fun updateSidebarStyles(selectedId: Int) {
        val root = bindingLandscape?.root ?: return
        val colors = ThemeManager.currentColors
        for ((navId, itemId) in GRINDER_SIDEBAR_ITEMS) {
            val itemView = root.findViewById<SbSidebarNavItem>(itemId) ?: continue
            itemView.applySelectedState(navId == selectedId, colors)
        }
    }

    private fun createFragment(navId: Int): Fragment? = when (navId) {
        R.id.navigation_device -> DeviceFragment()
        R.id.navigation_grinder_task -> AutoFragment()
        R.id.navigation_grinder_control -> ControlFragment()
        R.id.navigation_grinder_map -> MapManagerFragment()
        R.id.navigation_record -> RecordFragment()
        R.id.navigation_camera -> CameraFragment()
        R.id.navigation_system -> SystemFragment()
        else -> null
    }

    override fun onResume() {
        super.onResume()
        applySavedSidebarVisibility()

        if (!RobotManager.isConnected) {
            logAdapter.addLog("🔄 尝试连接 WebSocket...", "info")
            isFirstConnecting = true
            RobotManager.resetDataLoaded()
            val host = TokenManager.getHost()
            val port = TokenManager.getPort()
            RobotConnectLoadingDialog.show(this, host, port)
            RobotConnectLoadingDialog.updateStatus("正在连接...")
            // 登录页可能已发起连接，避免重复建连打断进行中的握手
            if (!RobotManager.isConnecting) {
                RobotManager.connect()
            }
        }
    }

    override fun onPause() {
        super.onPause()
        prefs.edit().putInt(Config.KEY_CURRENT_GRINDER_TAB, currentNavItemId).apply()
    }

    override fun onNewIntent(intent: Intent?) {
        super.onNewIntent(intent)
        intent?.getIntExtra("jump_grinder_nav", 0)?.takeIf { it != 0 }?.let { navId ->
            selectTab(navId)
        }
    }

    /** 格式化错误信息 */
    private fun formatErrorMessage(raw: String?): String {
        if (raw.isNullOrEmpty()) {
            return "无法连接到机器人"
        }
        val msg = raw.trim()
        return when {
            msg.contains("Failed to connect") -> "连接失败，请检查网络"
            msg.contains("Connection refused") -> "机器人服务未启动，请检查机器人状态"
            msg.contains("timed out") -> "连接超时，请检查网络或重试"
            msg.contains("reset") || msg.contains("broken pipe") -> "连接已断开，请检查网络"
            msg.contains("UnknownHostException") -> "无法解析机器人地址，请检查网络"
            msg.length > 50 -> msg.substring(0, 50) + "..."
            else -> msg
        }
    }

    private fun showReplyErrorDialog(message: String) {
        if (isReplyErrorDialogShowing) return
        isReplyErrorDialogShowing = true
        showErrorDialog("操作失败", message, onDismiss = { isReplyErrorDialogShowing = false })
    }

    override fun onDestroy() {
        super.onDestroy()
        RobotManager.disconnect()
    }
}
