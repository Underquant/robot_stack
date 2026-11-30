package com.subei.ros2grindmaster.ui.activity

import com.subei.ros2grindmaster.widget.dialog.SbConfirmDialog
import com.subei.ros2grindmaster.widget.dialog.MappingGuideDialog
import android.animation.ObjectAnimator
import android.animation.PropertyValuesHolder
import android.content.Context
import android.os.Bundle
import android.view.View
import android.view.animation.DecelerateInterpolator
import android.widget.ImageView
import android.widget.TextView
import com.subei.ros2grindmaster.widget.dialog.common.CommonToast
import androidx.lifecycle.lifecycleScope
import com.google.android.material.button.MaterialButton
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseActivity
import com.subei.ros2grindmaster.config.Config
import com.subei.ros2grindmaster.data.model.*
import com.subei.ros2grindmaster.network.api.ApiResult
import com.subei.ros2grindmaster.widget.custom.JoystickPanelView
import com.subei.ros2grindmaster.widget.sbMapCommon.engine.sbMapCanvas.container.SbMapCanvasSlamContainer
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapMode
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.manager.mapThemeColors
import com.subei.ros2grindmaster.widget.util.collectWhileStarted
import com.subei.ros2grindmaster.widget.util.displayPose
import com.subei.ros2grindmaster.widget.util.dp
import com.subei.ros2grindmaster.widget.util.playEntryAnimation
import com.subei.ros2grindmaster.utils.Fmt
import com.subei.ros2grindmaster.utils.MapDiffApplier
import com.subei.ros2grindmaster.widget.dialog.createLoadingDialog
import com.subei.ros2grindmaster.widget.dialog.showResult
import kotlinx.coroutines.delay
import kotlinx.coroutines.launch
import com.subei.sbtools.common.DateUtils
import com.subei.sbtools.common.LogUtils

class MapManageSlamActivity : BaseActivity() {

    private lateinit var btnStartMapping: MaterialButton
    private lateinit var btnCancelMapping: MaterialButton
    private lateinit var btnStopMapping: MaterialButton
    private lateinit var mapView: SbMapCanvasSlamContainer
    private lateinit var mapOverlay: View
    private lateinit var emptyStateContainer: View
    private lateinit var ivEmptyStateIcon: ImageView
    private lateinit var mapOverlayText: TextView
    private lateinit var mapUpdateTime: TextView
    private lateinit var joystickPanel: JoystickPanelView
    private lateinit var joystickCard: com.google.android.material.card.MaterialCardView
    private lateinit var btnJoystickClose: View
    private lateinit var btnJoystickToggle: View
    private lateinit var btnMapRefresh: MaterialButton
    private lateinit var slamMapCard: com.google.android.material.card.MaterialCardView
    private lateinit var updateTimeCard: com.google.android.material.card.MaterialCardView
    private lateinit var themeListener: () -> Unit
    // 2D/跟随按钮已内置到 SbMapCanvas3dView 工具条

    // ── 建图状态指示器 ──
    private lateinit var mappingStatusIndicator: View
    private lateinit var mappingStatusDot: View

    // ── 机器人实时坐标/偏角显示 ──
    private lateinit var slamPosePanel: View
    private lateinit var tvSlamPoseX: TextView
    private lateinit var tvSlamPoseY: TextView
    private lateinit var tvSlamPoseYaw: TextView
    private lateinit var tvSlamArea: TextView

    private var isMapping = false
    private var hasRealRobotPos = false
    private var hasLoadedMapOnce = false

    /** 连续被判定位姿跳变的帧数：用于兜底放行真实重定位 */
    private var poseJumpRejects = 0

    private companion object {
        /** 单帧允许的最大位移(m)，超过即视为 Fast-LIO 位姿跳变帧 */
        const val MAX_POSE_JUMP_M = 3.0

        /** 连续跳变帧达到该次数后，视为真实重定位，放行并清空旧轨迹 */
        const val POSE_JUMP_MAX_REJECTS = 5
    }

    /**
     * 本次进入建图页后相机是否已自动适应过取景。
     *
     * 建图中 /map 每 0.5s 都在变化，若每笔增量都 `resetZoom()`（按包围盒重适应全图）+
     * `recenterOnRobot()`（500ms 动画居中机器人），两个动画目标不同、同时改 camera.target/dist，
     * 会互相拉扯 → 机器人图标在屏幕上表现为"乱跳"。故只在首笔地图到达时自动适应一次，
     * 之后不再自动动相机（用户可用内置缩放工具栏手动缩放/居中）。
     */
    private var hasAutoFittedCamera = false

    /**
     * full 帧触发的 HTTP 全量拉取状态（500ms 节流 + 在途去重）。
     * 建图中栅格扩界（simple_mapper 点云出界扩 w/h 并移 origin）可能连续多帧触发
     * full/错位增量，不去重会把 MB 级全量请求瞬间打出去若干个。
     */
    private var lastFullFetchMs = 0L
    private var fullFetchInFlight = false

    /** 全量/增量去重 + 下发（见 [MapDiffApplier]）。mapView 在 onCreate 中初始化，回调在调用时才解引用。 */
    private val mapDiffApplier = MapDiffApplier(
        applyFull = { bytes, w, h, ox, oy, res, onApplied ->
            mapView.applyFullDiff(bytes, w, h, ox, oy, res, onApplied = onApplied)
        },
        applyIncremental = { changed -> mapView.applyMapDiff(changed) },
    )

    private var emptyStatePulseAnimator: ObjectAnimator? = null
    private var mappingDotPulseAnimator: ObjectAnimator? = null

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_map_manage_slam)

        setupTopBar("建图", onBack = { confirmExit() })

        slamMapCard = findViewById(R.id.slamMapCard)
        val radiusPx = dp(12)
        slamMapCard.outlineProvider = object : android.view.ViewOutlineProvider() {
            override fun getOutline(view: View, outline: android.graphics.Outline) {
                outline.setRoundRect(0, 0, view.width, view.height, radiusPx.toFloat())
            }
        }
        slamMapCard.clipToOutline = true

        btnStartMapping = findViewById(R.id.btnStartMapping)
        btnCancelMapping = findViewById(R.id.btnCancelMapping)
        btnStopMapping = findViewById(R.id.btnStopMapping)
        mapView = findViewById<SbMapCanvasSlamContainer>(R.id.mapView)
        // SbMapCanvas3dView 自身也做圆角裁剪，防止 Canvas 绘制超出卡片圆角
        mapView.cornerRadius = dp(12f)
        mapView.mode = SbMapMode.SLAM
        mapView.showZoomToolbar = false
        // 统一地图配色（随主题深浅，与「地图」页一致）：浅色障碍黑/深色障碍亮白，建图墙始终可见
        mapView.themeColors = mapThemeColors()
        themeListener = { mapView.themeColors = mapThemeColors() }
        ThemeManager.addChangeListener(themeListener)

        RobotManager.realtimeData.collectWhileStarted(this) { data ->
            if (data != null) {
                dispatchRealtimeData(data)
            }
        }
        // WS 断线重连（含后端重启）后 seq 可能从头计数：清掉去重指纹，
        // 避免新会话的首帧撞上旧 seq 被误判为"已应用"而跳过
        RobotManager.connectionState.collectWhileStarted(this) { connected ->
            if (connected) mapDiffApplier.reset()
        }
        mapOverlay = findViewById(R.id.mapOverlay)
        emptyStateContainer = findViewById(R.id.emptyStateContainer)
        ivEmptyStateIcon = findViewById(R.id.ivEmptyStateIcon)
        mapOverlayText = findViewById(R.id.mapOverlayText)
        mapUpdateTime = findViewById(R.id.mapUpdateTime)
        joystickPanel = findViewById(R.id.joystickPanel)
        joystickCard = findViewById(R.id.joystickCard)
        btnJoystickClose = findViewById(R.id.btnJoystickClose)
        btnJoystickToggle = findViewById(R.id.btnJoystickToggle)
        btnMapRefresh = findViewById(R.id.btnRefresh)
        updateTimeCard = findViewById(R.id.updateTimeCard)
        mappingStatusIndicator = findViewById(R.id.mappingStatusIndicator)
        mappingStatusDot = findViewById(R.id.mappingStatusDot)
        slamPosePanel = findViewById(R.id.slamPosePanel)
        tvSlamPoseX = findViewById(R.id.tvSlamPoseX)
        tvSlamPoseY = findViewById(R.id.tvSlamPoseY)
        tvSlamPoseYaw = findViewById(R.id.tvSlamPoseYaw)
        tvSlamArea = findViewById(R.id.tvSlamArea)
        btnMapRefresh.visibility = View.VISIBLE

        setupJoystick()
        setupButtons()
        setupManualRefresh()

        playEntryAnimation()

        // 进入建图页即弹「建图指引」（勾过「不再提示」则跳过），与是否开始建图无关
        showMappingGuideOnEnter()
    }

    override fun onResume() {
        super.onResume()
        if (!RobotManager.isConnected) {
            RobotManager.connect()
        }
        // 不主动获取建图状态，等待 WS 推送
        // 重置标志位，重新进入页面时需要重新加载地图
        hasLoadedMapOnce = false
        hasAutoFittedCamera = false
        mapView.onResume()
    }

    override fun onPause() {
        super.onPause()
        mapView.onPause()
    }

    private fun dispatchRealtimeData(data: RealtimeData) {
        processRobotData(data)
        processMapData(data)
        updateMappingProgress(data.mappingProgress)
    }

    /** 处理机器人数据（需要实时更新） */
    private fun processRobotData(data: RealtimeData) {
        updateMapStatus(data)
        // 统一取位姿口径（displayPose：优先 mapPose.available，否则回落 odom），
        // 与其余地图页一致，避免在建图/定位参考系之间来回切换导致图标整体跳变。
        val pose = data.displayPose() ?: return
        updateRobotPosition(pose.x, pose.y, pose.yaw)
        updatePoseLabel(pose.x, pose.y, pose.yaw)
    }

    /** 处理建图数据（只从 WS 接收地图增量，不调 HTTP） */
    private fun processMapData(data: RealtimeData) {
        // WS 只推送 map_diff（增量/全量），不推送 gridmap
        updateMapDiff(data.mapDiff)
    }

    private fun setupJoystick() {
        joystickPanel.setSpeeds(Config.SlamSpeed.LINEAR, Config.SlamSpeed.ANGULAR)
        joystickPanel.onMove = { x, y, az -> RobotManager.sendMove(x, y, az) }
        joystickPanel.onStop = { RobotManager.sendStop() }
        joystickPanel.joystickEnabled = false
        // 面板上的急停：与手动控制页共用 RobotManager.emergencyStop 口径
        joystickPanel.onEmergencyStop = {
            lifecycleScope.launch {
                RobotManager.emergencyStop()
                CommonToast.show(this@MapManageSlamActivity, "急停已触发")
            }
        }
        // 默认收起为右下角图标：点图标展开摇杆，点卡片右上角 ✕ 收起
        // （✕ 不在面板内，而是外层卡片右上角：面板里圆盘几乎占满，放里面会压在圆盘上）
        btnJoystickToggle.setOnClickListener { showJoystickPanel(true) }
        btnJoystickClose.setOnClickListener { showJoystickPanel(false) }
    }

    private fun setupButtons() {
        btnStartMapping.setOnClickListener { startMapping() }
        btnStopMapping.setOnClickListener { stopMapping() }
        btnCancelMapping.setOnClickListener { confirmCancelMapping() }
    }

    /**
     * 建图中不允许离开本页：必须先在页面内「结束建图」或「取消建图」。
     * 顶栏返回按钮与系统返回键都走这里。
     */
    private fun confirmExit() {
        if (isMapping || RobotManager.isMappingActive) {
            CommonToast.show(this, "建图中，请先结束建图")
            return
        }
        finish()
    }

    @Suppress("DEPRECATION")
    @android.annotation.SuppressLint("MissingSuperCall")
    override fun onBackPressed() {
        confirmExit()
    }

    private fun startMapping() {
        // 模式由后端自动管理：空闲时才允许建图，非空闲时后端返回明确错误提示。
        // 注意：这里不再自动 stopSlam——建图会话只允许通过「取消建图/结束建图」手动结束，
        // 开始建图前若后端仍残留会话，会由后端返回错误提示，由用户手动清理后再开始。
        btnStartMapping.isEnabled = false
        val loading = createLoadingDialog(this, "正在启动建图...")
        loading.show()
        lifecycleScope.launch {
            try {
                val result = RobotManager.apiClient?.startSlam()
                if (result is ApiResult.Success) {
                    isMapping = true
                    mapView.clearTrail()
                    updateButtonState()
                    setMapOverlayVisible(false)
                    loading.showResult("建图已启动 ✓")
                    RobotManager.apiClient?.setMode("mapping")
                } else {
                    loading.showResult("启动建图失败:\n${result?.message ?: "无响应"}")
                }
            } catch (e: Exception) {
                loading.showResult("启动建图异常:\n${e.message}")
            } finally {
                btnStartMapping.isEnabled = true
            }
        }
    }

    /**
     * 进入建图页即弹「建图指引」（与是否开始建图无关）。
     * 延迟一小段等页面入场动画铺开再弹，避免与转场抢焦点；勾过「不再提示」则跳过。
     */
    private fun showMappingGuideOnEnter() {
        if (!MappingGuideDialog.shouldShow(this)) return
        lifecycleScope.launch {
            delay(300)
            if (isFinishing || isDestroyed) return@launch
            MappingGuideDialog.show(this@MapManageSlamActivity)
        }
    }

    private fun stopMapping() {
        btnStopMapping.isEnabled = false
        val loading = createLoadingDialog(this, "正在停止并保存地图...")
        loading.show()
        lifecycleScope.launch {
            try {
                val result = RobotManager.apiClient?.stopSlam()
                if (result is ApiResult.Success) {
                    RobotManager.sendStop()
                    isMapping = false
                    updateButtonState()
                    RobotManager.apiClient?.setMode("manual")
                    // 同步等待地图后台保存完成（真实保存最长约 60s，轮询 120s 兜底）
                    val savedName = waitForMapSaved()
                    if (savedName != null) {
                        // 保存成功 → 刷新全局地图列表缓存（新地图 + 缩略图 + 尺寸）。
                        // 「地图」页列表与「自动」页的当前地图名都读这份缓存。
                        runCatching { RobotManager.loadMapList() }
                        // 再同步"当前地图"的栅格/标注/区域（两页的地图显示读它）：
                        // 目标名必须以车机 WS 上报的 selected_map 为准 —— 保存后当前地图未必是
                        // 刚保存的这张（首次建图前可能没有图，或车机仍停在原图上）。
                        // 不能用 refreshMapData()：它按本地旧的 _currentMapName 拉，名字可能是陈旧的，
                        // 且与 MainActivity 恢复后 WS 触发的加载在 fetchAllMapData 的并发去重里互相挤掉，
                        // 结果 _currentMapName 被回写成旧图名，两页都停在旧图。
                        val activeName = RobotManager.realtimeData.value?.selectedMap
                            ?.takeIf { it.isNotBlank() }
                            ?: savedName.takeIf { it.isNotBlank() }
                            ?: RobotManager.currentMapName.value
                        runCatching { RobotManager.fetchAllMapData(activeName) }
                        loading.showResult("地图已保存 ✓")
                        // 短暂展示成功提示后自动关闭建图页面
                        delay(1200)
                        if (!isFinishing && !isDestroyed) finish()
                    } else {
                        loading.showResult("地图保存失败或超时，请重试")
                    }
                } else {
                    loading.showResult("停止建图超时，请重试")
                }
            } catch (e: Exception) {
                loading.showResult("停止建图异常:\n${e.message}")
            } finally {
                btnStopMapping.isEnabled = true
            }
        }
    }

    /** 取消建图确认弹窗：结束本次建图且不保存地图 */
    private fun confirmCancelMapping() {
        SbConfirmDialog.show(
            context = this,
            title = "取消建图",
            message = "将结束本次建图且不保存地图，确定取消吗？",
            confirmText = "取消建图",
            cancelText = "继续建图",
            danger = true
        ) { cancelMapping() }
    }

    /** 取消建图：停止建图且不保存，返回待建图状态（区别于「结束建图」的保存流程） */
    private fun cancelMapping() {
        btnCancelMapping.isEnabled = false
        val loading = createLoadingDialog(this, "正在取消建图...")
        loading.show()
        lifecycleScope.launch {
            try {
                val result = RobotManager.apiClient?.stopSlam(save = false)
                if (result is ApiResult.Success) {
                    RobotManager.sendStop()
                    isMapping = false
                    updateButtonState()
                    RobotManager.apiClient?.setMode("manual")
                    loading.showResult("已取消建图（未保存）")
                    // 短暂展示结果后自动关闭建图页面（与「结束建图」保存成功后的行为一致）
                    delay(1200)
                    if (!isFinishing && !isDestroyed) finish()
                } else {
                    val errMsg = result?.message ?: "取消超时"
                    loading.showResult("取消建图失败:\n$errMsg")
                }
            } catch (e: Exception) {
                loading.showResult("取消建图异常:\n${e.message}")
            } finally {
                btnCancelMapping.isEnabled = true
            }
        }
    }

    /**
     * 同步等待地图后台保存完成。
     *
     * @return 保存成功时返回后端给出的新地图名（后端未给名字时为空串）；失败或超时返回 null。
     *   保存成功后的"当前地图"刷新要用这个名字兜底（见 [stopMapping]），不能再返回 Boolean。
     * 判定：
     * - saved=True（后端完成落盘/后处理/切图）→ 返回地图名
     * - failed=True 或超过 120s 仍未完成 → null（留在页面重试）
     * - 后端未发起保存任务（停止时已处于非建图状态）→ 视为完成 → 空串
     */
    private suspend fun waitForMapSaved(): String? {
        val deadline = System.currentTimeMillis() + 120_000L
        var idleProbe = 0
        while (System.currentTimeMillis() < deadline) {
            val status = RobotManager.apiClient?.fetchSlamSaveStatus()
            val s = (status as? ApiResult.Success)?.data
            if (s != null) {
                if (s.saving) {
                    idleProbe = 0
                } else if (s.saved) {
                    return s.mapName
                } else if (s.failed) {
                    return null
                } else {
                    // 既不在保存中也无结果：连续几次说明后端未发起保存 → 视为完成
                    idleProbe++
                    if (idleProbe >= 3) return ""
                }
            }
            delay(1500)
        }
        return null
    }

    private fun updateButtonState() {
        if (isMapping) {
            // 建图中：隐藏「开始建图」，展示「取消建图（不保存）」+「结束建图（保存）」
            btnStartMapping.visibility = View.GONE
            btnStartMapping.isEnabled = false
            btnCancelMapping.visibility = View.VISIBLE
            btnCancelMapping.isEnabled = true
            btnStopMapping.visibility = View.VISIBLE
            btnStopMapping.isEnabled = true
            setControlsVisible(true)
            showMappingIndicator()
            mapView.showRobot = true
            mapView.animateRobot = true
            // 建图中时隐藏地图区域内的遮罩和空状态
            mapOverlay.visibility = View.GONE
            emptyStateContainer.visibility = View.GONE
        } else {
            btnStartMapping.visibility = View.VISIBLE
            btnStartMapping.isEnabled = true
            btnCancelMapping.visibility = View.GONE
            btnCancelMapping.isEnabled = false
            btnStopMapping.visibility = View.GONE
            btnStopMapping.isEnabled = false
            setControlsVisible(false)
            hideMappingIndicator()
            mapView.showRobot = false
            mapView.animateRobot = false
            // 建图结束时显示地图区域内的遮罩和空状态
            mapOverlay.visibility = View.VISIBLE
            emptyStateContainer.visibility = View.VISIBLE
            mapOverlayText.text = "建图未启动"
            // 建图结束时隐藏更新时间卡片
            updateTimeCard.visibility = View.GONE
            // 建图结束时隐藏坐标/偏角 HUD
            slamPosePanel.visibility = View.GONE
        }
    }

    private fun showMappingIndicator() {
        if (mappingStatusIndicator.visibility != View.VISIBLE) {
            mappingStatusIndicator.alpha = 0f
            mappingStatusIndicator.visibility = View.VISIBLE
            mappingStatusIndicator.animate().alpha(1f).setDuration(250).start()
        }
        startMappingDotPulse()
    }

    private fun hideMappingIndicator() {
        if (mappingStatusIndicator.visibility != View.GONE) {
            mappingStatusIndicator.animate().alpha(0f).setDuration(200).withEndAction {
                mappingStatusIndicator.visibility = View.GONE
            }.start()
        }
        stopMappingDotPulse()
    }

    private fun startMappingDotPulse() {
        mappingDotPulseAnimator?.cancel()
        mappingDotPulseAnimator = ObjectAnimator.ofPropertyValuesHolder(
            mappingStatusDot,
            PropertyValuesHolder.ofFloat("alpha", 1f, 0.3f, 1f),
            PropertyValuesHolder.ofFloat("scaleX", 1f, 0.7f, 1f),
            PropertyValuesHolder.ofFloat("scaleY", 1f, 0.7f, 1f)
        ).apply {
            duration = 1500
            repeatCount = ObjectAnimator.INFINITE
            repeatMode = ObjectAnimator.RESTART
            interpolator = DecelerateInterpolator()
            start()
        }
    }

    private fun stopMappingDotPulse() {
        mappingDotPulseAnimator?.cancel()
        mappingDotPulseAnimator = null
        mappingStatusDot.alpha = 1f
        mappingStatusDot.scaleX = 1f
        mappingStatusDot.scaleY = 1f
    }

    private fun setControlsVisible(visible: Boolean) {
        if (visible) {
            // 建图中：默认只显示右下角摇杆图标，摇杆（含摇杆区右下角的急停）由用户点击图标后展开
            btnJoystickToggle.visibility = View.VISIBLE
            joystickCard.animate().cancel()
            joystickCard.visibility = View.GONE
            joystickCard.alpha = 0f
            joystickPanel.joystickEnabled = false
            if (!mapView.showZoomToolbar) {
                mapView.showZoomToolbar = true
                mapView.invalidate()
            }
            setMapOverlayVisible(false)
        } else {
            btnJoystickToggle.visibility = View.GONE
            if (joystickCard.visibility != View.GONE) {
                joystickCard.animate().alpha(0f).setDuration(200).withEndAction {
                    joystickCard.visibility = View.GONE
                    joystickPanel.joystickEnabled = false
                }.start()
            }
            if (mapView.showZoomToolbar) {
                mapView.showZoomToolbar = false
                mapView.invalidate()
            }
            setMapOverlayVisible(true)
        }
    }

    /** 摇杆面板显隐：收起时只在右下角保留一个图标 */
    private fun showJoystickPanel(show: Boolean) {
        if (show) {
            if (joystickCard.visibility == View.VISIBLE) return
            btnJoystickToggle.visibility = View.GONE
            joystickPanel.joystickEnabled = true
            joystickCard.alpha = 0f
            joystickCard.visibility = View.VISIBLE
            joystickCard.animate().alpha(1f).setDuration(250).start()
        } else {
            if (joystickCard.visibility != View.VISIBLE) return
            // 收起前确保不再持续输出速度
            RobotManager.sendStop()
            joystickCard.animate().alpha(0f).setDuration(200).withEndAction {
                joystickCard.visibility = View.GONE
                joystickPanel.joystickEnabled = false
                btnJoystickToggle.visibility = View.VISIBLE
            }.start()
        }
    }

    private fun setMapOverlayVisible(visible: Boolean) {
        if (visible) {
            if (mapOverlay.visibility != View.VISIBLE) {
                mapOverlay.visibility = View.VISIBLE
                mapOverlay.alpha = 0f
                mapOverlay.animate().alpha(0.35f).setDuration(200).start()
            }
            if (emptyStateContainer.visibility != View.VISIBLE) {
                emptyStateContainer.visibility = View.VISIBLE
                emptyStateContainer.alpha = 0f
                emptyStateContainer.animate().alpha(1f).setDuration(250).start()
                // 不启动脉冲动画，保持静态显示
            }
        } else {
            if (mapOverlay.visibility != View.GONE) {
                mapOverlay.animate().alpha(0f).setDuration(200).withEndAction {
                    mapOverlay.visibility = View.GONE
                }.start()
            }
            if (emptyStateContainer.visibility != View.GONE) {
                emptyStateContainer.animate().alpha(0f).setDuration(200).withEndAction {
                    emptyStateContainer.visibility = View.GONE
                    stopEmptyStatePulse()
                }.start()
            }
        }
    }

    private fun startEmptyStatePulse() {
        emptyStatePulseAnimator?.cancel()
        emptyStatePulseAnimator = android.animation.ObjectAnimator.ofPropertyValuesHolder(
            ivEmptyStateIcon,
            android.animation.PropertyValuesHolder.ofFloat("scaleX", 1f, 1.08f, 1f),
            android.animation.PropertyValuesHolder.ofFloat("scaleY", 1f, 1.08f, 1f)
        ).apply {
            duration = 2000
            repeatCount = android.animation.ObjectAnimator.INFINITE
            repeatMode = android.animation.ObjectAnimator.RESTART
            start()
        }
    }

    private fun stopEmptyStatePulse() {
        emptyStatePulseAnimator?.cancel()
        emptyStatePulseAnimator = null
        ivEmptyStateIcon.scaleX = 1f
        ivEmptyStateIcon.scaleY = 1f
    }

    private fun updateMapStatus(data: RealtimeData) {
        val slam = data.slam ?: return
        val wasMapping = isMapping
        isMapping = slam.isMapping
        // 同步给地图组件：建图中按栅格实时计算尺寸/面积，否则显示传入的尺寸
        mapView.isMapping = slam.isMapping
        if (wasMapping != isMapping) {
            updateButtonState()
            // 新一轮建图从干净轨迹开始；结束时也撤掉本轮历史轨迹。
            mapView.clearTrail()
            // 第一次收到建图中状态时，主动获取一次地图数据
            // 之后通过 WS 的每笔数据更新
            if (isMapping && !hasLoadedMapOnce) {
                hasLoadedMapOnce = true
                lifecycleScope.launch {
                    try {
                        loadLiveMap()
                    } catch (e: Exception) {
                        // 首次进入建图态自动拉一次地图：失败不打扰用户（后续 WS 数据还会刷新），
                        // 但必须留痕——否则地图一直空白、日志里却查不到任何原因
                        LogUtils.w("MapManageSlam", "首次加载建图地图失败: ${e.message}")
                    }
                }
            }
        }
    }

    // ── 手动刷新 ──

    private fun setupManualRefresh() {
        btnMapRefresh.setOnClickListener {
            btnMapRefresh.isEnabled = false
            val loading = createLoadingDialog(this, "正在刷新地图...")
            loading.show()
            lifecycleScope.launch {
                try {
                    loadLiveMap()
                    runOnUiThread {
                        if (isFinishing || isDestroyed) return@runOnUiThread
                        loading.showResult("地图已刷新")
                    }
                } catch (e: Exception) {
                    runOnUiThread {
                        if (isFinishing || isDestroyed) return@runOnUiThread
                        loading.showResult("刷新失败: ${e.message ?: "未知错误"}")
                    }
                } finally {
                    runOnUiThread {
                        if (isFinishing || isDestroyed) return@runOnUiThread
                        btnMapRefresh.isEnabled = true
                    }
                }
            }
        }
    }

    // ── 内置缩放工具条由 SbMapCanvas3dView 提供 (showZoomToolbar=true) ──

    // ── 地图加载（仅手动刷新时调 HTTP） ──

    /**
     * 通过 HTTP 拉取整幅地图。
     *
     * @param fitCamera 拉取成功后是否重适应相机（resetZoom/recenterOnRobot）。
     *   建图中 WS 全量帧（栅格扩界）触发的自动刷新必须传 false：视角保持在用户当前
     *   位置，否则每次扩界都重适应一次，地图看起来在"跳"。首次加载与手动刷新传 true。
     */
    private suspend fun loadLiveMap(fitCamera: Boolean = true) {
        val mapData = RobotManager.apiClient?.fetchMap()
        if (mapData is ApiResult.Success && mapData.data.available) { renderMapData(mapData.data, fitCamera); setMapOverlayVisible(false) }
    }

    private fun renderMapData(mapData: MapStatusResponse, fitCamera: Boolean = true) {
        if (mapView.width <= 0 || mapView.height <= 0) {
            mapView.post { renderMapData(mapData, fitCamera) }
            return
        }
        // 注册一次性回调：setMapData 异步解码完成后按需适应地图并居中机器人
        mapView.onMapLoadComplete = {
            mapView.onMapLoadComplete = null
            // 只有首次进入建图态 / 用户手动刷新才强制适应取景并居中一次；
            // 建图中 WS 全量帧触发的自动刷新保持当前视角（见 hasAutoFittedCamera）
            if (fitCamera) {
                hasAutoFittedCamera = true
                mapView.resetZoom()
                if (hasRealRobotPos) mapView.recenterOnRobot()
            }
            setMapUpdateTime()
        }
        // 底图整幅替换：旧增量指纹失效（否则驻留的同一包 diff 会被去重而漏格）
        mapDiffApplier.resetIncremental()
        mapView.setMapData(mapData.toSbGridMapData(), fitCamera)
    }

    private fun setMapUpdateTime() {
        mapUpdateTime.text = DateUtils.format(System.currentTimeMillis(), DateUtils.PATTERN_HH_mm_ss)
        if (updateTimeCard.visibility != View.VISIBLE) updateTimeCard.visibility = View.VISIBLE
    }

    fun updateMapDiff(mapDiff: MapDiffData?) {
        if (mapDiff == null) return
        // 全量帧（后端 full=true 时 changed 恒为空，WS 包不携带像素数据）：
        // 按协议由 App 拉一次 GET /api/slam/map 全量（见 gridmap.py 模块注释、
        // mapSlam.py 路由注释"建图时前端经 WS map_diff(full=True) 触发后拉全量"）。
        // 触发场景：① 建图首帧 —— is_mapping 翻转先于 /map 首帧，开始建图时的
        // loadLiveMap 必然落空，丢弃全量帧就只剩"增量 changed 逐格堆"的残缺底图；
        // ② 建图中栅格动态扩界 —— 此后的增量 idx 全按新几何计算。
        if (mapDiff.full && mapDiff.changed.isEmpty()) {
            fetchFullMapThrottled()
            return
        }
        if (mapDiff.changed.isEmpty()) return
        if (mapView.width <= 0 || mapView.height <= 0) {
            mapView.post { updateMapDiff(mapDiff) }
            return
        }
        // 增量包几何与当前底图不一致（扩界瞬间的乱序旧包）：不能按旧 idx 写入
        // （applyMapDiff 会错位写/越界丢弃），转全量拉取按新几何重建
        if (mapView.rawBytes != null &&
            !mapView.isSameLayout(mapDiff.w, mapDiff.h, mapDiff.ox, mapDiff.oy, mapDiff.res)
        ) {
            fetchFullMapThrottled()
            return
        }
        // 全量替换的包围盒统计在后台线程完成，依赖它的取景/尺寸必须等 onApplied；
        // 增量路径是同步的，直接调用即可。
        val finishAfterApply: () -> Unit = {
            // 只在本次进入建图页后首笔地图到达时自动适应取景一次（见 hasAutoFittedCamera）。
            // 后续增量不再 resetZoom/recenterOnRobot：建图中 /map 每拍都在变，若每笔都重置相机，
            // 每秒约 2 次的重适应与居中会互相拉扯，机器人图标在屏幕上"乱跳"。
            if (!hasAutoFittedCamera) {
                hasAutoFittedCamera = true
                mapView.resetZoom()
                if (hasRealRobotPos) mapView.recenterOnRobot()
            }
            setMapOverlayVisible(false)
            setMapUpdateTime()
        }
        if (mapDiff.full) {
            // 全量替换：从 changed 构造完整字节数组，直接设置 rawBytes（指纹去重在工具类内、
            // 分配 w*h 数组之前完成）
            mapDiffApplier.apply(mapDiff, onApplied = finishAfterApply)
        } else {
            // 增量更新：如果 rawBytes 为空（首次加载失败），用 dif 尺寸创建空白地图
            if (mapView.rawBytes == null) {
                // 空白底图重建：这一包就是底图来源，不做去重
                val bytes = mapDiff.toFullByteArray() ?: return
                mapView.applyFullDiff(
                    bytes, mapDiff.w, mapDiff.h, mapDiff.ox, mapDiff.oy, mapDiff.res,
                    onApplied = finishAfterApply
                )
            } else {
                mapDiffApplier.apply(mapDiff, onApplied = finishAfterApply)
            }
        }
    }

    /**
     * full 帧/几何错位触发的 HTTP 全量拉取：500ms 节流 + 在途去重。
     * 成功走 [loadLiveMap] → [renderMapData] 整图重建。建图中地图每次扩界都会触发，
     * 这里**不能**重适应相机（否则视角随扩界反复重置、画面"跳"）——只有本次进入建图页
     * 后尚未适应过取景时才让它按新底图适应一次。失败不打扰用户，后续 WS 帧会再次触发，但必须留痕。
     */
    private fun fetchFullMapThrottled() {
        if (fullFetchInFlight) return
        val now = System.currentTimeMillis()
        if (now - lastFullFetchMs < 500L) return
        lastFullFetchMs = now
        fullFetchInFlight = true
        lifecycleScope.launch {
            try {
                loadLiveMap(fitCamera = !hasAutoFittedCamera)
            } catch (e: Exception) {
                LogUtils.w("MapManageSlam", "全量帧拉取地图失败: ${e.message}")
            } finally {
                fullFetchInFlight = false
            }
        }
    }

    fun updateRobotPosition(x: Double, y: Double, yaw: Double) {
        val dx = x - mapView.robotX
        val dy = y - mapView.robotY
        val movedSq = dx * dx + dy * dy
        // Fast-LIO 偶发把位姿甩到几 km 外，若照单全收，地图上会从机器人射出多条橙色直线
        // （轨迹"尾巴"）。单帧位移超过阈值判定为跳变帧，直接丢弃不显示也不入轨迹。
        if (hasRealRobotPos) {
            if (movedSq > MAX_POSE_JUMP_M * MAX_POSE_JUMP_M) {
                poseJumpRejects++
                if (poseJumpRejects <= POSE_JUMP_MAX_REJECTS) return
                // 连续多帧都远离上一位置：认为是真实重定位，清掉旧轨迹后放行
                mapView.clearTrail()
            }
        }
        poseJumpRejects = 0
        mapView.robotX = x
        mapView.robotY = y
        mapView.robotAngle = yaw
        // 轨迹 = 走过的位姿点按顺序连线（地图引擎内部按 0.05m 抽稀、上限 5000 点）
        if (isMapping) mapView.addTrailPoint(x, y)
        if (!hasRealRobotPos && (x != 0.0 || y != 0.0)) {
            hasRealRobotPos = true
            mapView.post { mapView.recenterOnRobot() }
        }
        if (mapView.followMode) {
            mapView.followOnRobot()
        }
    }

    /** 建图中实时刷新坐标/偏角 HUD（数据源与地图机器人标记一致） */
    private fun updatePoseLabel(x: Double, y: Double, yawRad: Double) {
        if (!isMapping) return
        // 内容不变不重设文本：WS 约 2Hz 推送，避免每帧触发 measure/layout 抖动
        setTextIfChanged(tvSlamPoseX, Fmt.fmt("X: %.2f", x))
        setTextIfChanged(tvSlamPoseY, Fmt.fmt("Y: %.2f", y))
        setTextIfChanged(tvSlamPoseYaw, Fmt.fmt("偏角 %.1f°", Math.toDegrees(yawRad)))
        if (slamPosePanel.visibility != View.VISIBLE) {
            slamPosePanel.visibility = View.VISIBLE
        }
    }

    /** 建图中显示已建面积（后端 ws_broadcast 附带 mapping_progress，无数据则隐藏） */
    private fun updateMappingProgress(progress: MappingProgressData?) {
        if (!isMapping || progress == null || progress.areaM2 <= 0.0) {
            setTextIfChanged(tvSlamArea, "面积 --")
            return
        }
        // 面积 < 100 m² 保留 1 位小数，更大则取整
        val areaText = if (progress.areaM2 < 100.0) {
            Fmt.fmt("%.1f", progress.areaM2)
        } else {
            Fmt.fmt("%.0f", progress.areaM2)
        }
        setTextIfChanged(tvSlamArea, "面积 ${areaText}m²")
    }

    /** 文本未变化时跳过 setText，避免无谓的布局与重绘 */
    private fun setTextIfChanged(view: TextView, text: String) {
        if (view.text.toString() != text) view.text = text
    }

    override fun onDestroy() {
        ThemeManager.removeChangeListener(themeListener)
        // 指引弹框是单例：页面销毁时主动关掉，避免残留引用导致下次 show 被判定为「已在显示」
        MappingGuideDialog.dismiss()
        mapView.onDestroy()
        super.onDestroy()
    }
}
