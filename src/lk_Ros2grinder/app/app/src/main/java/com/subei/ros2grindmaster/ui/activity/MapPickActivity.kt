package com.subei.ros2grindmaster.ui.activity

import android.content.Intent
import android.os.Bundle
import android.view.View
import android.widget.TextView
import androidx.lifecycle.lifecycleScope
import com.google.android.material.button.MaterialButton
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseActivity
import com.subei.ros2grindmaster.data.model.LandmarkItem
import com.subei.ros2grindmaster.network.api.ApiResult
import com.subei.ros2grindmaster.utils.Fmt
import com.subei.ros2grindmaster.widget.common.LocalizationScanOverlayView
import com.subei.ros2grindmaster.widget.common.MetricRowView
import com.subei.ros2grindmaster.widget.common.SbSliderView
import com.subei.ros2grindmaster.widget.dialog.MapLandmarkPickerDialog
import com.subei.ros2grindmaster.widget.dialog.OperationFailedException
import com.subei.ros2grindmaster.widget.dialog.common.CommonToast
import com.subei.ros2grindmaster.widget.dialog.guardedOperation
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.manager.applyMapTheme
import com.subei.ros2grindmaster.widget.sbMapCommon.container.SbMapHostContainer
import com.subei.ros2grindmaster.widget.sbMapCommon.engine.sbMapGl.MapRendererUtils
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapMode
import com.subei.ros2grindmaster.widget.util.RobotPose
import com.subei.ros2grindmaster.widget.util.collectWhileStarted
import com.subei.ros2grindmaster.widget.util.displayPose
import com.subei.ros2grindmaster.widget.util.visibleIf
import com.subei.sbtools.common.LogUtils
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.filterNotNull
import kotlinx.coroutines.flow.first
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext
import kotlinx.coroutines.withTimeoutOrNull
import kotlin.math.cos
import kotlin.math.round
import kotlin.math.roundToInt
import kotlin.math.sin

/**
 * 独立选点页面，在地图上通过十字准星选取坐标和朝向。
 */
class MapPickActivity : BaseActivity() {

    companion object {
        const val EXTRA_TITLE = "extra_title"
        const val EXTRA_SHOW_RESET = "extra_show_reset"
        const val EXTRA_CENTER_ON_ROBOT = "extra_center_on_robot"
        const val EXTRA_DISPATCH_NAV = "extra_dispatch_nav"
        const val EXTRA_WORLD_X = "world_x"
        const val EXTRA_WORLD_Y = "world_y"
        const val EXTRA_WORLD_ANGLE = "world_angle"
        const val EXTRA_ORIGIN_SET_IN_PAGE = "origin_set_in_page"

        private const val LANDMARK_CENTER_TOLERANCE_M = 0.35
        // 相机投影到 3 位小数有几厘米取整，不能误判成用户拖动。
        private const val COORDINATE_UNPIN_TOLERANCE_M = 0.20
    }

    private lateinit var mapView: SbMapHostContainer
    private lateinit var tvPickTitle: TextView
    private lateinit var tvPickMapName: TextView
    private lateinit var tvCoordRow: MetricRowView
    private lateinit var btnFitMap: MaterialButton
    private lateinit var btnReset: MaterialButton
    private lateinit var btnConfirm: MaterialButton
    private lateinit var btnLandmarkLocate: MaterialButton
    private lateinit var sliderYaw: SbSliderView
    private lateinit var btnAutoYaw: MaterialButton
    private lateinit var scanOverlay: LocalizationScanOverlayView
    private lateinit var tvScanLegend: TextView

    private var scanPollingJob: Job? = null
    private var scanEnabled = false
    private var latestScanPoints: List<List<Double>> = emptyList()
    private var pointCloudMatching = false

    private var originMode = false
    private var dispatchNav = false
    private var navDispatching = false
    private var originSubmitting = false
    private var scanMapPose: RobotPose? = null

    private var angleDeg = 0.0
    /** 雷达只允许初始化一次朝向，之后不再随时钟/WS 改写用户选定的值。 */
    private var initialYawInitialized = false
    private var radarYawReady = false
    private var rawYawResolved = false
    private var yawSource: YawSource? = null

    private enum class YawSource { RADAR, MANUAL, LANDMARK, POINT_CLOUD, NO_LOC }

    private var yawSourceOverride: YawSource? = null
    private var targetCenterX = 0f
    private var targetCenterZ = 0f

    /** 当前界面展示并将在确认时原样提交的目标坐标。 */
    private var selectedTarget: Pair<Double, Double>? = null
    /** 标点定位指定的精确 XY，相机投影轻微取整时仍以该值提交。 */
    private var pinnedTarget: Pair<Double, Double>? = null
    /** 标点定位完成后相机中心对应的坐标，用户再次拖动或缩放时解除锁定。 */
    private var pinnedCameraCrosshair: Pair<Double, Double>? = null

    private var mapReady = false
    private var mapLoading = false
    private var mapLoadRequested = false
    private var pendingInitialRobotCenter = false
    private var initialRobotCenterPose: RobotPose? = null
    private var initialRobotZoomFitApplied = false
    private var outOfMapFitApplied = false

    private val themeListener: () -> Unit = {
        mapView.applyMapTheme()
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_map_pick)

        val title = intent.getStringExtra(EXTRA_TITLE) ?: "选点"
        val showReset = intent.getBooleanExtra(EXTRA_SHOW_RESET, true)
        // 选点页默认跟随机器人当前位姿；调用方只需在确需查看全图时显式关闭。
        val centerOnRobot = intent.getBooleanExtra(EXTRA_CENTER_ON_ROBOT, true)
        scanEnabled = showReset
        originMode = showReset

        initViews(title, showReset)
        setupMap(centerOnRobot)
        setupListeners()

        lifecycleScope.launch {
            while (isActive) {
                updateCoord()
                delay(80)
            }
        }

        RobotManager.realtimeData.collectWhileStarted(this) { data ->
            if (sliderYaw.visibility == View.VISIBLE) {
                val radarYaw = data?.mapPose?.takeIf { it.available }?.yaw
                radarYawReady = radarYaw != null || initialYawInitialized
                if (radarYaw != null && !initialYawInitialized && rawYawResolved) {
                    applyRadarYaw(radarYaw)
                }
                updateYawSource()
            }

            val pose = data?.displayPose()
            if (pose == null) {
                scanMapPose = null
                return@collectWhileStarted
            }
            if (pendingInitialRobotCenter) {
                centerCrosshairOnRobot(pose)
            }
            scanMapPose = data.mapPose?.takeIf { it.available }?.let {
                RobotPose(it.x, it.y, it.yaw)
            }

            val iconAngle = if (sliderYaw.visibility == View.VISIBLE) {
                Math.toRadians(angleDeg)
            } else {
                pose.yaw
            }
            if (mapView.robotX == pose.x && mapView.robotY == pose.y &&
                mapView.robotAngle == iconAngle
            ) {
                return@collectWhileStarted
            }
            mapView.robotX = pose.x
            mapView.robotY = pose.y
            mapView.robotAngle = iconAngle
            mapView.invalidate()
        }

        if (originMode) resolveInitialRadarYaw()
    }

    override fun onResume() {
        super.onResume()
        mapView.onResume()
        startScanPolling()
    }

    override fun onPause() {
        scanPollingJob?.cancel()
        scanPollingJob = null
        super.onPause()
        mapView.onPause()
    }

    override fun onDestroy() {
        scanPollingJob?.cancel()
        scanPollingJob = null
        ThemeManager.removeChangeListener(themeListener)
        mapView.onDestroy()
        super.onDestroy()
    }

    private fun initViews(title: String, showReset: Boolean) {
        findViewById<TextView>(R.id.tvPageTitle).text = title
        tvPickTitle = findViewById<TextView>(R.id.tvPickTitle)
        tvPickTitle.text = title
        tvPickMapName = findViewById(R.id.tvPickMapName)
        val mapLabel = RobotManager.formattedMapName ?: RobotManager.currentMapName.value
        tvPickMapName.text = getString(R.string.map_name_current, mapLabel ?: "未选择")

        tvCoordRow = findViewById(R.id.tvCoordRow)
        tvCoordRow.setLabel(getString(R.string.map_pick_origin_hint))
        tvCoordRow.setValueColor(ThemeManager.currentColors.textPrimary)

        btnFitMap = findViewById(R.id.btnFitMap)
        btnReset = findViewById(R.id.btnResetOrigin)
        btnReset.visibleIf(showReset)
        btnConfirm = findViewById(R.id.btnConfirm)
        btnConfirm.text = getString(
            if (showReset) R.string.map_pick_confirm_origin else R.string.map_pick_confirm_point
        )

        btnLandmarkLocate = findViewById(R.id.btnLandmarkLocate)
        btnLandmarkLocate.visibleIf(showReset)
        sliderYaw = findViewById(R.id.sliderYaw)
        sliderYaw.visibleIf(showReset)
        btnAutoYaw = findViewById(R.id.btnAutoYaw)
        btnAutoYaw.visibleIf(showReset)
        findViewById<View>(R.id.yawRow).visibleIf(showReset)

        if (showReset) {
            updateYawSource()
        }

        mapView = findViewById(R.id.mapView)
        scanOverlay = findViewById(R.id.localizationScanOverlay)
        tvScanLegend = findViewById(R.id.tvScanLegend)
        scanOverlay.attachMap(mapView)
        tvScanLegend.visibleIf(scanEnabled)
        updateMapReadiness()
    }

    private fun setupMap(centerOnRobot: Boolean) {
        mapView.mode = SbMapMode.WAYPOINT_SELECT
        mapView.showZoomToolbar = true
        mapView.applyMapTheme()
        ThemeManager.addChangeListener(themeListener)

        mapView.pickMode = true
        if (!mapView.isTwoD) {
            mapView.switchTo2D()
        }

        val mapPose = RobotManager.realtimeData.value?.mapPose?.takeIf { it.available }
        targetCenterX = if (centerOnRobot && mapPose != null) mapPose.x.toFloat() else 0f
        targetCenterZ = if (centerOnRobot && mapPose != null) mapPose.y.toFloat() else 0f
        pendingInitialRobotCenter = centerOnRobot && mapPose == null

        mapView.onMapLoadComplete = {
            mapReady = mapView.mapTransform.valid
            val initialPose = initialRobotCenterPose
            if (centerOnRobot && initialPose != null &&
                !isPoseInsideCurrentMap(initialPose.x, initialPose.y)
            ) {
                if (!outOfMapFitApplied) {
                    outOfMapFitApplied = true
                    mapView.zoomToFit()
                    CommonToast.show(this, "当前定位在地图范围外，已自动显示全图")
                }
            } else {
                applyInitialRobotCenter()
            }
            updateCoord()
            updateMapReadiness()
        }

        loadAllMapData()
        loadCurrentMapIfNeeded()
        if (centerOnRobot && mapPose != null) {
            centerCrosshairOnRobot(RobotPose(mapPose.x, mapPose.y, mapPose.yaw))
        }
        updateCoord()
    }

    private fun loadAllMapData() {
        val grid = RobotManager.getCurrentMapGrid()
        if (grid != null && grid.available && grid.width > 0 && grid.height > 0) {
            mapView.setMapData(grid)
            mapReady = mapView.mapTransform.valid
            mapLoading = false
        } else {
            mapReady = false
            mapLoading = true
        }

        MapRendererUtils.renderLandmarks(mapView, RobotManager.mapPoints.value)
        MapRendererUtils.renderAreas(mapView, RobotManager.mapAreas.value)

        val mapPose = RobotManager.realtimeData.value?.mapPose
        if (mapPose != null && mapPose.available) {
            mapView.robotX = mapPose.x
            mapView.robotY = mapPose.y
            mapView.robotAngle = mapPose.yaw
        }

        if (mapView.mapTransform.valid) {
            mapView.setCameraTarget(targetCenterX, targetCenterZ)
            mapView.invalidate()
        }
        updateMapReadiness()
    }

    private fun setupListeners() {
        findViewById<View>(R.id.btnClose).setOnClickListener { finish() }

        btnReset.setOnClickListener {
            initialRobotCenterPose = null
            pendingInitialRobotCenter = false
            clearPinnedTarget()
            mapView.setCameraTarget(0f, 0f)
            mapView.invalidate()
            updateCoord()
        }

        btnFitMap.setOnClickListener {
            if (!mapReady) return@setOnClickListener
            clearPinnedTarget()
            mapView.zoomToFit()
            mapView.invalidate()
            updateCoord()
        }

        sliderYaw.onValueChanged = { value ->
            angleDeg = value.toDouble()
            yawSourceOverride = YawSource.MANUAL
            updateYawSource()
            previewMapRobotAngle()
        }

        // 自动朝向：围绕当前目标 X/Y 旋转点云，匹配地图墙体。
        btnAutoYaw.setOnClickListener {
            matchPointCloudToMap()
        }

        btnLandmarkLocate.setOnClickListener {
            val items = RobotManager.mapPoints.value
            if (items.isEmpty()) {
                CommonToast.show(this, "当前地图暂无标点")
                return@setOnClickListener
            }
            MapLandmarkPickerDialog.show(
                context = this,
                items = items,
                buttonLabel = getString(R.string.map_pick_landmark_action),
                onNavigate = { landmark -> jumpToLandmark(landmark) },
            )
        }

        btnConfirm.setOnClickListener {
            if (originSubmitting || navDispatching) return@setOnClickListener
            if (!mapReady) {
                CommonToast.show(
                    this,
                    getString(
                        if (mapLoading) R.string.map_pick_map_loading
                        else R.string.map_pick_map_unavailable
                    ),
                )
                return@setOnClickListener
            }

            updateCoord()
            val target = selectedTarget ?: mapView.calcCrosshairWorld()
            if (target != null) {
                val theta = Math.toRadians(angleDeg)
                LogUtils.d(
                    "MapPick",
                    "确认选点: (${Fmt.n3(target.first)}, ${Fmt.n3(target.second)}, " +
                        "${Fmt.degree(angleDeg)})",
                )
                if (!originMode) {
                    returnPickedPoint(target.first, target.second, theta)
                    return@setOnClickListener
                }
                submitOrigin(target.first, target.second, theta)
            }
        }
    }

    private fun submitOrigin(worldX: Double, worldY: Double, theta: Double) {
        if (originSubmitting) return
        originSubmitting = true
        btnConfirm.isEnabled = false
        lifecycleScope.launch {
            try {
                val ok = guardedOperation(
                    loadingMsg = "定位中...",
                    okText = "定位成功",
                    actionName = "标点定位",
                ) {
                    val result = RobotManager.setRobotOrigin(worldX, worldY, theta)
                    if (result == null || result["success"] != true) {
                        throw OperationFailedException(
                            "定位失败",
                            result?.get("message") as? String
                                ?: "网络异常或后端未响应，请确认机器人在线后重试",
                        )
                    }
                }
                if (!ok) return@launch
                delay(2_000)
                returnPickedPoint(worldX, worldY, theta, originSetInPage = true)
            } finally {
                originSubmitting = false
                if (!isFinishing && !isDestroyed) updateMapReadiness()
            }
        }
    }

    private fun returnPickedPoint(
        worldX: Double,
        worldY: Double,
        theta: Double,
        originSetInPage: Boolean = false,
    ) {
        setResult(
            RESULT_OK,
            Intent().apply {
                putExtra(EXTRA_WORLD_X, worldX)
                putExtra(EXTRA_WORLD_Y, worldY)
                putExtra(EXTRA_WORLD_ANGLE, theta)
                if (originSetInPage) putExtra(EXTRA_ORIGIN_SET_IN_PAGE, true)
            },
        )
        finish()
    }

    private fun normalizeDeg(deg: Double): Double {
        var value = deg % 360.0
        if (value > 180.0) value -= 360.0
        if (value < -180.0) value += 360.0
        return value
    }

    private fun jumpToLandmark(landmark: LandmarkItem) {
        pendingInitialRobotCenter = false
        initialRobotCenterPose = null
        if (!centerCrosshairOnLandmark(landmark)) {
            CommonToast.show(
                this,
                getString(R.string.map_pick_landmark_failed, landmark.name),
            )
            return
        }

        angleDeg = quantizeAngleDeg(normalizeDeg(Math.toDegrees(landmark.theta)))
        sliderYaw.value = angleDeg.toFloat()
        yawSourceOverride = YawSource.LANDMARK
        updateYawSource()
        previewMapRobotAngle()
        mapView.invalidate()
        pinSelectedTarget(landmark.x, landmark.y)
        CommonToast.show(this, "已对准标点「${landmark.name}」，确认无误后点确认")
    }

    private fun centerCrosshairOnLandmark(landmark: LandmarkItem): Boolean {
        if (moveCrosshair(landmark.x.toFloat(), landmark.y.toFloat())) return true
        if (!mapReady) return false
        mapView.zoomToFit()
        mapView.invalidate()
        return moveCrosshair(landmark.x.toFloat(), landmark.y.toFloat())
    }

    private fun moveCrosshair(x: Float, y: Float): Boolean {
        mapView.setCameraTarget(x, y)
        mapView.invalidate()
        updateCoord()
        val actual = mapView.calcCrosshairWorld() ?: return false
        val dx = actual.first - x
        val dy = actual.second - y
        return dx * dx + dy * dy <=
            LANDMARK_CENTER_TOLERANCE_M * LANDMARK_CENTER_TOLERANCE_M
    }

    private fun pinSelectedTarget(x: Double, y: Double) {
        val target = quantizeWorld(x) to quantizeWorld(y)
        pinnedTarget = target
        pinnedCameraCrosshair = mapView.calcCrosshairWorld()
        selectedTarget = target
        showTarget(target)
    }

    private fun clearPinnedTarget() {
        pinnedTarget = null
        pinnedCameraCrosshair = null
        selectedTarget = null
    }

    private fun showTarget(target: Pair<Double, Double>) {
        tvCoordRow.text = "X: ${Fmt.n3(target.first)}    Y: ${Fmt.n3(target.second)}"
    }

    private fun quantizeWorld(value: Double): Double = round(value * 1000.0) / 1000.0

    private fun quantizeAngleDeg(value: Double): Double = round(value * 10.0) / 10.0

    private fun loadCurrentMapIfNeeded() {
        if (mapReady || mapLoadRequested) return
        mapLoadRequested = true
        mapLoading = true
        updateMapReadiness()
        lifecycleScope.launch {
            if (RobotManager.currentMapData.value == null) {
                RobotManager.ensureCurrentMapDataLoaded()
            }
            val loaded = withTimeoutOrNull(10_000) {
                RobotManager.currentMapData.filterNotNull().first()
            }
            mapLoading = false
            if (loaded != null && !isFinishing && !isDestroyed) {
                loadAllMapData()
                applyInitialRobotCenter()
                updateCoord()
            }
            updateMapReadiness()
        }
    }

    private fun updateMapReadiness() {
        if (!::btnConfirm.isInitialized) return
        btnConfirm.isEnabled = mapReady && !originSubmitting && !navDispatching
        btnFitMap.isEnabled = mapReady
        btnReset.isEnabled = mapReady
        btnLandmarkLocate.isEnabled = mapReady
        if (!mapReady) {
            tvCoordRow.setLabel(
                getString(
                    if (mapLoading) R.string.map_pick_map_loading
                    else R.string.map_pick_map_unavailable,
                ),
            )
            tvCoordRow.setValue("X: --    Y: --")
        } else {
            tvCoordRow.setLabel(getString(R.string.map_pick_origin_hint))
        }
    }

    private fun applyRadarYaw(radarYaw: Double) {
        angleDeg = quantizeAngleDeg(normalizeDeg(Math.toDegrees(radarYaw)))
        sliderYaw.value = angleDeg.toFloat()
        radarYawReady = true
        initialYawInitialized = true
        updateYawSource()
        previewMapRobotAngle()
    }

    /**
     * 原始 TF 才是定位器认为的当前朝向；/odom_base 已叠加人工 yaw 锚点，
     * 旧锚点不能再作为下一次标原点的初始值，否则会形成 -90° 自循环。
     */
    private fun resolveInitialRadarYaw() {
        lifecycleScope.launch {
            val rawYaw = when (val result = RobotManager.apiClient?.fetchLocalizationTfPose()) {
                is ApiResult.Success -> result.data.takeIf { it.available }?.yaw
                else -> null
            }
            rawYawResolved = true
            if (!initialYawInitialized && yawSourceOverride == null) {
                val fallbackYaw = RobotManager.realtimeData.value?.mapPose
                    ?.takeIf { it.available }?.yaw
                (rawYaw ?: fallbackYaw)?.let(::applyRadarYaw)
            }
            updateYawSource()
        }
    }

    private fun previewMapRobotAngle() {
        if (sliderYaw.visibility != View.VISIBLE) return
        mapView.robotAngle = Math.toRadians(angleDeg)
        mapView.invalidate()
    }

    private fun updateYawSource() {
        val source = yawSourceOverride ?: when {
            radarYawReady -> YawSource.RADAR
            else -> YawSource.NO_LOC
        }
        btnAutoYaw.alpha = if (pointCloudMatching) 0.4f else 1f
        if (source == yawSource) return
        yawSource = source
        sliderYaw.setTitle(
            when (source) {
                YawSource.RADAR -> "小车朝向 · 雷达"
                YawSource.MANUAL -> "小车朝向 · 手动"
                YawSource.LANDMARK -> "小车朝向 · 标点"
                YawSource.POINT_CLOUD -> "小车朝向 · 点云匹配"
                YawSource.NO_LOC -> "小车朝向 · 待定位"
            },
        )
    }

    /** 以当前目标的精确 X/Y 为中心做点云旋转匹配。 */
    private fun matchPointCloudToMap() {
        if (pointCloudMatching) return
        if (!mapReady) {
            CommonToast.show(this, getString(R.string.map_pick_map_unavailable))
            return
        }
        val grid = RobotManager.getCurrentMapGrid() ?: run {
            CommonToast.show(this, getString(R.string.map_pick_map_unavailable))
            return
        }
        val center = selectedTarget ?: mapView.calcCrosshairWorld() ?: run {
            CommonToast.show(this, getString(R.string.map_pick_point_cloud_failed))
            return
        }
        val api = RobotManager.apiClient ?: run {
            CommonToast.show(this, getString(R.string.map_pick_point_cloud_failed))
            return
        }

        pointCloudMatching = true
        btnAutoYaw.isEnabled = false
        updateYawSource()
        lifecycleScope.launch {
            try {
                val scan = when (val result = api.fetchLocalizationScan()) {
                    is ApiResult.Success -> result.data
                    is ApiResult.Error -> null
                }
                val points = scan?.takeIf { it.available }?.points
                    ?.takeIf { it.size >= 20 }
                    ?: latestScanPoints.takeIf { it.size >= 20 }
                if (points == null) {
                    CommonToast.show(
                        this@MapPickActivity,
                        getString(R.string.map_pick_point_cloud_failed),
                    )
                    return@launch
                }

                latestScanPoints = points
                val matched = withContext(Dispatchers.Default) {
                    LocalizationScanMatcher.match(
                        scanPoints = points,
                        centerX = center.first,
                        centerY = center.second,
                        grid = grid,
                        priorAngleRad = Math.toRadians(angleDeg),
                    )
                }
                if (matched == null) {
                    CommonToast.show(
                        this@MapPickActivity,
                        getString(R.string.map_pick_point_cloud_failed),
                    )
                    return@launch
                }

                if (!matched.corrected) {
                    LogUtils.d(
                        "MapPick",
                        "点云仅校验: prior=${Fmt.n3(angleDeg)} score=${Fmt.n3(matched.score)} " +
                            "gain=${Fmt.n3(matched.scoreGain)} " +
                            "hits=${matched.matchedPoints}/${matched.totalPoints} " +
                            "candidate=${Fmt.n3(Math.toDegrees(matched.candidateAngleRad))} " +
                            "dTheta=${Fmt.n3(matched.correctionDeg)} " +
                            "dXY=${Fmt.n3(matched.correctionM)} " +
                            "coverage=${Fmt.n3(matched.candidateCoverage)}，保留人工位置和朝向",
                    )
                    CommonToast.show(this@MapPickActivity, "特征不够明显，保留人工位置和朝向")
                    return@launch
                }

                val correctedCenter = matched.centerX to matched.centerY
                if (!moveCrosshair(correctedCenter.first.toFloat(), correctedCenter.second.toFloat())) {
                    CommonToast.show(this@MapPickActivity, "微调后的位置超出地图范围")
                    return@launch
                }
                pinSelectedTarget(correctedCenter.first, correctedCenter.second)

                val priorAngleDeg = angleDeg
                angleDeg = quantizeAngleDeg(normalizeDeg(Math.toDegrees(matched.angleRad)))
                sliderYaw.value = angleDeg.toFloat()
                yawSourceOverride = YawSource.POINT_CLOUD
                LogUtils.d(
                    "MapPick",
                    "点云小范围修正: angle=${Fmt.n3(angleDeg)} priorAngle=${Fmt.n3(priorAngleDeg)} " +
                        "score=${Fmt.n3(matched.score)} " +
                        "hits=${matched.matchedPoints}/${matched.totalPoints} " +
                        "gain=${Fmt.n3(matched.scoreGain)} " +
                        "priorCenter=(${Fmt.n3(center.first)}, ${Fmt.n3(center.second)}) " +
                        "matchedCenter=(${Fmt.n3(correctedCenter.first)}, " +
                        "${Fmt.n3(correctedCenter.second)})",
                )
                updateYawSource()
                previewMapRobotAngle()
                renderScan(points, correctedCenter, Math.toRadians(angleDeg))
                CommonToast.show(
                    this@MapPickActivity,
                    getString(
                        R.string.map_pick_point_cloud_success,
                        angleDeg,
                        (matched.score * 100.0).roundToInt(),
                    ),
                )
            } finally {
                pointCloudMatching = false
                btnAutoYaw.isEnabled = true
                updateYawSource()
            }
        }
    }

    private fun startScanPolling() {
        if (!scanEnabled || scanPollingJob?.isActive == true) return
        scanPollingJob = lifecycleScope.launch {
            while (isActive) {
                val api = RobotManager.apiClient
                if (api == null) {
                    showScanWaiting()
                    delay(500)
                    continue
                }
                when (val result = api.fetchLocalizationScan()) {
                    is ApiResult.Success -> {
                        val data = result.data
                        val center = selectedTarget ?: mapView.calcCrosshairWorld()
                        if (data.available && center != null) {
                            // 点云必须严格使用当前界面角度，不能被实时雷达 yaw 改写。
                            latestScanPoints = data.points
                            renderScan(data.points, center, Math.toRadians(angleDeg))
                        } else {
                            latestScanPoints = emptyList()
                            showScanWaiting()
                        }
                    }
                    is ApiResult.Error -> {
                        latestScanPoints = emptyList()
                        showScanWaiting()
                    }
                }
                delay(300)
            }
        }
    }

    private fun showScanWaiting() {
        scanOverlay.setScanPoints(emptyList())
        tvScanLegend.text = getString(R.string.map_pick_scan_waiting)
    }

    /** 按目标 X/Y 和页面当前角度把 base_link 点云变换到地图坐标。 */
    private fun renderScan(
        points: List<List<Double>>,
        center: Pair<Double, Double>,
        yawRad: Double,
    ) {
        val c = cos(yawRad)
        val s = sin(yawRad)
        val world = points.mapNotNull { point ->
            if (point.size < 2) return@mapNotNull null
            val lx = point[0]
            val ly = point[1]
            Pair(
                center.first + c * lx - s * ly,
                center.second + s * lx + c * ly,
            )
        }
        scanOverlay.setScanPoints(world)
        tvScanLegend.text = getString(R.string.map_pick_scan_points, world.size)
    }

    private fun updateCoord() {
        if (!mapReady) {
            selectedTarget = null
            tvCoordRow.text = "X: --    Y: --"
            return
        }
        val raw = mapView.calcCrosshairWorld()
        if (raw == null) {
            selectedTarget = null
            tvCoordRow.text = "X: --    Y: --"
            return
        }

        val pinned = pinnedTarget
        val pinnedCamera = pinnedCameraCrosshair
        if (pinned != null && pinnedCamera != null) {
            val dx = raw.first - pinnedCamera.first
            val dy = raw.second - pinnedCamera.second
            if (dx * dx + dy * dy <=
                COORDINATE_UNPIN_TOLERANCE_M * COORDINATE_UNPIN_TOLERANCE_M
            ) {
                selectedTarget = pinned
                showTarget(pinned)
                return
            }
            clearPinnedTarget()
        }

        val current = quantizeWorld(raw.first) to quantizeWorld(raw.second)
        selectedTarget = current
        showTarget(current)
    }

    private fun centerCrosshairOnRobot(pose: RobotPose) {
        pendingInitialRobotCenter = false
        if (!isPoseInsideCurrentMap(pose.x, pose.y)) {
            initialRobotCenterPose = null
            if (!outOfMapFitApplied) {
                outOfMapFitApplied = true
                mapView.zoomToFit()
                CommonToast.show(this, "当前定位在地图范围外，已自动显示全图")
            }
            updateCoord()
            return
        }
        initialRobotCenterPose = pose
        targetCenterX = pose.x.toFloat()
        targetCenterZ = pose.y.toFloat()
        applyInitialRobotCenter()
        mapView.postDelayed({ applyInitialRobotCenter() }, 300)
        mapView.postDelayed({ applyInitialRobotCenter() }, 1_200)
    }

    private fun applyInitialRobotCenter() {
        val pose = initialRobotCenterPose ?: return
        targetCenterX = pose.x.toFloat()
        targetCenterZ = pose.y.toFloat()
        if (!initialRobotZoomFitApplied) {
            initialRobotZoomFitApplied = true
            mapView.zoomToFit()
        }
        mapView.setCameraTarget(targetCenterX, targetCenterZ)
        mapView.invalidate()
        updateCoord()
    }

    private fun isPoseInsideCurrentMap(x: Double, y: Double): Boolean {
        val grid = RobotManager.getCurrentMapGrid() ?: return true
        if (!grid.available || grid.width <= 0 || grid.height <= 0 || grid.resolution <= 0.0) {
            return true
        }
        val maxX = grid.originX + grid.width * grid.resolution
        val maxY = grid.originY + grid.height * grid.resolution
        return x in grid.originX..maxX && y in grid.originY..maxY
    }
}
