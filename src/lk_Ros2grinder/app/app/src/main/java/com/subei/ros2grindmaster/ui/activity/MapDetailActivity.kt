package com.subei.ros2grindmaster.ui.activity

import com.subei.ros2grindmaster.widget.common.MetricRowView
import android.content.Intent
import android.graphics.BitmapFactory
import android.net.Uri
import android.os.Bundle
import android.view.View
import android.widget.Button
import android.widget.ImageView
import android.widget.TextView
import androidx.activity.result.contract.ActivityResultContracts
import androidx.lifecycle.lifecycleScope
import com.subei.ros2grindmaster.widget.util.collectWhileStarted
import com.subei.ros2grindmaster.widget.util.displayPose
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseActivity
import com.subei.ros2grindmaster.data.model.MapItem
import com.subei.ros2grindmaster.network.api.ApiResult
import com.subei.ros2grindmaster.network.api.RetrofitClient
import com.subei.ros2grindmaster.widget.dialog.ActionFailDialog
import com.subei.ros2grindmaster.widget.dialog.OperationFailedException
import com.subei.ros2grindmaster.widget.dialog.guardedOperation
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.manager.applyMapTheme
import com.subei.ros2grindmaster.widget.sbMapCommon.container.SbMapHostContainer
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapArea
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapMarker
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapMode
import com.subei.ros2grindmaster.widget.sbMapCommon.model.landmarkTypeToMarkerType
import com.subei.ros2grindmaster.widget.sbMapCommon.ui.MapAreaEditor
import com.subei.ros2grindmaster.widget.sbMapCommon.utils.MapAreaUtils
import kotlinx.coroutines.launch
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.withContext
import okhttp3.Request
import java.text.DecimalFormat
import java.util.concurrent.TimeUnit

class MapDetailActivity : BaseActivity() {

    private val df = DecimalFormat("0.000")
    private val dfArea = DecimalFormat("0.0")

    private lateinit var tvMapName: TextView
    private lateinit var tvMapNoRow: MetricRowView
    private lateinit var tvMapAreaRow: MetricRowView
    private lateinit var tvMapWidthRow: MetricRowView
    private lateinit var tvMapHeightRow: MetricRowView
    private lateinit var tvMapResolutionRow: MetricRowView
    private lateinit var tvOriginXRow: MetricRowView
    private lateinit var tvOriginYRow: MetricRowView
    private lateinit var tvLandmarkCount: TextView
    private lateinit var tvAreaCount: TextView
    private lateinit var tvMapCount: TextView
    private lateinit var mapContainer: SbMapHostContainer
    private lateinit var ivMapThumb2D: ImageView
    private lateinit var ivMapThumb3D: ImageView
    private val thumbClient = RetrofitClient.createAuthClient(2, 10, TimeUnit.SECONDS)

    /** 主题变化监听器：统一地图配色随主题深浅 */
    private val themeListener: () -> Unit = {
        mapContainer.applyMapTheme()
    }

    /** 选点导航：从 MapPickActivity 返回确认的世界坐标 */
    private val navGoalPickLauncher = registerForActivityResult(
        ActivityResultContracts.StartActivityForResult()
    ) { result ->
        if (result.resultCode != android.app.Activity.RESULT_OK) return@registerForActivityResult
        val wx = result.data?.getDoubleExtra(MapPickActivity.EXTRA_WORLD_X, 0.0) ?: 0.0
        val wy = result.data?.getDoubleExtra(MapPickActivity.EXTRA_WORLD_Y, 0.0) ?: 0.0
        onNavGoalPicked(wx, wy)
    }


    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_map_detail)

        setupTopBar("地图详情")

        // 顶栏右侧按钮不在详情页使用（隐藏刷新/选点导航入口）
        findViewById<Button>(R.id.btnRefresh).visibility = View.GONE

        tvMapName = findViewById(R.id.tvMapName)
        tvMapNoRow = findViewById(R.id.tvMapNoRow)
        tvMapAreaRow = findViewById(R.id.tvMapAreaRow)
        tvMapWidthRow = findViewById(R.id.tvMapWidthRow)

        tvMapHeightRow = findViewById(R.id.tvMapHeightRow)
        tvMapResolutionRow = findViewById(R.id.tvMapResolutionRow)
        tvOriginXRow = findViewById(R.id.tvOriginXRow)
        tvOriginYRow = findViewById(R.id.tvOriginYRow)
        tvLandmarkCount = findViewById(R.id.tvLandmarkCount)
        tvAreaCount = findViewById(R.id.tvAreaCount)
        tvMapCount = findViewById(R.id.tvMapCount)
        mapContainer = findViewById(R.id.mapContainer)
        ivMapThumb2D = findViewById(R.id.ivMapThumb2D)
        ivMapThumb3D = findViewById(R.id.ivMapThumb3D)
        findViewById<View>(R.id.cardMapThumb3D).setOnClickListener {
            val mapName = RobotManager.currentMapName.value
            if (mapName.isNullOrBlank()) {
                ActionFailDialog.show(this, "当前没有选择地图", "无法打开3D点云")
                return@setOnClickListener
            }
            startActivity(Intent(this, PointCloudPreviewActivity::class.java).putExtra(
                PointCloudPreviewActivity.EXTRA_MAP_NAME, mapName
            ))
        }

        initMapPreview()
        ThemeManager.addChangeListener(themeListener)

        loadData()
    }

    /** 地图预览组件：地图管理模式，显示机器人实时位置（选点导航需要） */
    private fun initMapPreview() {
        mapContainer.mode = SbMapMode.MAP_MANAGEMENT
        mapContainer.showZoomToolbar = true
        mapContainer.showRobot = true
        // 统一地图配色（随主题深浅，与「地图」页一致）：不透明渲染，未探索区/障碍可辨
        mapContainer.transparentBackground = false
        mapContainer.applyMapTheme()
        observeRobotPose()
    }

    /** 顶栏「选点导航」：校验原点后进入全屏选点，确认后下发导航目标 */
    private fun startNavGoalPick() {
        if (!RobotManager.isOriginSetForCurrentMap()) {
            ActionFailDialog.show(this, "请先在地图管理页设置机器人位置", "定位可信度不足")
            return
        }
        navGoalPickLauncher.launch(
            Intent(this, MapPickActivity::class.java).apply {
                putExtra(MapPickActivity.EXTRA_TITLE, "选点导航")
                putExtra(MapPickActivity.EXTRA_SHOW_RESET, false)
                putExtra(MapPickActivity.EXTRA_CENTER_ON_ROBOT, true)
            }
        )
    }

    /** 选点确认：下发导航目标并在预览地图上标记目标点 */
    private fun onNavGoalPicked(worldX: Double, worldY: Double) {
        lifecycleScope.launch {
            guardedOperation(
                loadingMsg = "正在下发导航目标...",
                okText = "导航目标已设置",
                actionName = "导航",
                onLog = null,
            ) {
                val result = RobotManager.apiClient?.sendNavGoal(worldX, worldY)
                if (result !is ApiResult.Success) {
                    val msg = if (result is ApiResult.Error) result.message else "无响应"
                    throw OperationFailedException("导航失败", "导航发送失败: $msg")
                }
                mapContainer.navGoalX = worldX
                mapContainer.navGoalY = worldY
                mapContainer.invalidate()
            }
        }
    }

    /** 订阅机器人实时位姿，驱动预览地图上的机器人位置 */
    private fun observeRobotPose() {
        RobotManager.realtimeData.collectWhileStarted(this) { data ->
            val pose = data.displayPose() ?: return@collectWhileStarted
            // 位姿未变化时跳过重绘，避免 WS 高频推送空转
            if (mapContainer.robotX == pose.x && mapContainer.robotY == pose.y && mapContainer.robotAngle == pose.yaw) return@collectWhileStarted
            mapContainer.robotX = pose.x
            mapContainer.robotY = pose.y
            mapContainer.robotAngle = pose.yaw
            mapContainer.invalidate()
        }
    }

    override fun onResume() {
        super.onResume()
        mapContainer.onResume()
        loadData()
    }

    override fun onPause() {
        super.onPause()
        mapContainer.onPause()
    }

    override fun onDestroy() {
        ThemeManager.removeChangeListener(themeListener)
        mapContainer.onDestroy()
        super.onDestroy()
    }

    private fun loadData() {
        val mapName = RobotManager.currentMapName.value
        val mapItem = findMapItem(mapName)

        // 当前地图优先显示 display_name，回退到 name
        tvMapName.text = mapItem?.displayName?.takeIf { it.isNotBlank() }
            ?: mapItem?.name?.takeIf { it.isNotBlank() }
            ?: mapName
            ?: "未选择"

        // 地图编号显示内部 name（唯一标识）
        tvMapNoRow.setValue(mapItem?.name?.takeIf { it.isNotBlank() })
            ?: mapName
            ?: "--"

        val mapData = RobotManager.currentMapData.value
        if (mapData != null) {
            tvMapWidthRow.setValue("${mapData.width}")
            tvMapHeightRow.setValue("${mapData.height}")
            tvMapResolutionRow.setValue("${df.format(mapData.resolution)} m")
            tvOriginXRow.setValue(df.format(mapData.originX))
            tvOriginYRow.setValue(df.format(mapData.originY))
        } else {
            tvMapWidthRow.setValue("--")
            tvMapHeightRow.setValue("--")
            tvMapResolutionRow.setValue("--")
            tvOriginXRow.setValue("--")
            tvOriginYRow.setValue("--")
        }

        tvLandmarkCount.text = "${RobotManager.mapPoints.value.size}"
        tvAreaCount.text = "${RobotManager.mapAreas.value.size}"
        tvMapCount.text = "${RobotManager.mapCount}"

        // 面积
        val area = mapItem?.areaM2
        if (area != null && area > 0) {
            tvMapAreaRow.setValue("${dfArea.format(area)} m²")
        } else {
            val mapData = RobotManager.currentMapData.value
            if (mapData != null && mapData.width > 0 && mapData.height > 0) {
                val estimatedArea = mapData.width * mapData.height * mapData.resolution * mapData.resolution
                tvMapAreaRow.setValue("${dfArea.format(estimatedArea)} m² (估算)")
            } else {
                tvMapAreaRow.setValue("--")
            }
        }

        // 地图预览（栅格地图 + 标点/区域）
        loadMapPreview()
        loadMapThumbnails(mapName)
    }

    private fun loadMapThumbnails(mapName: String?) {
        if (mapName.isNullOrBlank()) return
        val baseUrl = "http://${RobotManager.host}:${RobotManager.port}"
        fun url(kind: String) =
            "$baseUrl/api/v1/slam/map/thumbnail?name=${Uri.encode(mapName)}&kind=$kind"

        lifecycleScope.launch(Dispatchers.IO) {
            suspend fun load(kind: String, target: ImageView, recolor: Boolean) {
                try {
                    val response = thumbClient.newCall(Request.Builder().url(url(kind)).build()).execute()
                    if (!response.isSuccessful) return
                    val bytes = response.body?.bytes() ?: return
                    val bitmap = BitmapFactory.decodeByteArray(bytes, 0, bytes.size) ?: return
                    val shown = if (recolor) {
                        val themed = MapAreaUtils.recolorThumbForTheme(bitmap)
                        bitmap.recycle()
                        themed
                    } else {
                        bitmap
                    }
                    withContext(Dispatchers.Main) {
                        if (!isFinishing && !isDestroyed) target.setImageBitmap(shown)
                    }
                } catch (_: Exception) {
                }
            }
            load("2d", ivMapThumb2D, true)
            load("3d", ivMapThumb3D, false)
        }
    }

    /** 加载当前地图栅格数据，并叠加标点与区域渲染 */
    private fun loadMapPreview() {
        val mapName = RobotManager.currentMapName.value ?: return
        lifecycleScope.launch {
            val grid = runCatching { RobotManager.getMapGrid(mapName) }.getOrNull()
            if (grid == null || isFinishing || isDestroyed) return@launch
            mapContainer.setMapData(grid)

            // 标点（LandmarkItem → 地图标记）
            val markers = RobotManager.mapPoints.value
                .map { p ->
                    val markerType = landmarkTypeToMarkerType(p.landmarkType)
                    SbMapMarker(
                        id = "lm_${p.id}",
                        name = p.name,
                        x = p.x,
                        y = p.y,
                        type = markerType,
                        color = SbMapMarker.defaultColorForType(markerType),
                        angle = p.theta,
                        label = p.name
                    )
                }
            mapContainer.setMarkers(markers)

            // 区域多边形
            renderAreas()
        }
    }

    /** 渲染区域多边形（与 MapManageAreaActivity 相同的解析/配色逻辑） */
    private fun renderAreas() {
        mapContainer.clearAreas()
        RobotManager.mapAreas.value.forEach { area ->
            val areaId = area["id"]?.toString() ?: "area_${System.currentTimeMillis()}"
            val areaName = area["name"]?.toString() ?: "未命名"
            val areaType = MapAreaUtils.normalizeAreaType(area["type"])
            val colors = MapAreaUtils.getAreaColors(areaType)
            val points = MapAreaUtils.parseAreaPoints(area["points"] as? List<*>)
            if (points.size >= MapAreaEditor.MIN_POINTS) {
                mapContainer.addArea(
                    SbMapArea(
                        id = areaId,
                        name = areaName,
                        points = points,
                        type = areaType,
                        color = colors[0],
                        fillColor = colors[1]
                    )
                )
            }
        }
    }

    private fun findMapItem(mapName: String?): MapItem? {
        if (mapName.isNullOrBlank()) return null
        val maps = RobotManager.mapListResponse.value?.data?.maps ?: emptyList()
        return maps.find { it.name == mapName || it.displayName == mapName }
    }
}
