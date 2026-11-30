package com.subei.ros2grindmaster.ui.activity

import android.os.Bundle
import android.widget.Button
import android.widget.TextView
import androidx.activity.result.contract.ActivityResultContracts
import androidx.lifecycle.lifecycleScope
import com.subei.ros2grindmaster.widget.util.collectWhileStarted
import com.subei.ros2grindmaster.widget.util.displayPose
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseActivity
import com.google.android.material.button.MaterialButton
import com.subei.ros2grindmaster.widget.dialog.common.CommonToast
import com.subei.ros2grindmaster.widget.dialog.ActionFailDialog
import com.subei.ros2grindmaster.widget.dialog.guardedOperation
import com.subei.ros2grindmaster.widget.dialog.orThrow
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.ros2grindmaster.widget.util.confirmDelete
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.manager.applyMapTheme
import com.subei.ros2grindmaster.widget.sbMapCommon.container.SbMapHostContainer
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapMarker
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapMode
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMarkerType
import com.subei.ros2grindmaster.widget.sbMapCommon.model.landmarkTypeToMarkerType
import kotlinx.coroutines.launch

class MapManageLandmarkActivity : BaseActivity() {

    private lateinit var mapView: SbMapHostContainer
    private lateinit var tvMapInfo: TextView
    private lateinit var tvLandmarkCount: TextView
    private lateinit var btnAddLandmark: Button
    private lateinit var btnManageLandmark: Button
    private lateinit var btnRefresh: MaterialButton
    private lateinit var themeListener: () -> Unit

    private val renameLauncher = registerForActivityResult(
        ActivityResultContracts.StartActivityForResult()
    ) { result ->
        if (result.resultCode == RESULT_OK) {
            lifecycleScope.launch {
                RobotManager.refreshMapData()
                runOnUiThread { if (isFinishing || isDestroyed) return@runOnUiThread; loadMapAndRender() }
            }
        }
    }

    private val addLauncher = registerForActivityResult(
        ActivityResultContracts.StartActivityForResult()
    ) { result ->
        if (result.resultCode == RESULT_OK) {
            lifecycleScope.launch {
                RobotManager.refreshMapData()
                runOnUiThread { if (isFinishing || isDestroyed) return@runOnUiThread; loadMapAndRender() }
            }
        }
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_map_manage_landmark)

        setupTopBar("标点管理")

        mapView = findViewById<SbMapHostContainer>(R.id.landmarkMapView)
        mapView.mode = SbMapMode.NAVIGATION
        mapView.showZoomToolbar = true
        mapView.showRobot = true
        mapView.applyMapTheme()
        themeListener = { mapView.applyMapTheme() }
        ThemeManager.addChangeListener(themeListener)

        tvMapInfo = findViewById(R.id.tvMapInfo)
        tvLandmarkCount = findViewById(R.id.tvLandmarkCount)
        btnAddLandmark = findViewById(R.id.btnAddLandmark)
        btnManageLandmark = findViewById(R.id.btnDeleteLandmark)
        btnRefresh = findViewById(R.id.btnRefreshLandmark)

        tvMapInfo.text = "地图: ${RobotManager.formattedMapName ?: "--"}"

        btnRefresh.setOnClickListener { onRefresh() }

        btnAddLandmark.setOnClickListener { addLandmarkAtCurrentPos() }
        btnManageLandmark.setOnClickListener { showLandmarkPicker() }

        // 地图点击 — 检查是否点击了已有标点
        mapView.onMapClicked = { wx, wy ->
            findNearbyLandmark(wx.toDouble(), wy.toDouble())?.let { lm ->
                showLandmarkActionDialog(lm)
            }
        }

        // 实时机器人位置
        RobotManager.realtimeData.collectWhileStarted(this) { data ->
            val pose = data.displayPose() ?: return@collectWhileStarted
            mapView.robotX = pose.x; mapView.robotY = pose.y; mapView.robotAngle = pose.yaw
        }

        loadMapAndRender()
    }

    override fun onResume() {
        super.onResume()
        if (!RobotManager.isConnected) RobotManager.connect()
        loadMapAndRender()
        mapView.onResume()
    }

    override fun onPause() {
        super.onPause()
        mapView.onPause()
    }

    // ═══ 刷新 ═══

    private fun onRefresh() {
        btnRefresh.isEnabled = false
        btnRefresh.text = "刷新中..."
        lifecycleScope.launch {
            var success = true
            var errorMsg = ""
            try {
                val mapName = RobotManager.currentMapName.value
                runOnUiThread { if (isFinishing || isDestroyed) return@runOnUiThread; tvMapInfo.text = "地图: ${RobotManager.formattedMapName}" }
                if (mapName == null) {
                    errorMsg = "未选择地图"
                    success = false
                } else {
                    // 刷新地图数据
                    try {
                        RobotManager.refreshMapData()
                    } catch (e: Exception) {
                        success = false
                        errorMsg = e.message ?: "刷新数据失败"
                    }

                    // 加载栅格地图
                    try {
                        val grid = RobotManager.getMapGrid(mapName)
                        if (grid != null) {
                            runOnUiThread { if (isFinishing || isDestroyed) return@runOnUiThread; mapView.setMapData(grid) }
                        }
                    } catch (_: Exception) {}

                    // 渲染标点
                    runOnUiThread { if (isFinishing || isDestroyed) return@runOnUiThread; renderLandmarks() }
                }
            } catch (e: Exception) {
                success = false
                errorMsg = e.message ?: "未知错误"
            } finally {
                runOnUiThread {
                    if (isFinishing || isDestroyed) return@runOnUiThread
                    btnRefresh.isEnabled = true
                    btnRefresh.text = "刷新"
                    if (success) {
                        CommonToast.show(this@MapManageLandmarkActivity, "刷新完成")
                    } else {
                        ActionFailDialog.show(this@MapManageLandmarkActivity, errorMsg, "刷新失败")
                    }
                }
            }
        }
    }

    // ═══ 地图加载 ═══

    private fun loadMapAndRender() {
        lifecycleScope.launch {
            val mapName = RobotManager.currentMapName.value
            if (mapName == null) {
                runOnUiThread { if (isFinishing || isDestroyed) return@runOnUiThread; tvMapInfo.text = "地图: --" }
                return@launch
            }
            runOnUiThread { if (isFinishing || isDestroyed) return@runOnUiThread; tvMapInfo.text = "地图: ${RobotManager.formattedMapName}" }

            // 加载栅格地图（优先使用 RobotManager 缓存，避免重复下载）
            try {
                val grid = RobotManager.getMapGrid(mapName)
                if (grid != null) {
                    runOnUiThread { if (isFinishing || isDestroyed) return@runOnUiThread; mapView.setMapData(grid) }
                }
            } catch (_: Exception) {}

            runOnUiThread { if (isFinishing || isDestroyed) return@runOnUiThread; renderLandmarks() }
        }
    }

    // ═══ 标点渲染 ═══

    private fun renderLandmarks() {
        val items = RobotManager.mapPoints.value
        tvLandmarkCount.text = "标点: ${items.size}"

        // 清除旧标点
        mapView.clearMarkers()

        items.forEachIndexed { index, lm ->
            val markerType = landmarkTypeToMarkerType(lm.landmarkType)
            mapView.addMarker(SbMapMarker(
                id = "lm_${lm.id}",
                name = lm.name.ifEmpty { "" },
                x = lm.x, y = lm.y,
                type = markerType,
                color = SbMapMarker.defaultColorForType(markerType),
                angle = lm.theta,
                label = "${index + 1}"
            ))
        }
        mapView.invalidate()
    }

    // ═══ 找附近标点 ═══

    private fun findNearbyLandmark(wx: Double, wy: Double) =
        RobotManager.mapPoints.value.firstOrNull { lm ->
            val dx = lm.x - wx; val dy = lm.y - wy
            (dx * dx + dy * dy) < 0.25
        }

    // ═══ 标点操作弹窗 ═══

    private fun showLandmarkActionDialog(lm: com.subei.ros2grindmaster.data.model.LandmarkItem) {
        val options = arrayOf("导航到此标点", "编辑名称", "删除标点")
        android.app.AlertDialog.Builder(this)
            .setTitle("标点: ${lm.name}")
            .setItems(options) { _, which ->
                when (which) {
                    0 -> navigateToLandmark(lm)
                    1 -> editLandmarkName(lm)
                    2 -> deleteLandmark(lm)
                }
            }
            .show()
    }

    // ═══ 导航 ═══

    private fun navigateToLandmark(lm: com.subei.ros2grindmaster.data.model.LandmarkItem) {
        mapView.navGoalX = lm.x
        mapView.navGoalY = lm.y
        mapView.invalidate()
        RobotManager.sendMove(lm.x, lm.y, 0.0)
        CommonToast.show(this, "正在导航至: ${lm.name}")
    }

    // ═══ 编辑/删除 ═══

    private fun editLandmarkName(lm: com.subei.ros2grindmaster.data.model.LandmarkItem) {
        val intent = android.content.Intent(this, MapManageLandmarkEditActivity::class.java).apply {
            putExtra(MapManageLandmarkEditActivity.EXTRA_LANDMARK_ID, lm.id)
            putExtra(MapManageLandmarkEditActivity.EXTRA_LANDMARK_NAME, lm.name)
            putExtra(MapManageLandmarkEditActivity.EXTRA_LANDMARK_X, lm.x)
            putExtra(MapManageLandmarkEditActivity.EXTRA_LANDMARK_Y, lm.y)
            putExtra(MapManageLandmarkEditActivity.EXTRA_LANDMARK_THETA, lm.theta)
            putExtra(MapManageLandmarkEditActivity.EXTRA_LANDMARK_TYPE, lm.landmarkType)
        }
        renameLauncher.launch(intent)
    }

    private fun deleteLandmark(lm: com.subei.ros2grindmaster.data.model.LandmarkItem) {
        confirmDelete("确定删除标点「${lm.name}」吗？") {
            lifecycleScope.launch {
                val ok = this@MapManageLandmarkActivity.guardedOperation(
                    loadingMsg = "删除中...",
                    okText = "标点已删除",
                    actionName = "删除标点",
                ) {
                    val mapName = RobotManager.currentMapName.value ?: ""
                    RobotManager.apiClient?.deleteLandmark(mapName, lm.id).orThrow()
                    RobotManager.refreshMapData()
                }
                if (ok) loadMapAndRender()
            }
        }
    }

    // ═══ 添加标点 ═══

    private fun addLandmarkAtCurrentPos() {
        val mapName = RobotManager.currentMapName.value
        if (mapName.isNullOrEmpty()) {
            CommonToast.show(this@MapManageLandmarkActivity, "请先选择地图")
            return
        }
        val mapPose = RobotManager.realtimeData.value?.mapPose
        if (mapPose == null || !mapPose.available) {
            CommonToast.show(this@MapManageLandmarkActivity, "未获取到机器人地图坐标")
            return
        }
        val intent = android.content.Intent(this, MapManageLandmarkAddActivity::class.java).apply {
            putExtra(MapManageLandmarkAddActivity.EXTRA_X, mapPose.x)
            putExtra(MapManageLandmarkAddActivity.EXTRA_Y, mapPose.y)
        }
        addLauncher.launch(intent)
    }

    // ═══ 标点列表跳转 ═══

    private fun showLandmarkPicker() {
        val points = RobotManager.mapPoints.value
        if (points.isEmpty()) {
            CommonToast.show(this@MapManageLandmarkActivity, "暂无标点数据")
            return
        }
        startActivity(android.content.Intent(this, MapManageLandmarkListActivity::class.java))
    }

    override fun onDestroy() {
        ThemeManager.removeChangeListener(themeListener)
        mapView.onDestroy()
        super.onDestroy()
    }
}
