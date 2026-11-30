package com.subei.ros2grindmaster.ui.activity

import com.subei.ros2grindmaster.widget.common.MetricRowView
import android.os.Bundle
import android.content.Intent
import android.view.View
import android.widget.LinearLayout
import android.widget.TextView
import com.subei.ros2grindmaster.widget.dialog.common.CommonToast
import com.subei.ros2grindmaster.widget.dialog.common.resolveThemeColor
import androidx.lifecycle.lifecycleScope
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseActivity
import com.subei.ros2grindmaster.data.model.CornerPoint
import com.subei.ros2grindmaster.data.model.MapBoundaryData
import com.subei.ros2grindmaster.network.api.ApiResult
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.manager.applyMapTheme
import com.google.android.material.button.MaterialButton
import com.subei.ros2grindmaster.widget.util.dp
import com.subei.ros2grindmaster.widget.util.withAlphaFraction
import com.subei.ros2grindmaster.widget.sbMapCommon.container.SbMapHostContainer
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapArea
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapMarker
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapMode
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMarkerType
import kotlinx.coroutines.launch

class RobotMapBoundaryActivity : BaseActivity() {

    private lateinit var tvMapNameRow: MetricRowView
    private lateinit var tvCreateTimeRow: MetricRowView
    private lateinit var tvDescriptionRow: MetricRowView
    private lateinit var tvWidth: TextView
    private lateinit var tvHeight: TextView
    private lateinit var tvArea: TextView
    private lateinit var tvResolutionRow: MetricRowView
    private lateinit var tvOriginRow: MetricRowView
    private lateinit var tvCornerBL: TextView
    private lateinit var tvCornerBR: TextView
    private lateinit var tvCornerTL: TextView
    private lateinit var tvCornerTR: TextView
    private lateinit var tvPositionRow: MetricRowView
    private lateinit var tvOrientationRow: MetricRowView
    private lateinit var llPointCloud: LinearLayout
    private lateinit var tvSummaryArea: TextView
    private lateinit var tvSummaryCoverage: TextView
    private lateinit var mapContainer: SbMapHostContainer
    private lateinit var btnViewPointCloud3D: MaterialButton
    private var loadedMapName: String = ""

    /** 主题变化监听器：统一地图配色随主题深浅 */
    private val themeListener: () -> Unit = {
        mapContainer.applyMapTheme()
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_robot_map_boundary)

        setupTopBar("地图边界信息")

        initViews()
        initMapPreview()
        ThemeManager.addChangeListener(themeListener)
        loadBoundaryData()
    }

    /** 地图预览组件：地图管理模式，不显示机器人 */
    private fun initMapPreview() {
        mapContainer.mode = SbMapMode.MAP_MANAGEMENT
        mapContainer.showZoomToolbar = true
        mapContainer.showRobot = false
        mapContainer.applyMapTheme()
    }

    override fun onResume() {
        super.onResume()
        mapContainer.onResume()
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

    private fun initViews() {
        tvMapNameRow = findViewById(R.id.tvMapNameRow)
        tvCreateTimeRow = findViewById(R.id.tvCreateTimeRow)
        tvDescriptionRow = findViewById(R.id.tvDescriptionRow)
        tvWidth = findViewById(R.id.tvWidth)
        tvHeight = findViewById(R.id.tvHeight)
        tvArea = findViewById(R.id.tvArea)
        tvResolutionRow = findViewById(R.id.tvResolutionRow)
        tvOriginRow = findViewById(R.id.tvOriginRow)
        tvCornerBL = findViewById(R.id.tvCornerBL)
        tvCornerBR = findViewById(R.id.tvCornerBR)
        tvCornerTL = findViewById(R.id.tvCornerTL)
        tvCornerTR = findViewById(R.id.tvCornerTR)
        tvPositionRow = findViewById(R.id.tvPositionRow)
        tvOrientationRow = findViewById(R.id.tvOrientationRow)
        llPointCloud = findViewById(R.id.llPointCloud)
        tvSummaryArea = findViewById(R.id.tvSummaryArea)
        tvSummaryCoverage = findViewById(R.id.tvSummaryCoverage)
        mapContainer = findViewById(R.id.mapContainer)
        btnViewPointCloud3D = findViewById(R.id.btnViewPointCloud3D)
        btnViewPointCloud3D.setOnClickListener {
            val mapName = loadedMapName.ifBlank { RobotManager.currentMapName.value.orEmpty() }
            if (mapName.isBlank()) {
                CommonToast.show(this, "未选择地图")
                return@setOnClickListener
            }
            startActivity(Intent(this, PointCloudPreviewActivity::class.java).putExtra(
                PointCloudPreviewActivity.EXTRA_MAP_NAME, mapName
            ))
        }
    }

    private fun loadBoundaryData() {
        lifecycleScope.launch {
            try {
                val mapName = RobotManager.currentMapName.value
                android.util.Log.d("MapBoundary", "加载地图边界信息, mapName=$mapName")
                val result = RobotManager.apiClient?.fetchMapBoundary(mapName)
                if (result != null) {
                    when (result) {
                        is ApiResult.Success -> renderBoundaryData(result.data)
                        is ApiResult.Error -> CommonToast.show(this@RobotMapBoundaryActivity, result.message)
                    }
                } else {
                    CommonToast.show(this@RobotMapBoundaryActivity, "获取地图边界信息失败")
                }
            } catch (e: Exception) {
                android.util.Log.e("MapBoundary", "加载地图边界信息异常: ${e.message}")
                CommonToast.show(this@RobotMapBoundaryActivity, "加载地图边界信息异常: ${e.message}")
            }
        }
    }

    private fun renderBoundaryData(data: MapBoundaryData) {
        loadedMapName = data.mapName.ifBlank { RobotManager.currentMapName.value.orEmpty() }
        tvMapNameRow.setValue(data.mapName)
        tvCreateTimeRow.setValue(data.createTime)
        tvDescriptionRow.setValue(data.description.ifEmpty { "无描述" })

        data.dimensions?.let { dim ->
            tvWidth.text = "${dim.widthM} m"
            tvHeight.text = "${dim.heightM} m"
            tvArea.text = "${dim.areaM2} m²"
        }

        data.mapInfo?.let { info ->
            tvResolutionRow.setValue("${info.resolution} m/像素")
            tvOriginRow.setValue("(${info.originX}, ${info.originY})")
        }

        renderCorners(data.boundaryCorners)

        data.startPose?.let { pose ->
            pose.position?.let { pos ->
                tvPositionRow.setValue("(${pos.x}, ${pos.y}, ${pos.z})")
            }
            pose.orientation?.let { orient ->
                tvOrientationRow.setValue("(${orient.qx}, ${orient.qy}, ${orient.qz}, ${orient.qw})")
            }
        } ?: run {
            tvPositionRow.setValue("无")
            tvOrientationRow.setValue("无")
        }

        renderPointCloud(data.pointCloudFiles)

        data.summary?.let { summary ->
            tvSummaryArea.text = "总面积: ${summary.totalArea}"
            tvSummaryCoverage.text = "覆盖范围: ${summary.coverage}"
        }

        renderBoundaryPreview(data)
    }

    /** 地图预览：加载栅格地图并叠加边界多边形 / 中心点 / 起始位姿 */
    private fun renderBoundaryPreview(data: MapBoundaryData) {
        val mapName = data.mapName.ifBlank { RobotManager.currentMapName.value } ?: return
        lifecycleScope.launch {
            val grid = runCatching { RobotManager.getMapGrid(mapName) }.getOrNull()
            if (grid == null || isFinishing || isDestroyed) return@launch
            mapContainer.setMapData(grid)

            // 边界多边形：按 BL → BR → TR → TL 顺序闭合
            val cornerMap = mutableMapOf<String, CornerPoint>()
            data.boundaryCorners.forEach { cornerMap[it.position] = it }
            val boundaryOrder = listOf("bottom_left", "bottom_right", "top_right", "top_left")
            val polygon = boundaryOrder.mapNotNull { cornerMap[it]?.let { c -> c.x to c.y } }
            if (polygon.size >= 3) {
                val boundaryColor = resolveThemeColor(this@RobotMapBoundaryActivity, R.attr.sb_accent_cyan)
                mapContainer.addArea(
                    SbMapArea(
                        id = "map_boundary",
                        name = "地图边界",
                        points = polygon + polygon.first(),
                        type = "CUSTOM",
                        color = boundaryColor,
                        fillColor = boundaryColor.withAlphaFraction(0.2f)
                    )
                )
            }

            // 中心点
            data.centerPoint?.let { cp ->
                if (cp.x != 0.0 || cp.y != 0.0) {
                    mapContainer.addMarker(
                        SbMapMarker(
                            id = "map_center",
                            name = "中心点",
                            x = cp.x, y = cp.y,
                            type = SbMarkerType.START,
                            label = "中心"
                        )
                    )
                }
            }

            // 起始位姿
            data.startPose?.position?.let { pos ->
                if (pos.x != 0.0 || pos.y != 0.0) {
                    mapContainer.addMarker(
                        SbMapMarker(
                            id = "map_start_pose",
                            name = "起始位姿",
                            x = pos.x, y = pos.y,
                            type = SbMarkerType.START,
                            label = "起点"
                        )
                    )
                }
            }
        }
    }

    private fun renderCorners(corners: List<CornerPoint>) {
        val cornerMap = mutableMapOf<String, CornerPoint>()
        corners.forEach { cornerMap[it.position] = it }

        cornerMap["bottom_left"]?.let { tvCornerBL.text = "(${it.x}, ${it.y})" }
        cornerMap["bottom_right"]?.let { tvCornerBR.text = "(${it.x}, ${it.y})" }
        cornerMap["top_left"]?.let { tvCornerTL.text = "(${it.x}, ${it.y})" }
        cornerMap["top_right"]?.let { tvCornerTR.text = "(${it.x}, ${it.y})" }
    }

    private fun renderPointCloud(files: List<com.subei.ros2grindmaster.data.model.PointCloudFile>) {
        llPointCloud.removeAllViews()
        if (files.isEmpty()) {
            val emptyView = TextView(this)
            emptyView.text = "暂无点云文件"
            emptyView.setTextColor(ThemeManager.currentColors.textDim)
            emptyView.gravity = android.view.Gravity.CENTER
            emptyView.setPadding(dp(16), dp(16), dp(16), dp(16))
            llPointCloud.addView(emptyView)
        } else {
            files.forEach { file ->
                val itemLayout = LinearLayout(this)
                itemLayout.orientation = LinearLayout.HORIZONTAL
                itemLayout.gravity = android.view.Gravity.CENTER_VERTICAL
                itemLayout.setPadding(0, dp(8), 0, dp(8))

                val nameView = TextView(this)
                nameView.text = file.name
                nameView.setTextColor(ThemeManager.currentColors.textPrimary)
                nameView.layoutParams = LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f)

                val typeView = TextView(this)
                typeView.text = file.type
                typeView.setTextColor(ThemeManager.currentColors.textDim)
                typeView.textSize = 12f

                itemLayout.addView(nameView)
                itemLayout.addView(typeView)
                llPointCloud.addView(itemLayout)
            }
        }
    }
}
