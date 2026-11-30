package com.subei.ros2grindmaster.ui.activity

import android.content.Intent
import android.os.Bundle
import android.view.View
import android.widget.Button
import android.widget.TextView
import androidx.activity.result.contract.ActivityResultContracts
import androidx.lifecycle.lifecycleScope
import com.subei.ros2grindmaster.widget.util.collectWhileStarted
import com.subei.ros2grindmaster.widget.util.displayPose
import com.google.gson.Gson
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseActivity
import com.subei.ros2grindmaster.network.api.ApiResult
import com.subei.ros2grindmaster.widget.dialog.common.CommonToast
import com.subei.ros2grindmaster.widget.dialog.ActionFailDialog
import com.subei.ros2grindmaster.widget.dialog.OperationFailedException
import com.subei.ros2grindmaster.widget.dialog.guardedOperation
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.manager.applyMapTheme
import com.subei.ros2grindmaster.widget.sbMapCommon.container.SbMapHostContainer
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapArea
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbMapMode
import com.subei.ros2grindmaster.widget.sbMapCommon.ui.MapAreaEditor
import com.subei.ros2grindmaster.widget.sbMapCommon.utils.MapAreaUtils
import com.subei.sbtools.common.LogUtils
import kotlinx.coroutines.launch

/**
 * 区域管理独立页面
 */
class MapManageAreaActivity : BaseActivity() {

    private lateinit var mapContainer: SbMapHostContainer
    private lateinit var tvMapInfo: TextView
    private lateinit var tvAreaCount: TextView
    private lateinit var btnDrawArea: Button
    private lateinit var btnDrawRect: Button
    private lateinit var btnDeleteArea: Button
    private lateinit var btnRefresh: Button

    // 主操作按钮行（绘制/调整时整行隐藏）
    private lateinit var mainButtonRow: View

    // 区域绘制栏
    private lateinit var areaDrawingBar: View
    private lateinit var themeListener: () -> Unit
    private lateinit var tvAreaDrawingHint: TextView
    private lateinit var tvAreaPointCount: TextView
    private lateinit var btnAreaUndo: Button
    private lateinit var btnAreaCancel: Button
    private lateinit var btnAreaFinish: Button

    private lateinit var areaEditor: MapAreaEditor

    // 调整已有区域范围时的目标区域（null 表示当前是新建区域绘制）
    private var editingAreaId: String? = null
    private var editingAreaName: String = ""
    private var editingAreaType: String = "CUSTOM"

    private val createAreaLauncher = registerForActivityResult(
        ActivityResultContracts.StartActivityForResult()
    ) { result ->
        if (result.resultCode == RESULT_OK) {
            loadData()
            exitAreaDrawingMode()
        }
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_map_manage_area)

        setupTopBar("区域管理")

        mapContainer = findViewById<SbMapHostContainer>(R.id.areaMapView)
        mapContainer.mode = SbMapMode.NAVIGATION
        mapContainer.showZoomToolbar = true
        mapContainer.showRobot = true
        mapContainer.applyMapTheme()
        themeListener = { mapContainer.applyMapTheme() }
        ThemeManager.addChangeListener(themeListener)

        areaEditor = MapAreaEditor(mapContainer)

        tvMapInfo = findViewById(R.id.tvMapInfo)
        tvAreaCount = findViewById(R.id.tvAreaCount)
        btnDrawArea = findViewById(R.id.btnDrawArea)
        btnDrawRect = findViewById(R.id.btnDrawRect)
        btnDeleteArea = findViewById(R.id.btnDeleteArea)
        btnRefresh = findViewById(R.id.btnRefreshArea)

        mainButtonRow = findViewById(R.id.mainButtonRow)
        areaDrawingBar = findViewById(R.id.areaDrawingBar)
        tvAreaDrawingHint = findViewById(R.id.tvAreaDrawingHint)
        tvAreaPointCount = findViewById(R.id.tvAreaPointCount)
        btnAreaUndo = findViewById(R.id.btnAreaUndo)
        btnAreaCancel = findViewById(R.id.btnAreaCancel)
        btnAreaFinish = findViewById(R.id.btnAreaFinish)

        btnRefresh.setOnClickListener { onRefresh() }
        btnDrawArea.setOnClickListener { onStartAreaDraw(MapAreaEditor.DrawMode.POLYGON) }
        btnDrawRect.setOnClickListener { onStartAreaDraw(MapAreaEditor.DrawMode.RECT) }
        btnDeleteArea.setOnClickListener { onOpenAreaList() }

        btnAreaFinish.setOnClickListener { onFinishAreaDraw() }
        btnAreaCancel.setOnClickListener { onCancelAreaDraw() }
        btnAreaUndo.setOnClickListener { onUndoAreaPoint() }

        // 顶点数随绘制/拖动实时变化（矩形框选、拖角点等路径不经过点击事件，必须靠回调驱动）
        areaEditor.onPointsChanged = {
            val text = "${areaEditor.pointCount} 个顶点"
            if (tvAreaPointCount.text != text) tvAreaPointCount.text = text
            // 拖顶点/拖手柄改的是「整体」状态，提示文案也要跟着刷新（同样不经过点击事件）
            if (areaEditor.isDrawing && editingAreaId != null) {
                val hint = currentResizeHint()
                if (tvAreaDrawingHint.text != hint) tvAreaDrawingHint.text = hint
            }
        }

        // 地图点击收集顶点
        mapContainer.onMapClicked = { wx, wy ->
            if (areaEditor.isDrawing) {
                mapContainer.post {
                    val worldX = wx.toDouble()
                    val worldY = wy.toDouble()
                    if (editingAreaId != null) {
                        // 调整已有区域：点顶点选中 → 再点地图任意位置即移动该顶点（移动后自动取消选中）
                        // 选中状态下点击一律按「移动」处理，不再重复做顶点命中，避免小区域里点不动
                        val selected = areaEditor.selectedIndex
                        if (selected >= 0) {
                            areaEditor.moveVertex(selected, worldX, worldY)
                            areaEditor.clearSelection()
                        } else {
                            val hit = areaEditor.findVertexNear(worldX, worldY)
                            if (hit >= 0) areaEditor.selectVertex(hit)
                            else areaEditor.addPoint(worldX, worldY)
                        }
                        tvAreaDrawingHint.text = currentResizeHint()
                    } else {
                        // 矩形模式由拖拽框选生成顶点，此处点击被编辑器忽略
                        areaEditor.addPoint(worldX, worldY)
                    }
                }
            } else {
                // 点已有区域直接进入调整模式（删除入口在「区域列表」里）
                findNearbyArea(wx.toDouble(), wy.toDouble())?.let { startAreaResize(it) }
            }
        }

        // 实时机器人位置
        RobotManager.realtimeData.collectWhileStarted(this) { data ->
            val pose = data.displayPose() ?: return@collectWhileStarted
            mapContainer.robotX = pose.x; mapContainer.robotY = pose.y; mapContainer.robotAngle = pose.yaw
        }

        loadData()
    }

    override fun onResume() {
        super.onResume()
        if (!RobotManager.isConnected) RobotManager.connect()
        mapContainer.onResume()
    }

    override fun onPause() {
        super.onPause()
        mapContainer.onPause()
    }

    // ═══ 绘制区域 ═══

    private fun onStartAreaDraw(mode: MapAreaEditor.DrawMode) {
        editingAreaId = null
        editingAreaName = ""
        editingAreaType = "CUSTOM"
        areaEditor.startDrawing(mode)
        mainButtonRow.visibility = View.GONE
        areaDrawingBar.visibility = View.VISIBLE
        tvAreaDrawingHint.text = drawingHint(mode)
    }

    /** 新建绘制模式对应的操作提示（画满 3 点后与调整模式一样会出现整体操作手柄） */
    private fun drawingHint(mode: MapAreaEditor.DrawMode): String = when (mode) {
        MapAreaEditor.DrawMode.RECT -> "● 按住地图拖拽框选矩形，框好后可拖四周手柄整体缩放"
        MapAreaEditor.DrawMode.POLYGON -> "● 点击地图加顶点 / 拖边中点加密，满 3 点后可拖四周手柄整体缩放"
    }

    /** 进入已有区域的「调整范围」模式：以原顶点为初始多边形，可选中顶点后点击地图移动 */
    private fun startAreaResize(area: Map<String, Any>) {
        val areaId = area["id"]?.toString() ?: return
        val points = MapAreaUtils.parseAreaPoints(area["points"] as? List<*>)
        if (points.size < MapAreaEditor.MIN_POINTS) {
            CommonToast.show(this, "区域顶点不足，无法调整")
            return
        }
        editingAreaId = areaId
        editingAreaName = area["name"]?.toString() ?: "未命名"
        editingAreaType = MapAreaUtils.normalizeAreaType(area["type"])
        // 隐藏被编辑区域，避免与实时预览多边形重叠
        renderAreas(RobotManager.mapAreas.value.filterNot { it["id"]?.toString() == areaId })
        areaEditor.startEditing(points)
        mainButtonRow.visibility = View.GONE
        areaDrawingBar.visibility = View.VISIBLE
        tvAreaDrawingHint.text = currentResizeHint()
    }

    /** 调整模式下的操作提示文本（随选中状态变化） */
    private fun currentResizeHint(): String {
        val index = areaEditor.selectedIndex
        return if (index >= 0) "● 已选中顶点 ${index + 1}，点击新位置移动"
        else "● 拖顶点/边中点微调，左手柄整体移动，右手柄左右改长，下手柄上下改宽，上手柄旋转"
    }

    private fun onFinishAreaDraw() {
        if (!areaEditor.canFinish()) {
            CommonToast.show(
                this,
                if (areaEditor.drawMode == MapAreaEditor.DrawMode.RECT) "请按住地图拖拽框选一个矩形"
                else "至少需要 3 个顶点才能构成区域"
            )
            return
        }
        val points = areaEditor.getPoints()
        val areaId = editingAreaId
        if (areaId != null) {
            onSaveAreaResize(areaId, points)
            return
        }
        val pointsJson = Gson().toJson(points.map { listOf(it.first, it.second) })
        val intent = Intent(this, MapManageAreaEditActivity::class.java)
        intent.putExtra(MapManageAreaEditActivity.EXTRA_POINTS_JSON, pointsJson)
        createAreaLauncher.launch(intent)
    }

    /** 保存调整后的区域范围（名称/类型保持不变） */
    private fun onSaveAreaResize(areaId: String, points: List<Pair<Double, Double>>) {
        val pointsJson = points.map { listOf(it.first, it.second) }
        lifecycleScope.launch {
            val ok = this@MapManageAreaActivity.guardedOperation(
                loadingMsg = "保存中...",
                okText = "区域范围已更新",
                actionName = "保存区域",
            ) {
                val (saved, msg) = RobotManager.updateMapArea(areaId, editingAreaName, editingAreaType, pointsJson)
                if (!saved) {
                    throw OperationFailedException(message = msg)
                }
            }
            if (ok) {
                exitAreaDrawingMode()
                loadData()
            }
        }
    }

    private fun onCancelAreaDraw() {
        if (!areaEditor.isDrawing) return
        exitAreaDrawingMode()
    }

    private fun onUndoAreaPoint() {
        // 顶点数由 onPointsChanged 回调刷新，这里只需同步调整模式的提示
        if (areaEditor.undoLastPoint() && editingAreaId != null) {
            tvAreaDrawingHint.text = currentResizeHint()
        }
    }

    // ═══ 区域列表 ═══

    private fun onOpenAreaList() {
        startActivity(Intent(this, MapManageAreaListActivity::class.java))
    }

    private fun exitAreaDrawingMode() {
        areaEditor.cancelDrawing()
        areaDrawingBar.visibility = View.GONE
        mainButtonRow.visibility = View.VISIBLE
        tvAreaDrawingHint.text = "● 点击地图加顶点 / 拖边中点加密"
        editingAreaId = null
        editingAreaName = ""
        editingAreaType = "CUSTOM"
        // 恢复调整期间隐藏的区域
        renderAreas(RobotManager.mapAreas.value)
    }

    // ═══ 点击区域 ═══

    private fun findNearbyArea(wx: Double, wy: Double): Map<String, Any>? {
        return MapAreaUtils.findAreaAtPoint(wx, wy, RobotManager.mapAreas.value)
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
                    // 加载栅格地图
                    try {
                        val grid = RobotManager.getMapGrid(mapName)
                        if (grid != null) {
                            runOnUiThread { if (isFinishing || isDestroyed) return@runOnUiThread; mapContainer.setMapData(grid) }
                        }
                    } catch (_: Exception) {}

                    // 加载区域
                    try {
                        val result = RobotManager.apiClient?.fetchMapAreas(mapName)
                        val areas = when (result) {
                            is ApiResult.Success -> result.data ?: emptyList()
                            else -> {
                                success = false
                                errorMsg = result?.message ?: "获取区域失败"
                                emptyList()
                            }
                        }
                        runOnUiThread {
                            if (isFinishing || isDestroyed) return@runOnUiThread
                            tvAreaCount.text = "区域: ${areas.size}"
                            renderAreas(areas)
                        }
                    } catch (e: Exception) {
                        success = false
                        errorMsg = e.message ?: "加载异常"
                    }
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
                        CommonToast.show(this@MapManageAreaActivity, "刷新完成")
                    } else {
                        ActionFailDialog.show(this@MapManageAreaActivity, errorMsg, "刷新失败")
                    }
                }
            }
        }
    }

    // ═══ 加载数据 ═══

    private fun loadData() {
        lifecycleScope.launch {
            val mapName = RobotManager.currentMapName.value
            runOnUiThread { if (isFinishing || isDestroyed) return@runOnUiThread; tvMapInfo.text = "地图: ${RobotManager.formattedMapName}" }
            if (mapName == null) return@launch

            // 加载栅格地图（优先使用 RobotManager 缓存，避免重复下载）
            try {
                val grid = RobotManager.getMapGrid(mapName)
                if (grid != null) {
                    runOnUiThread { if (isFinishing || isDestroyed) return@runOnUiThread; mapContainer.setMapData(grid) }
                }
            } catch (_: Exception) {}

            // 加载区域并渲染
            try {
                val result = RobotManager.apiClient?.fetchMapAreas(mapName)
                val areas = when (result) {
                    is ApiResult.Success -> result.data ?: emptyList()
                    else -> emptyList()
                }
                runOnUiThread {
                    if (isFinishing || isDestroyed) return@runOnUiThread
                    tvAreaCount.text = "区域: ${areas.size}"
                    renderAreas(areas)
                }
            } catch (_: Exception) {}
        }
    }

    // ═══ 渲染区域多边形 ═══

    private fun renderAreas(areas: List<Map<String, Any>>) {
        mapContainer.clearAreas()
        areas.forEach { area ->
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

    override fun onDestroy() {
        ThemeManager.removeChangeListener(themeListener)
        mapContainer.onDestroy()
        super.onDestroy()
    }
}
