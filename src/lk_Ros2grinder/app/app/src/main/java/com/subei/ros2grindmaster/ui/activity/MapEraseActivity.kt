package com.subei.ros2grindmaster.ui.activity

import com.subei.ros2grindmaster.widget.dialog.SbConfirmDialog
import android.content.res.ColorStateList
import android.os.Bundle
import android.view.View
import android.widget.Button
import android.widget.CheckBox
import android.widget.ImageButton
import android.widget.TextView
import androidx.lifecycle.lifecycleScope
import com.google.android.material.button.MaterialButton
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseActivity
import com.subei.ros2grindmaster.network.api.ApiResult
import com.subei.ros2grindmaster.widget.dialog.common.CommonToast
import com.subei.ros2grindmaster.widget.dialog.withLoading
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.maperase.MapEraseEditorView
import com.subei.ros2grindmaster.widget.sbMapCommon.model.SbGridMapData
import kotlinx.coroutines.launch

/**
 * 地图改图：擦除障碍 / 画线设置障碍。
 * 针对"当前地图"加载栅格底图，三种模式：
 *  - 擦除：按住拖动，圆形橡皮滑过的障碍即时消失；
 *  - 障碍：按住拖动，像画笔一样沿轨迹画出 1 格宽连续障碍线；
 *  - 移动：单指平移看地图。
 * 提交时把"被擦格子→erase shapes"、"被涂格子→paint_rects" 一次写到
 * /map/erase（后端自动备份原图）。双指缩放/移动，撤销按段。
 */
class MapEraseActivity : BaseActivity() {

    private lateinit var editorView: MapEraseEditorView
    private lateinit var tvShapeSummary: TextView
    private lateinit var tvBrushSize: TextView
    private lateinit var brushSizeBar: View
    private lateinit var btnModeErase: MaterialButton
    private lateinit var btnModeMove: MaterialButton
    private lateinit var btnModePaint: MaterialButton
    private lateinit var btnBrushSmaller: Button
    private lateinit var btnBrushBigger: Button
    private lateinit var btnUndo: Button
    private lateinit var btnClearShapes: Button
    private lateinit var btnZoomOut: ImageButton
    private lateinit var btnZoomIn: ImageButton
    private lateinit var cbEraseUnknown: CheckBox
    private lateinit var btnSubmitErase: Button

    /** 当前操作模式（对应 MapEraseEditorView.TOOL_*） */
    private var toolMode = MapEraseEditorView.TOOL_ERASE

    private var currentMapName: String? = null
    private var mapLoaded = false

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_map_erase)

        setupTopBar("地图改图")

        editorView = findViewById(R.id.editorView)
        tvShapeSummary = findViewById(R.id.tvShapeSummary)
        tvBrushSize = findViewById(R.id.tvBrushSize)
        brushSizeBar = findViewById(R.id.brushSizeBar)
        btnBrushSmaller = findViewById(R.id.btnBrushSmaller)
        btnBrushBigger = findViewById(R.id.btnBrushBigger)
        btnUndo = findViewById(R.id.btnUndo)
        btnClearShapes = findViewById(R.id.btnClearShapes)
        btnZoomOut = findViewById(R.id.btnZoomOut)
        btnZoomIn = findViewById(R.id.btnZoomIn)
        btnModeMove = findViewById(R.id.btnModeMove)
        btnModeErase = findViewById(R.id.btnModeErase)
        btnModePaint = findViewById(R.id.btnModePaint)
        cbEraseUnknown = findViewById(R.id.cbEraseUnknown)
        btnSubmitErase = findViewById(R.id.btnSubmitErase)

        editorView.listener = object : MapEraseEditorView.Listener {
            override fun onMapLoaded(ok: Boolean, message: String?) {
                mapLoaded = ok
                if (!ok) {
                    CommonToast.show(this@MapEraseActivity, message ?: "地图加载失败")
                }
                updateSummary()
                updateSubmitState()
            }

            override fun onChanged(erasedCells: Int, paintedCells: Int, canUndo: Boolean) {
                updateSummary()
                updateSubmitState()
            }
        }

        btnZoomOut.setOnClickListener { editorView.zoomBy(1f / 1.5f) }
        btnZoomIn.setOnClickListener { editorView.zoomBy(1.5f) }
        btnBrushSmaller.setOnClickListener { changeBrushSize(-1) }
        btnBrushBigger.setOnClickListener { changeBrushSize(1) }
        btnUndo.setOnClickListener {
            if (!editorView.undo()) CommonToast.show(this, "没有可撤销的改动")
        }
        btnClearShapes.setOnClickListener { editorView.clearAll() }

        btnModeMove.setOnClickListener { selectMode(MapEraseEditorView.TOOL_MOVE) }
        btnModeErase.setOnClickListener { selectMode(MapEraseEditorView.TOOL_ERASE) }
        btnModePaint.setOnClickListener { selectMode(MapEraseEditorView.TOOL_PAINT) }

        cbEraseUnknown.setOnCheckedChangeListener { _, checked ->
            editorView.setEraseUnknown(checked)
        }

        btnSubmitErase.setOnClickListener { onSubmitErase() }

        updateBrushLabel()
        selectMode(MapEraseEditorView.TOOL_ERASE) // 默认擦除模式，同步按钮高亮与提示
        updateSubmitState()
        ensureMapLoaded()
    }

    override fun onDestroy() {
        editorView.listener = null
        editorView.release()
        super.onDestroy()
    }

    // ═══════════════════════════════════════════════════════════
    //  橡皮大小
    // ═══════════════════════════════════════════════════════════

    private fun changeBrushSize(dir: Int) {
        val d = editorView.brushDiameterMeters +
            dir * MapEraseEditorView.BRUSH_STEP_M
        editorView.setBrushDiameterMeters(d)
        updateBrushLabel()
    }

    private fun updateBrushLabel() {
        tvBrushSize.text = "${formatMeters(editorView.brushDiameterMeters)}"
    }

    private fun formatMeters(d: Float): String {
        val v = (Math.round(d * 10) / 10.0)
        return if (v == v.toLong().toDouble()) "${v.toInt()}m" else "${v}m"
    }

    // ═══════════════════════════════════════════════════════════
    //  模式切换（移动 / 擦除 / 设置障碍）
    // ═══════════════════════════════════════════════════════════

    private fun selectMode(mode: Int) {
        toolMode = mode
        editorView.setToolMode(mode)
        refreshModeUi()
        // 没有任何改动时，底部提示随模式变化
        if (editorView.eraseCellCount == 0 && editorView.paintCellCount == 0) {
            updateSummary()
        }
    }

    /** 高亮当前模式按钮：激活=该模式语义色描边+文字，未激活=次要文字色 */
    private fun refreshModeUi() {
        val c = ThemeManager.currentColors
        val idle = ColorStateList.valueOf(c.textSecondary)
        fun refresh(btn: MaterialButton, active: Boolean, accent: Int) {
            val color = ColorStateList.valueOf(accent)
            btn.strokeColor = if (active) color else idle
            btn.setTextColor(if (active) accent else c.textSecondary)
        }
        refresh(btnModeMove, toolMode == MapEraseEditorView.TOOL_MOVE, c.accentCyan)
        refresh(btnModeErase, toolMode == MapEraseEditorView.TOOL_ERASE, c.accentCyan)
        refresh(btnModePaint, toolMode == MapEraseEditorView.TOOL_PAINT, c.accentRed)
        // 笔刷大小只对橡皮擦有效；障碍是 1 格宽画线，移动模式不改图
        brushSizeBar.visibility =
            if (toolMode == MapEraseEditorView.TOOL_ERASE) View.VISIBLE else View.GONE
    }

    private fun modeHint(): String = when (toolMode) {
        MapEraseEditorView.TOOL_MOVE -> "移动模式：单指拖动平移地图，双指缩放"
        MapEraseEditorView.TOOL_PAINT -> "障碍模式：按住拖动像画线一样画出障碍（1 格宽连续线，未知区也可涂），双指缩放/移动"
        else -> "擦除模式：按住拖动擦除障碍，双指缩放/移动"
    }

    // ═══════════════════════════════════════════════════════════
    //  状态汇总 / 地图加载 / 提交
    // ═══════════════════════════════════════════════════════════

    private fun updateSummary() {
        val e = editorView.eraseCellCount
        val p = editorView.paintCellCount
        tvShapeSummary.text = when {
            e > 0 && p > 0 -> "擦除 $e 格、设置障碍 $p 格${undoTip()}"
            e > 0 -> "已擦除 $e 个格子${undoTip()}"
            p > 0 -> "已设置障碍 $p 个格子${undoTip()}"
            else -> modeHint()
        }
    }

    private fun undoTip(): String =
        if (editorView.canUndo) "，可撤销" else ""

    private fun updateSubmitState() {
        val ready = mapLoaded && currentMapName != null &&
            (editorView.eraseCellCount > 0 || editorView.paintCellCount > 0)
        btnSubmitErase.isEnabled = ready
    }

    // ── 地图加载（只操作"当前地图"，不支持在编辑页切换）──

    private fun ensureMapLoaded() {
        lifecycleScope.launch {
            val name = RobotManager.currentMapName.value
            if (name.isNullOrEmpty()) {
                CommonToast.show(this@MapEraseActivity, "请先返回地图页选中一张地图")
                finish()
                return@launch
            }
            currentMapName = name
            mapLoaded = false
            updateSubmitState()

            var grid: SbGridMapData? = null
            withLoading("加载地图中...") {
                grid = RobotManager.getMapGrid(name)
            }
            editorView.loadGrid(grid)
        }
    }

    private fun onSubmitErase() {
        val name = currentMapName ?: return
        val shapes = editorView.buildShapesBody()
        val paintRects = editorView.buildPaintRectsBody()
        if (shapes.isEmpty() && paintRects.isEmpty()) return
        // 涂障恒可落在未知格上（未知→障碍是更保守的改法），此时必须把 erase_unknown 带上，
        // 否则后端会跳过未知格 → 预览涂上了、保存后却没涂
        val eraseUnknown = cbEraseUnknown.isChecked || editorView.paintTouchedUnknown()
        val unknownTip = if (eraseUnknown) "（含未知区域）" else ""

        val parts = ArrayList<String>()
        if (shapes.isNotEmpty()) parts.add("擦除 ${editorView.eraseCellCount} 个障碍格")
        if (paintRects.isNotEmpty()) parts.add("把 ${editorView.paintCellCount} 个格子设置成障碍")
        val summary = parts.joinToString("、")

        SbConfirmDialog.show(
            context = this,
            title = "提交地图改动",
            message = "将在地图「$name」$unknownTip 上：$summary。" +
                "写入前会自动备份原图。是否继续？",
            confirmText = "提交改动"
        ) { doErase(name, shapes, paintRects, eraseUnknown) }
    }

    private fun doErase(
        name: String,
        shapes: List<LinkedHashMap<String, Any>>,
        paintRects: List<LinkedHashMap<String, Any>>,
        eraseUnknown: Boolean
    ) {
        lifecycleScope.launch {
            var result: ApiResult<com.subei.ros2grindmaster.data.model.ApiResponse>? = null
            withLoading("提交中...") {
                result = RobotManager.apiClient?.eraseMap(name, shapes, paintRects, eraseUnknown)
            }
            val res = result
            when (res) {
                is ApiResult.Success -> {
                    // 让其他界面下次取到最新栅格
                    RobotManager.clearMapGridCache(name)
                    if (name == RobotManager.currentMapName.value) {
                        RobotManager.fetchAllMapData(name)
                    }
                    val msg = res.data.message.ifEmpty { "地图已更新" }
                    CommonToast.show(this@MapEraseActivity, msg)
                    finish()
                }
                is ApiResult.Error ->
                    CommonToast.show(this@MapEraseActivity, "提交失败: ${res.message}")
                null ->
                    CommonToast.show(this@MapEraseActivity, "提交失败: 未连接机器人")
            }
        }
    }
}
