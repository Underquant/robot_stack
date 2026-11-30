package com.subei.ros2grindmaster.ui.activity

import android.os.Bundle
import android.view.View
import android.widget.LinearLayout
import android.widget.TextView
import android.widget.Toast
import androidx.activity.result.contract.ActivityResultContracts
import androidx.lifecycle.lifecycleScope
import com.subei.ros2grindmaster.widget.util.collectWhileStarted
import com.subei.ros2grindmaster.widget.util.applyListEntrance
import androidx.recyclerview.widget.LinearLayoutManager
import androidx.recyclerview.widget.RecyclerView
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseActivity
import com.subei.ros2grindmaster.data.model.LandmarkItem
import com.subei.ros2grindmaster.utils.Fmt
import com.subei.ros2grindmaster.widget.dialog.guardedOperation
import com.subei.ros2grindmaster.widget.dialog.orThrow
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.ros2grindmaster.widget.util.confirmDelete
import com.subei.ros2grindmaster.ui.adapter.MapLandmarkListAdapter
import kotlinx.coroutines.launch
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.withContext

/**
 * 标点列表独立页面
 *
 * 展示当前地图所有标点，支持编辑、删除操作。
 * 从 [MapManageLandmarkActivity] 的「管理标点」按钮跳转进入。
 */
class MapManageLandmarkListActivity : BaseActivity() {

    private lateinit var rvList: RecyclerView
    private lateinit var tvTotal: TextView
    private lateinit var tvMap: TextView
    private lateinit var llEmpty: LinearLayout

    private lateinit var adapter: MapLandmarkListAdapter

    private val renameLauncher = registerForActivityResult(
        ActivityResultContracts.StartActivityForResult()
    ) { result ->
        if (result.resultCode == RESULT_OK) {
            loadData()
        }
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_map_manage_landmark_list)

        setupTopBar("标点列表")

        tvTotal = findViewById(R.id.tvLandmarkTotal)
        tvMap = findViewById(R.id.tvCurrentMap)
        llEmpty = findViewById(R.id.llEmptyState)
        rvList = findViewById(R.id.rvLandmarkList)

        rvList.layoutManager = LinearLayoutManager(this)
        adapter = MapLandmarkListAdapter(
            onDelete = { deleteLandmark(it) },
            onRename = { renameLandmark(it) }
        )
        rvList.adapter = adapter
        rvList.applyListEntrance()

        // 地图名
        tvMap.text = "地图: ${RobotManager.formattedMapName ?: "--"}"

        // 监听标点数据变化
        RobotManager.mapPoints.collectWhileStarted(this) { items ->
            adapter.submitList(items)
            updateUI(items)
        }

        loadData()
    }

    override fun onResume() {
        super.onResume()
        if (!RobotManager.isConnected) RobotManager.connect()
        loadData()
    }

    private fun loadData() {
        lifecycleScope.launch {
            RobotManager.refreshMapData()
            runOnUiThread {
                if (isFinishing || isDestroyed) return@runOnUiThread
                val items = RobotManager.mapPoints.value
                adapter.submitList(items)
                updateUI(items)
            }
        }
    }

    private fun updateUI(items: List<LandmarkItem>) {
        tvTotal.text = "共 ${items.size} 个标点"
        if (items.isEmpty()) {
            rvList.visibility = View.GONE
            llEmpty.visibility = View.VISIBLE
        } else {
            rvList.visibility = View.VISIBLE
            llEmpty.visibility = View.GONE
        }
    }

    // ═══ 操作 ═══

    private fun renameLandmark(lm: LandmarkItem) {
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

    private fun deleteLandmark(lm: LandmarkItem) {
        // 原先这一处把 deleteLandmark(...) 的返回值直接丢掉、再无条件 showResult("标点已删除")
        // —— 后端删除失败(或 currentMapName 为空、apiClient 未连接)时 App 照样显示成功且
        // 列表刷新回未变的旧数据，用户以为删掉了。同工程的 MapManageLandmarkActivity
        // 那一份是判了返回值的，只有这里漏判。改走 guardedOperation 后失败会抛异常并弹出
        // 需要手动关闭的失败框，不再冒充成功。
        confirmDelete("确定删除标点「${lm.name}」吗？\n坐标: ${Fmt.point2(lm.x, lm.y)}") {
            lifecycleScope.launch {
                val ok = this@MapManageLandmarkListActivity.guardedOperation(
                    loadingMsg = "删除中...",
                    okText = "标点已删除",
                    actionName = "删除标点",
                ) {
                    val mapName = RobotManager.currentMapName.value ?: ""
                    withContext(Dispatchers.IO) {
                        RobotManager.apiClient?.deleteLandmark(mapName, lm.id)
                    }.orThrow()
                    RobotManager.refreshMapData()
                }
                if (ok) {
                    val items = RobotManager.mapPoints.value
                    adapter.submitList(items)
                    updateUI(items)
                }
            }
        }
    }
}
