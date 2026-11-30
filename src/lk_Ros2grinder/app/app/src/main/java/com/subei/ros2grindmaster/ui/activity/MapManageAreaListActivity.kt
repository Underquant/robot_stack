package com.subei.ros2grindmaster.ui.activity

import android.content.Intent
import android.os.Bundle
import android.view.View
import android.widget.LinearLayout
import android.widget.TextView
import androidx.activity.result.contract.ActivityResultContracts
import androidx.lifecycle.lifecycleScope
import com.subei.ros2grindmaster.widget.util.collectWhileStarted
import com.subei.ros2grindmaster.widget.util.applyListEntrance
import androidx.recyclerview.widget.LinearLayoutManager
import androidx.recyclerview.widget.RecyclerView
import com.google.gson.Gson
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseActivity
import com.subei.ros2grindmaster.widget.dialog.common.CommonToast
import com.subei.ros2grindmaster.widget.dialog.OperationFailedException
import com.subei.ros2grindmaster.widget.dialog.guardedOperation
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.ros2grindmaster.widget.util.confirmDelete
import com.subei.ros2grindmaster.ui.adapter.MapAreaListAdapter
import kotlinx.coroutines.launch

class MapManageAreaListActivity : BaseActivity() {

    private lateinit var rvList: RecyclerView
    private lateinit var tvTotal: TextView
    private lateinit var tvMap: TextView
    private lateinit var llEmpty: LinearLayout

    private lateinit var adapter: MapAreaListAdapter

    private val editLauncher = registerForActivityResult(
        ActivityResultContracts.StartActivityForResult()
    ) { result ->
        if (result.resultCode == RESULT_OK) {
            lifecycleScope.launch {
                RobotManager.refreshMapData()
                val items = RobotManager.mapAreas.value
                adapter.submitList(items)
                updateUI(items)
            }
        }
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_map_manage_area_list)

        setupTopBar("区域列表")

        tvTotal = findViewById(R.id.tvAreaTotal)
        tvMap = findViewById(R.id.tvCurrentMap)
        llEmpty = findViewById(R.id.llEmptyState)
        rvList = findViewById(R.id.rvAreaList)

        rvList.layoutManager = LinearLayoutManager(this)
        adapter = MapAreaListAdapter(
            onEdit = { editArea(it) },
            onDelete = { deleteArea(it) }
        )
        rvList.adapter = adapter
        rvList.applyListEntrance()

        tvMap.text = "地图: ${RobotManager.formattedMapName ?: "--"}"

        RobotManager.mapAreas.collectWhileStarted(this) { items ->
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
                val items = RobotManager.mapAreas.value
                adapter.submitList(items)
                updateUI(items)
            }
        }
    }

    private fun updateUI(items: List<Map<String, Any>>) {
        tvTotal.text = "共 ${items.size} 个区域"
        if (items.isEmpty()) {
            rvList.visibility = View.GONE
            llEmpty.visibility = View.VISIBLE
        } else {
            rvList.visibility = View.VISIBLE
            llEmpty.visibility = View.GONE
        }
    }

    private fun editArea(area: Map<String, Any>) {
        val json = Gson().toJson(area)
        val intent = Intent(this, MapManageAreaEditActivity::class.java)
        intent.putExtra(MapManageAreaEditActivity.EXTRA_AREA_JSON, json)
        editLauncher.launch(intent)
    }

    private fun deleteArea(area: Map<String, Any>) {
        val areaId = area["id"]?.toString() ?: return
        val areaName = area["name"]?.toString() ?: "未命名"

        confirmDelete("确定删除区域「$areaName」吗？") {
            lifecycleScope.launch {
                val ok = this@MapManageAreaListActivity.guardedOperation(
                    loadingMsg = "删除中...",
                    okText = "区域「$areaName」已删除",
                    actionName = "删除区域",
                ) {
                    val (deleted, msg) = RobotManager.deleteMapArea(areaId)
                    if (!deleted) {
                        throw OperationFailedException(message = msg)
                    }
                    RobotManager.refreshMapData()
                }
                if (ok) {
                    val items = RobotManager.mapAreas.value
                    adapter.submitList(items)
                    updateUI(items)
                }
            }
        }
    }
}
