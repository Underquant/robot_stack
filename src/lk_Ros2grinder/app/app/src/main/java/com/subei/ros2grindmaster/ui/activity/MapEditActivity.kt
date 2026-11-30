package com.subei.ros2grindmaster.ui.activity

import android.content.Intent
import android.os.Bundle
import android.widget.Button
import android.widget.TextView
import androidx.lifecycle.lifecycleScope
import com.google.android.material.textfield.TextInputEditText
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseActivity
import com.subei.ros2grindmaster.widget.dialog.common.CommonToast
import com.subei.ros2grindmaster.widget.dialog.guardedOperation
import com.subei.ros2grindmaster.widget.dialog.orThrow
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.ros2grindmaster.widget.util.confirmDelete
import kotlinx.coroutines.launch

class MapEditActivity : BaseActivity() {

    private lateinit var tvCurrentMapName: TextView
    private lateinit var etNewMapName: TextInputEditText
    private lateinit var btnRenameMap: Button
    private lateinit var btnDeleteMap: Button
    private lateinit var btnEraseMap: Button

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_map_edit)

        setupTopBar("地图编辑")

        tvCurrentMapName = findViewById(R.id.tvCurrentMapName)
        etNewMapName = findViewById(R.id.etNewMapName)
        btnRenameMap = findViewById(R.id.btnRenameMap)
        btnDeleteMap = findViewById(R.id.btnDeleteMap)
        btnEraseMap = findViewById(R.id.btnEraseMap)

        btnRenameMap.setOnClickListener { onRenameMap() }
        btnDeleteMap.setOnClickListener { onDeleteMap() }
        btnEraseMap.setOnClickListener {
            startActivity(Intent(this, MapEraseActivity::class.java))
        }

        refreshCurrentMapName()
    }

    override fun onResume() {
        super.onResume()
        refreshCurrentMapName()
    }

    private fun refreshCurrentMapName() {
        tvCurrentMapName.text = RobotManager.formattedMapName ?: "未选择"
        if (RobotManager.currentMapName.value != null) {
            etNewMapName.hint = "输入新地图名称"
        } else {
            etNewMapName.hint = "请先选择地图"
        }
    }

    private fun onRenameMap() {
        val oldName = RobotManager.currentMapName.value ?: run {
            CommonToast.show(this, "请先选择地图")
            return
        }
        val newName = etNewMapName.text?.toString()?.trim() ?: ""
        if (newName.isEmpty()) {
            CommonToast.show(this, "请输入新地图名称")
            return
        }
        if (newName == oldName) {
            CommonToast.show(this, "新名称与旧名称相同")
            return
        }

        lifecycleScope.launch {
            val ok = this@MapEditActivity.guardedOperation(
                loadingMsg = "重命名中...",
                okText = "已重命名为: $newName",
                actionName = "重命名地图",
            ) {
                RobotManager.apiClient?.renameMap(oldName, newName).orThrow()
            }
            if (ok) {
                RobotManager.setCurrentMapName(newName)
                RobotManager.fetchAllMapData(newName)
                etNewMapName.text?.clear()
                refreshCurrentMapName()
            }
        }
    }

    private fun onDeleteMap() {
        val mapName = RobotManager.currentMapName.value ?: run {
            CommonToast.show(this, "请先选择地图")
            return
        }

        confirmDelete(
            "确定要删除地图 \"$mapName\" 吗？此操作不可恢复。",
            title = "删除地图",
        ) {
            lifecycleScope.launch {
                val ok = this@MapEditActivity.guardedOperation(
                    loadingMsg = "删除中...",
                    okText = "地图已删除",
                    actionName = "删除地图",
                ) {
                    RobotManager.apiClient?.deleteMap(mapName).orThrow()
                }
                if (ok) {
                    // 删除成功后重新加载地图列表，自动切换到最新地图
                    RobotManager.loadMapList()
                    val maps = RobotManager.mapListResponse.value?.data?.maps
                    val latestMap = if (!maps.isNullOrEmpty()) {
                        maps.maxByOrNull { it.modified }
                    } else null

                    if (latestMap != null) {
                        RobotManager.fetchAllMapData(latestMap.name, latestMap.displayName)
                    } else {
                        RobotManager.setCurrentMapName(null)
                    }

                    refreshCurrentMapName()
                    finish()
                }
            }
        }
    }
}
