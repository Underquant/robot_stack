package com.subei.ros2grindmaster.ui.activity

import android.os.Bundle
import android.view.View
import android.widget.ProgressBar
import android.widget.TextView
import androidx.lifecycle.lifecycleScope
import com.google.android.material.button.MaterialButton
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseActivity
import com.subei.ros2grindmaster.network.api.ApiResult
import com.subei.ros2grindmaster.widget.dialog.common.CommonToast
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.ros2grindmaster.widget.map.PointCloud3DParser
import com.subei.ros2grindmaster.widget.map.PointCloud3DView
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext

/**
 * 真 3D 点云预览：读取后端降采样后的 SB3D 二进制，支持旋转和缩放。
 * 与建图页的 2.5D 栅格“3D视角”不同，这里显示 global.pcd 的真实 XYZ 高度。
 */
class PointCloudPreviewActivity : BaseActivity() {
    companion object {
        const val EXTRA_MAP_NAME = "map_name"
    }

    private lateinit var pointCloudView: PointCloud3DView
    private lateinit var progress: ProgressBar
    private lateinit var status: TextView

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_point_cloud_preview)
        setupTopBar("3D 点云地图")
        pointCloudView = findViewById(R.id.pointCloudView)
        progress = findViewById(R.id.progressPointCloud)
        status = findViewById(R.id.tvPointCloudStatus)
        findViewById<MaterialButton>(R.id.btnResetPointCloudView).setOnClickListener {
            pointCloudView.resetCamera()
        }

        val mapName = intent.getStringExtra(EXTRA_MAP_NAME)
            ?.takeIf { it.isNotBlank() }
            ?: RobotManager.currentMapName.value
        if (mapName.isNullOrBlank()) {
            showError("未选择地图")
            return
        }
        loadPointCloud(mapName)
    }

    private fun loadPointCloud(mapName: String) {
        lifecycleScope.launch {
            val api = RobotManager.apiClient
            if (api == null) {
                showError("后台连接不可用")
                return@launch
            }
            status.text = "正在下载 $mapName 的3D点云…"
            when (val result = api.fetchMapPointCloud(mapName)) {
                is ApiResult.Success -> {
                    try {
                        val data = withContext(Dispatchers.Default) {
                            PointCloud3DParser.parse(result.data)
                        }
                        pointCloudView.setPointCloud(data)
                        progress.visibility = View.GONE
                        status.text = "${data.pointCount} 点 · ${"%.1f".format(data.voxelSize)}m 体素"
                    } catch (exc: Exception) {
                        showError("解析3D点云失败: ${exc.message}")
                    }
                }
                is ApiResult.Error -> showError(result.message)
            }
        }
    }

    private fun showError(message: String) {
        progress.visibility = View.GONE
        status.text = message
        CommonToast.show(this, message)
    }
}
