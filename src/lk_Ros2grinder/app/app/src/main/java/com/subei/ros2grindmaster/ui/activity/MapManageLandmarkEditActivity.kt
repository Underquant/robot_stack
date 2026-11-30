package com.subei.ros2grindmaster.ui.activity

import android.os.Bundle
import android.view.View
import android.widget.TextView
import androidx.lifecycle.lifecycleScope
import com.google.android.material.button.MaterialButton
import com.google.android.material.textfield.TextInputEditText
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseActivity
import com.subei.ros2grindmaster.utils.Fmt
import com.subei.ros2grindmaster.widget.dialog.common.CommonToast
import com.subei.ros2grindmaster.widget.dialog.guardedOperation
import com.subei.ros2grindmaster.widget.dialog.orThrow
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.ros2grindmaster.widget.util.setupLandmarkTypeButtons
import kotlinx.coroutines.launch

/**
 * 标点编辑页面 — 可修改名称 + 标点类型，坐标只读。
 */
class MapManageLandmarkEditActivity : BaseActivity() {

    companion object {
        const val EXTRA_LANDMARK_ID = "landmark_id"
        const val EXTRA_LANDMARK_NAME = "landmark_name"
        const val EXTRA_LANDMARK_X = "landmark_x"
        const val EXTRA_LANDMARK_Y = "landmark_y"
        const val EXTRA_LANDMARK_THETA = "landmark_theta"
        const val EXTRA_LANDMARK_TYPE = "landmark_type"
    }

    private var landmarkId: Long = 0
    private var originalName: String = ""
    private var originalX: Double = 0.0
    private var originalY: Double = 0.0
    private var originalType: Int = 0
    private var selectedType: Int = 3

    private lateinit var etName: TextInputEditText
    private lateinit var btnConfirm: MaterialButton
    private lateinit var btnCancel: MaterialButton
    private lateinit var tvError: TextView
    private lateinit var tvCoord: TextView

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_map_manage_landmark_edit)

        setupTopBar("编辑标点")

        // 视图绑定
        etName = findViewById(R.id.etLandmarkName)
        btnConfirm = findViewById(R.id.btnConfirm)
        btnCancel = findViewById(R.id.btnCancel)
        tvError = findViewById(R.id.tvLandmarkError)
        tvCoord = findViewById(R.id.tvMapCoord)

        // 读取 extras
        landmarkId = intent.getLongExtra(EXTRA_LANDMARK_ID, 0)
        originalName = intent.getStringExtra(EXTRA_LANDMARK_NAME) ?: ""
        originalX = intent.getDoubleExtra(EXTRA_LANDMARK_X, 0.0)
        originalY = intent.getDoubleExtra(EXTRA_LANDMARK_Y, 0.0)
        originalType = intent.getIntExtra(EXTRA_LANDMARK_TYPE, 0)

        // 坐标卡片（只读）
        tvCoord.text = Fmt.point2(originalX, originalY)

        // 预填当前值
        etName.setText(originalName)

        // 初始化类型按钮
        setupTypeButtons()

        // 取消
        btnCancel.setOnClickListener { finish() }

        // 确认修改
        btnConfirm.setOnClickListener {
            val newName = etName.text?.toString()?.trim() ?: ""

            if (newName.isEmpty()) {
                tvError.text = "请输入标点名称"
                tvError.visibility = View.VISIBLE
                return@setOnClickListener
            }

            // 判断是否有变动
            if (newName == originalName && selectedType == originalType) {
                tvError.text = "标点信息未修改"
                tvError.visibility = View.VISIBLE
                return@setOnClickListener
            }

            tvError.visibility = View.GONE
            doUpdate(newName, selectedType)
        }
    }

    // ═══ 类型按钮 ═══

    private fun setupTypeButtons() {
        // 按已有标点类型反查初始选中项
        setupLandmarkTypeButtons(initialType = originalType) { selectedType = it }
    }

    // ═══ 提交 ═══

    private fun doUpdate(newName: String, newType: Int) {
        val mapName = RobotManager.currentMapName.value
        if (mapName.isNullOrEmpty()) {
            CommonToast.show(this, "当前未加载地图")
            return
        }

        btnConfirm.isEnabled = false

        lifecycleScope.launch {
            try {
                val ok = this@MapManageLandmarkEditActivity.guardedOperation(
                    loadingMsg = "更新中...",
                    okText = "标点已更新",
                    actionName = "更新标点",
                ) {
                    RobotManager.apiClient?.updateLandmark(
                        mapName, landmarkId, newName, originalX, originalY, newType
                    ).orThrow()
                    RobotManager.refreshMapData()
                }
                if (ok) {
                    setResult(RESULT_OK)
                    finish()
                }
            } finally {
                btnConfirm.isEnabled = true
            }
        }
    }
}
