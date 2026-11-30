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

class MapManageLandmarkAddActivity : BaseActivity() {

    companion object {
        const val EXTRA_X = "x"
        const val EXTRA_Y = "y"
    }

    private var selectedType = 3
    private var mapX: Double = 0.0
    private var mapY: Double = 0.0

    private lateinit var etName: TextInputEditText
    private lateinit var btnConfirm: MaterialButton
    private lateinit var btnCancel: MaterialButton
    private lateinit var tvError: TextView
    private lateinit var tvCoord: TextView

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_map_manage_landmark_add)

        setupTopBar("添加标点")

        // 读取标点管理界面传递的机器人当前坐标
        mapX = intent.getDoubleExtra(EXTRA_X, 0.0)
        mapY = intent.getDoubleExtra(EXTRA_Y, 0.0)

        // 视图绑定
        tvCoord = findViewById(R.id.tvMapCoord)
        etName = findViewById(R.id.etLandmarkName)
        btnConfirm = findViewById(R.id.btnConfirm)
        btnCancel = findViewById(R.id.btnCancel)
        tvError = findViewById(R.id.tvLandmarkError)

        // 显示坐标
        tvCoord.text = Fmt.point2(mapX, mapY)

        // 初始化类型按钮
        setupTypeButtons()

        btnCancel.setOnClickListener { finish() }

        btnConfirm.setOnClickListener {
            val name = etName.text?.toString()?.trim() ?: ""
            if (name.isEmpty()) {
                tvError.text = "请输入标点名称"
                tvError.visibility = View.VISIBLE
                return@setOnClickListener
            }

            // 检查重复
            val isDuplicate = RobotManager.mapPoints.value.any { lm ->
                kotlin.math.abs(lm.x - mapX) < 0.1 && kotlin.math.abs(lm.y - mapY) < 0.1
            }
            if (isDuplicate) {
                tvError.text = "该坐标已存在标点，不能重复添加"
                tvError.visibility = View.VISIBLE
                return@setOnClickListener
            }

            tvError.visibility = View.GONE
            doSave(name, mapX, mapY, selectedType)
        }
    }

    // ═══ 类型按钮 ═══

    private fun setupTypeButtons() {
        // 默认选中"路点"
        setupLandmarkTypeButtons(initialType = 3) { selectedType = it }
    }

    // ═══ 保存 ═══

    private fun doSave(name: String, x: Double, y: Double, type: Int) {
        val mapName = RobotManager.currentMapName.value
        if (mapName.isNullOrEmpty()) {
            CommonToast.show(this, "当前未加载地图")
            return
        }

        btnConfirm.isEnabled = false

        lifecycleScope.launch {
            try {
                val ok = this@MapManageLandmarkAddActivity.guardedOperation(
                    loadingMsg = "添加中...",
                    okText = "标点「$name」已添加",
                    actionName = "添加标点",
                ) {
                    RobotManager.apiClient?.addLandmark(mapName, name, x, y, type).orThrow()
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
