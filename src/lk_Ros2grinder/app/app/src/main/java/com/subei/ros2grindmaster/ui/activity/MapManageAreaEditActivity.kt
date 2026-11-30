package com.subei.ros2grindmaster.ui.activity

import android.os.Bundle
import android.view.Gravity
import android.view.View
import android.widget.LinearLayout
import android.widget.TextView
import androidx.lifecycle.lifecycleScope
import com.google.android.material.button.MaterialButton
import com.google.android.material.textfield.TextInputEditText
import com.google.gson.Gson
import com.google.gson.reflect.TypeToken
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseActivity
import com.subei.ros2grindmaster.widget.dialog.common.resolveThemeColor
import com.subei.ros2grindmaster.widget.dialog.OperationFailedException
import com.subei.ros2grindmaster.widget.dialog.guardedOperation
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.ros2grindmaster.widget.util.chipRippleBackground
import com.subei.ros2grindmaster.widget.util.dp
import com.subei.ros2grindmaster.widget.util.onColor
import kotlinx.coroutines.launch

class MapManageAreaEditActivity : BaseActivity() {

    companion object {
        const val EXTRA_AREA_JSON = "area_json"
        const val EXTRA_POINTS_JSON = "points_json"
    }

    private lateinit var etName: TextInputEditText
    private lateinit var tvVertexInfo: TextView
    private lateinit var btnConfirm: MaterialButton
    private lateinit var tvError: TextView
    private lateinit var layoutAreaTypes: LinearLayout

    private var areaId: String = ""
    private var selectedType = "CUSTOM"
    private var originalName = ""
    private var originalType = "CUSTOM"
    private var isCreateMode = false
    private var createPoints = listOf<List<Double>>()

    // 类型映射（与 MapManageAreaActivity 保持一致）
    private val typeList = listOf(
        "CUSTOM" to "自定义",
        "FORBIDDEN" to "禁区",
        "WORKING" to "工作区",
        "CHARGING" to "充电区",
        "PARKING" to "停车区"
    )

    private val typeColorMap: Map<String, Int> by lazy {
        mapOf(
            "FORBIDDEN" to resolveThemeColor(this, R.attr.sb_accent_red),
            "WORKING" to resolveThemeColor(this, R.attr.sb_accent_cyan),
            "CHARGING" to resolveThemeColor(this, R.attr.sb_accent_green),
            "PARKING" to resolveThemeColor(this, R.attr.sb_accent_orange),
            "CUSTOM" to resolveThemeColor(this, R.attr.sb_accent_cyan)
        )
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_map_manage_area_edit)

        findViewById<View>(R.id.btnBack).setOnClickListener { finish() }

        etName = findViewById(R.id.etAreaName)
        btnConfirm = findViewById(R.id.btnConfirm)
        tvError = findViewById(R.id.tvAreaError)
        tvVertexInfo = findViewById(R.id.tvVertexInfo)
        layoutAreaTypes = findViewById(R.id.layoutAreaTypes)

        findViewById<View>(R.id.btnCancel).setOnClickListener { finish() }

        val areaJson = intent.getStringExtra(EXTRA_AREA_JSON)
        val pointsJson = intent.getStringExtra(EXTRA_POINTS_JSON)

        if (!pointsJson.isNullOrEmpty()) {
            // ── 创建模式 ──
            isCreateMode = true
            findViewById<TextView>(R.id.tvTopBarTitle).text = "新建区域"

            val pointsType = object : TypeToken<List<List<Double>>>() {}.type
            createPoints = try {
                Gson().fromJson(pointsJson, pointsType)
            } catch (_: Exception) {
                emptyList()
            }
            if (createPoints.size < 3) {
                tvError.text = "顶点数据不足（至少 3 个顶点）"
                tvError.visibility = View.VISIBLE
                return
            }

            tvVertexInfo.text = "${createPoints.size} 个顶点"

            // 默认选中 CUSTOM
            var selectedIndex = typeList.indexOfFirst { it.first == "CUSTOM" }.coerceIn(0, typeList.size - 1)
            selectedType = typeList[selectedIndex].first
            buildTypeButtons(selectedIndex)

            // 保存
            btnConfirm.setOnClickListener { onSaveCreate() }
        } else if (!areaJson.isNullOrEmpty()) {
            // ── 编辑模式 ──
            findViewById<TextView>(R.id.tvTopBarTitle).text = "编辑区域"

            @Suppress("UNCHECKED_CAST")
            val area = try {
                Gson().fromJson(areaJson, Map::class.java) as? Map<String, Any>
            } catch (e: Exception) {
                null
            } ?: run {
                tvError.text = "解析区域数据失败"
                tvError.visibility = View.VISIBLE
                return
            }

            areaId = area["id"]?.toString() ?: ""
            originalName = area["name"]?.toString() ?: ""
            originalType = parseAreaType(area["type"])

            etName.setText(originalName)
            tvVertexInfo.text = buildVertexInfo(area)

            var selectedIndex = typeList.indexOfFirst { it.first == originalType }.coerceIn(0, typeList.size - 1)
            selectedType = typeList[selectedIndex].first
            buildTypeButtons(selectedIndex)

            // 保存
            btnConfirm.setOnClickListener { onSaveEdit() }
        } else {
            tvError.text = "缺少区域数据"
            tvError.visibility = View.VISIBLE
        }
    }

    private fun onSaveCreate() {
        val name = etName.text?.toString()?.trim() ?: ""
        if (name.isEmpty()) {
            tvError.text = "请输入区域名称"
            tvError.visibility = View.VISIBLE
            return
        }
        tvError.visibility = View.GONE
        btnConfirm.isEnabled = false
        lifecycleScope.launch {
            try {
                val ok = this@MapManageAreaEditActivity.guardedOperation(
                    loadingMsg = "保存中...",
                    okText = "区域「$name」已保存",
                    actionName = "保存区域",
                ) {
                    val (saved, msg) = RobotManager.addMapArea(name, selectedType, createPoints)
                    if (!saved) {
                        tvError.text = "保存失败: $msg"
                        tvError.visibility = View.VISIBLE
                        throw OperationFailedException(message = msg)
                    }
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

    private fun onSaveEdit() {
        val newName = etName.text?.toString()?.trim() ?: ""
        if (newName.isEmpty()) {
            tvError.text = "请输入区域名称"
            tvError.visibility = View.VISIBLE
            return
        }
        tvError.visibility = View.GONE
        btnConfirm.isEnabled = false
        lifecycleScope.launch {
            try {
                val ok = this@MapManageAreaEditActivity.guardedOperation(
                    loadingMsg = "保存中...",
                    okText = "区域已更新",
                    actionName = "保存区域",
                ) {
                    val (saved, msg) = RobotManager.updateMapArea(areaId, newName, selectedType)
                    if (!saved) {
                        tvError.text = "保存失败: $msg"
                        tvError.visibility = View.VISIBLE
                        throw OperationFailedException(message = msg)
                    }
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

    private fun parseAreaType(typeRaw: Any?): String {
        return when (typeRaw) {
            is Number -> typeList.getOrNull(typeRaw.toInt().coerceIn(0, typeList.size - 1))?.first ?: "CUSTOM"
            is String -> {
                val upper = typeRaw.uppercase()
                typeList.firstOrNull { it.first == upper }?.first ?: "CUSTOM"
            }
            else -> "CUSTOM"
        }
    }

    private fun buildVertexInfo(area: Map<String, Any>): String {
        val pts = (area["points"] as? List<Any?>) ?: emptyList()
        return "${pts.size} 个顶点"
    }

    private fun buildTypeButtons(selectedIndex: Int) {
        val r = dp(8f)
        val lp = LinearLayout.LayoutParams(0, dp(36), 1f).apply {
            marginStart = dp(4)
            marginEnd = dp(4)
        }

        typeList.forEachIndexed { index, (typeVal, typeLabel) ->
            val tv = TextView(this).apply {
                text = typeLabel
                textSize = 12f
                gravity = Gravity.CENTER
                layoutParams = lp
                setOnClickListener {
                    selectedType = typeVal
                    refreshTypeButtons(index, r)
                }
            }
            layoutAreaTypes.addView(tv)
        }

        refreshTypeButtons(selectedIndex, r)
    }

    private fun refreshTypeButtons(selectedIndex: Int, r: Float) {
        val strokeW = dp(1.5f).toInt()
        for (i in 0 until layoutAreaTypes.childCount) {
            val tv = layoutAreaTypes.getChildAt(i) as? TextView ?: continue
            val isSel = i == selectedIndex
            val color = typeColorMap[typeList[i].first] ?: resolveThemeColor(this, R.attr.sb_accent_cyan)

            tv.background = chipRippleBackground(color, isSel, r, strokeW)
            tv.setTextColor(if (isSel) color.onColor() else color)
            tv.alpha = if (isSel) 1.0f else 0.75f
        }
    }
}
