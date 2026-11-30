package com.subei.ros2grindmaster.ui.activity

import android.content.Intent
import android.graphics.BitmapFactory
import android.os.Bundle
import android.view.LayoutInflater
import android.view.View
import android.widget.ImageView
import android.widget.LinearLayout
import android.widget.ProgressBar
import android.widget.TextView
import androidx.lifecycle.lifecycleScope
import com.google.android.material.card.MaterialCardView
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseActivity
import com.subei.ros2grindmaster.data.model.MapItem
import com.subei.ros2grindmaster.network.api.ApiResult
import com.subei.ros2grindmaster.network.api.RetrofitClient
import com.subei.ros2grindmaster.utils.Fmt
import com.subei.ros2grindmaster.widget.dialog.common.CommonToast
import com.subei.ros2grindmaster.widget.dialog.ActionFailDialog
import com.subei.ros2grindmaster.widget.dialog.OperationFailedException
import com.subei.ros2grindmaster.widget.dialog.guardedOperation
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.ros2grindmaster.widget.sbMapCommon.utils.MapAreaUtils
import com.subei.ros2grindmaster.widget.util.confirmDelete
import com.subei.ros2grindmaster.widget.util.dp
import com.subei.ros2grindmaster.widget.util.expandTouchTarget
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext
import okhttp3.Request
import java.util.concurrent.TimeUnit

class MapSelectActivity : BaseActivity() {

    companion object {
        const val EXTRA_SELECTED_MAP_NAME = "selected_map_name"
        const val EXTRA_SELECTED_MAP_DISPLAY_NAME = "selected_map_display_name"
    }

    private lateinit var mapListContainer: LinearLayout
    private lateinit var emptyState: LinearLayout
    private lateinit var progressLoading: ProgressBar
    private lateinit var tvMapCount: TextView
    private lateinit var cardMapCount: View

    private val thumbClient = RetrofitClient.createAuthClient(5, 10, TimeUnit.SECONDS)

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_map_select)

        setupTopBar("选择地图")
        findViewById<View>(R.id.btnRefresh).visibility = View.VISIBLE
        findViewById<View>(R.id.btnRefresh).setOnClickListener { fetchMapList() }

        mapListContainer = findViewById(R.id.mapListContainer)
        emptyState = findViewById(R.id.emptyState)
        progressLoading = findViewById(R.id.progressLoading)
        tvMapCount = findViewById(R.id.tvMapCount)
        cardMapCount = findViewById(R.id.cardMapCount)

        loadMapList()
    }

    private fun loadMapList() {
        // 先用缓存立即渲染（避免白屏），随后强制从服务器刷新
        val mapItems = RobotManager.mapListResponse.value?.data?.maps
        if (!mapItems.isNullOrEmpty()) {
            renderMapList(mapItems)
        }
        fetchMapList()
    }

    /** 强制从服务器获取地图列表 */
    private fun fetchMapList() {
        progressLoading.visibility = View.VISIBLE
        mapListContainer.visibility = View.GONE
        emptyState.visibility = View.GONE
        lifecycleScope.launch {
            try {
                // 通过 RobotManager 统一刷新地图列表
                RobotManager.loadMapList()
                runOnUiThread {
                    if (isFinishing || isDestroyed) return@runOnUiThread
                    progressLoading.visibility = View.GONE
                    val maps = RobotManager.mapListResponse.value?.data?.maps ?: emptyList()
                    if (maps.isNotEmpty()) {
                        renderMapList(maps)
                    } else {
                        showEmpty()
                    }
                }
            } catch (e: Exception) {
                runOnUiThread {
                    if (isFinishing || isDestroyed) return@runOnUiThread
                    progressLoading.visibility = View.GONE
                    showEmpty()
                }
            }
        }
    }

    private fun renderMapList(items: List<MapItem>) {
        mapListContainer.removeAllViews()
        emptyState.visibility = View.GONE
        mapListContainer.visibility = View.VISIBLE
        tvMapCount.text = "共 ${items.size} 张地图"
        cardMapCount.visibility = View.VISIBLE

        val currentName = RobotManager.currentMapName.value
        val accent = getAttrColor(R.attr.sb_accent_cyan)
        val border = getAttrColor(R.attr.sb_card_border)
        val spacing = resources.getDimensionPixelSize(R.dimen.spacing_md)

        // 宽屏一行 3 张，窄屏一行 2 张
        val columns = if (resources.configuration.screenWidthDp >= 720) 3 else 2

        items.chunked(columns).forEach { rowItems ->
            val row = LinearLayout(this).apply {
                orientation = LinearLayout.HORIZONTAL
                layoutParams = LinearLayout.LayoutParams(
                    LinearLayout.LayoutParams.MATCH_PARENT,
                    LinearLayout.LayoutParams.WRAP_CONTENT
                ).apply {
                    bottomMargin = spacing
                }
            }
            rowItems.forEachIndexed { index, mapItem ->
                val card = buildMapCard(mapItem, currentName, accent, border)
                val lp = LinearLayout.LayoutParams(
                    0,
                    LinearLayout.LayoutParams.WRAP_CONTENT,
                    1f
                )
                if (index < rowItems.size - 1) lp.marginEnd = spacing
                row.addView(card, lp)
            }
            mapListContainer.addView(row)
        }
    }

    private fun buildMapCard(
        mapItem: MapItem,
        currentName: String?,
        accent: Int,
        border: Int
    ): MaterialCardView {
        val isCurrent = mapItem.name == currentName
        val card = LayoutInflater.from(this)
            .inflate(R.layout.item_map_select_card, mapListContainer, false) as MaterialCardView

        val ivPreview = card.findViewById<ImageView>(R.id.ivPreview)
        val tvCurrentBadge = card.findViewById<TextView>(R.id.tvCurrentBadge)
        val tvMapName = card.findViewById<TextView>(R.id.tvMapName)
        val tvMapInfo = card.findViewById<TextView>(R.id.tvMapInfo)
        val btnDelete = card.findViewById<View>(R.id.btnDelete)
        // 扩大删除按钮点击热区（外观不变）
        btnDelete.expandTouchTarget(startDp = 12)

        // 名称（显示名 + 内部名）
        tvMapName.text = if (mapItem.displayName.isNotEmpty() && mapItem.displayName != mapItem.name) {
            "${mapItem.displayName} (${mapItem.name})"
        } else {
            mapItem.name
        }

        // 信息行：尺寸 | 面积 | 标点/区域，无则回退修改时间
        val infoParts = mutableListOf<String>()
        if (mapItem.widthM > 0 && mapItem.heightM > 0) {
            infoParts.add(Fmt.fmt("%.0f×%.0fm", mapItem.widthM, mapItem.heightM))
        }
        if (mapItem.areaM2 > 0) infoParts.add(Fmt.fmt("%.0fm²", mapItem.areaM2))
        val countParts = mutableListOf<String>()
        if (mapItem.landmarkCount > 0) countParts.add("${mapItem.landmarkCount}个标点")
        if (mapItem.areaCount > 0) countParts.add("${mapItem.areaCount}个区域")
        if (countParts.isNotEmpty()) infoParts.add(countParts.joinToString(" "))
        if (infoParts.isEmpty() && mapItem.modifiedStr.isNotEmpty()) infoParts.add(mapItem.modifiedStr)
        tvMapInfo.text = infoParts.joinToString(" | ").ifEmpty { "暂无地图信息" }

        // 当前地图：强调色描边 + 「当前」徽标
        card.strokeWidth = if (isCurrent) dp(2) else dp(1)
        card.strokeColor = if (isCurrent) accent else border
        if (isCurrent) tvCurrentBadge.visibility = View.VISIBLE

        // 大图预览：缩略图优先，失败保留占位图
        loadPreview(mapItem, ivPreview)

        card.setOnClickListener {
            if (isCurrent) {
                CommonToast.show(this, "已是当前地图")
            } else {
                val intent = Intent().apply {
                    putExtra(EXTRA_SELECTED_MAP_NAME, mapItem.name)
                    putExtra(EXTRA_SELECTED_MAP_DISPLAY_NAME, mapItem.displayName)
                }
                setResult(RESULT_OK, intent)
                finish()
            }
        }

        // 删除地图（ImageButton 独立消费点击，不会触发卡片选择）
        btnDelete.setOnClickListener { confirmDeleteMap(mapItem) }

        return card
    }

    /** 删除确认弹窗 */
    private fun confirmDeleteMap(mapItem: MapItem) {
        val name = mapItem.displayName.ifEmpty { mapItem.name }
        confirmDelete(
            "确定要删除地图 \"$name\" 吗？此操作不可恢复。",
            title = "删除地图",
        ) {
            deleteMap(mapItem)
        }
    }

    private fun deleteMap(mapItem: MapItem) {
        val name = mapItem.name
        lifecycleScope.launch {
            guardedOperation(
                loadingMsg = "删除中...",
                okText = "地图已删除",
                actionName = "删除地图",
            ) {
                val result = RobotManager.apiClient?.deleteMap(name)
                if (result !is ApiResult.Success) {
                    throw OperationFailedException("删除失败", (result as? ApiResult.Error)?.message ?: "未知错误")
                }
                // 删除的是当前地图 → 自动切换到最后修改的剩余地图
                if (name == RobotManager.currentMapName.value) {
                    val maps = RobotManager.mapListResponse.value?.data?.maps
                    val latestMap = maps?.maxByOrNull { it.modified }
                    if (latestMap != null) {
                        RobotManager.fetchAllMapData(latestMap.name, latestMap.displayName)
                    } else {
                        RobotManager.setCurrentMapName(null)
                    }
                }
                fetchMapList()
            }
        }
    }

    /** 加载地图大图预览：优先后端缩略图，失败则保留占位图 */
    private fun loadPreview(mapItem: MapItem, ivPreview: ImageView) {
        if (mapItem.thumbnailUrl.isEmpty()) return
        val baseUrl = "http://${RobotManager.host}:${RobotManager.port}"
        val fullUrl = "$baseUrl${mapItem.thumbnailUrl}"
        lifecycleScope.launch(Dispatchers.IO) {
            try {
                val req = Request.Builder().url(fullUrl).build()
                val resp = thumbClient.newCall(req).execute()
                if (resp.isSuccessful) {
                    val bytes = resp.body?.bytes()
                    if (bytes != null && bytes.isNotEmpty()) {
                        val bmp = BitmapFactory.decodeByteArray(bytes, 0, bytes.size)
                        if (bmp != null) {
                            // 按当前主题重新着色（空闲/未知/障碍 → mapFree/mapUnknown/mapOccupied）
                            val themed = MapAreaUtils.recolorThumbForTheme(bmp)
                            // 原图只用于着色，着色后立即释放，避免同一张缩略图同时驻留两份位图
                            bmp.recycle()
                            withContext(Dispatchers.Main) {
                                if (isFinishing || isDestroyed) return@withContext
                                ivPreview.setImageBitmap(themed)
                                ivPreview.visibility = View.VISIBLE
                            }
                        }
                    }
                }
            } catch (_: Exception) {}
        }
    }

    private fun showEmpty() {
        mapListContainer.visibility = View.GONE
        cardMapCount.visibility = View.GONE
        emptyState.visibility = View.VISIBLE
    }

    private fun getAttrColor(attr: Int): Int {
        val typedValue = android.util.TypedValue()
        theme.resolveAttribute(attr, typedValue, true)
        return typedValue.data
    }
}
