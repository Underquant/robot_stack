package com.subei.ros2grindmaster.ui.activity

import android.content.Intent
import android.os.Bundle
import android.view.View
import android.widget.Button
import android.widget.ImageView
import android.widget.TextView
import androidx.activity.result.contract.ActivityResultContracts
import androidx.lifecycle.lifecycleScope
import com.subei.ros2grindmaster.R
import com.subei.ros2grindmaster.base.BaseActivity
import com.subei.ros2grindmaster.widget.dialog.common.CommonToast
import com.subei.ros2grindmaster.widget.dialog.OperationFailedException
import com.subei.ros2grindmaster.widget.dialog.guardedOperation
import com.subei.ros2grindmaster.widget.manager.RobotManager
import com.subei.ros2grindmaster.widget.manager.ThemeColors
import com.subei.ros2grindmaster.widget.manager.ThemeManager
import com.subei.ros2grindmaster.widget.util.playEntryAnimation
import kotlinx.coroutines.launch

/**
 * 地图管理 — 卡片式入口页
 *
 * 顶部「当前地图 + 切换地图」概览卡 + 5 张功能卡片：
 * 建图管理 / 标点管理 / 区域管理 / 地图详情 / 地图编辑。
 *
 * 卡片 UI 复用 [R.layout.item_map_manage_card]，由本类统一填充图标/标题/副标题。
 */
class MapManageActivity : BaseActivity() {

    private lateinit var tvCurrentMap: TextView

    /** 卡片配置（id → 目标 Activity + 图标 + 图标取色器 + 标题 + 副标题） */
    private data class CardConfig(
        val id: Int,
        val target: Class<out android.app.Activity>,
        val icon: Int,
        val iconTint: ThemeColors.() -> Int,
        val title: String,
        val subtitle: String
    )

    private val cardConfigs = listOf(
        CardConfig(
            id = R.id.cardMapping,
            target = MapManageSlamActivity::class.java,
            icon = R.drawable.ic_slam_empty_state,
            iconTint = { accentCyan },
            title = "建图管理",
            subtitle = "启动/停止实时建图，遥控机器人"
        ),
        CardConfig(
            id = R.id.cardLandmark,
            target = MapManageLandmarkActivity::class.java,
            icon = R.drawable.ic_marker,
            iconTint = { accentGreen },
            title = "标点管理",
            subtitle = "添加、编辑和删除地图标点"
        ),
        CardConfig(
            id = R.id.cardArea,
            target = MapManageAreaActivity::class.java,
            icon = R.drawable.ic_area,
            iconTint = { accentOrange },
            title = "区域管理",
            subtitle = "绘制和删除多边形区域（禁区/工作区）"
        ),
        CardConfig(
            id = R.id.cardMapDetail,
            target = MapDetailActivity::class.java,
            icon = R.drawable.ic_info,
            iconTint = { accentYellow },
            title = "地图详情",
            subtitle = "查看地图参数、标点与区域信息"
        ),
        CardConfig(
            id = R.id.cardMapEdit,
            target = MapEditActivity::class.java,
            icon = R.drawable.ic_edit,
            iconTint = { accentPurple },
            title = "地图编辑",
            subtitle = "重命名或删除当前地图"
        )
    )

    private val mapSelectLauncher = registerForActivityResult(
        ActivityResultContracts.StartActivityForResult()
    ) { result ->
        if (result.resultCode != RESULT_OK) return@registerForActivityResult
        val mapName = result.data?.getStringExtra(MapSelectActivity.EXTRA_SELECTED_MAP_NAME) ?: return@registerForActivityResult
        val displayName = result.data?.getStringExtra(MapSelectActivity.EXTRA_SELECTED_MAP_DISPLAY_NAME).orEmpty()
        switchMap(mapName, displayName.ifEmpty { mapName })
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_map_manage)

        setupTopBar("地图管理")
        tvCurrentMap = findViewById(R.id.tvCurrentMap)

        findViewById<Button>(R.id.btnSelectMap).setOnClickListener { showMapPicker() }

        setupCards()

        updateCurrentMapText()
        playEntryAnimation()
    }

    /** 统一配置 5 张卡片：填充图标/标题/副标题 + 点击跳转 */
    private fun setupCards() {
        val colors = ThemeManager.currentColors
        for (cfg in cardConfigs) {
            val card = findViewById<View>(cfg.id) ?: continue
            // 注意：5 张卡片复用同一个 item 布局，子 view id 共享，
            // 必须在 card 内部查找，否则只会命中第一张卡片的子 view。
            // 图标
            card.findViewById<ImageView>(R.id.ivCardIcon)?.apply {
                setImageResource(cfg.icon)
                setColorFilter(cfg.iconTint(colors))
            }
            // 标题 / 副标题
            card.findViewById<TextView>(R.id.tvCardTitle)?.text = cfg.title
            card.findViewById<TextView>(R.id.tvCardSubtitle)?.text = cfg.subtitle
            // 点击跳转
            card.setOnClickListener {
                if (!RobotManager.isConnected) RobotManager.connect()
                startActivity(Intent(this, cfg.target))
            }
        }
    }

    override fun onResume() {
        super.onResume()
        if (!RobotManager.isConnected) RobotManager.connect()
        updateCurrentMapText()
    }

    private fun updateCurrentMapText() {
        tvCurrentMap.text = RobotManager.formattedMapName ?: "未选择"
    }

    /** 切换地图：调 RobotManager 并显示 loading/结果 */
    private fun switchMap(mapName: String, displayName: String) {
        lifecycleScope.launch {
            this@MapManageActivity.guardedOperation(
                loadingMsg = "切换地图中...",
                okText = "已切换到: $displayName",
                actionName = "切换地图",
            ) {
                try {
                    RobotManager.switchMap(mapName)
                } catch (e: Exception) {
                    throw OperationFailedException(message = e.message ?: "切换地图失败")
                }
                tvCurrentMap.text = displayName
            }
        }
    }

    private fun showMapPicker() {
        val mapItems = RobotManager.mapListResponse.value?.data?.maps ?: emptyList()
        if (mapItems.isEmpty()) {
            CommonToast.show(this, "暂无可用地图，请先加载地图列表")
            return
        }
        mapSelectLauncher.launch(Intent(this, MapSelectActivity::class.java))
    }

}
