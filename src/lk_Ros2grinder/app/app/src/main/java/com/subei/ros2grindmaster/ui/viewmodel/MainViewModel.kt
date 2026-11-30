package com.subei.ros2grindmaster.ui.viewmodel

import androidx.lifecycle.ViewModel
import com.subei.ros2grindmaster.data.model.RealtimeData
import com.subei.ros2grindmaster.widget.manager.RobotManager
import kotlinx.coroutines.flow.MutableSharedFlow
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.SharedFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asSharedFlow
import kotlinx.coroutines.flow.asStateFlow

/**
 * 主页面 ViewModel
 *
 * 职责：
 * - 接收实时数据并分发到 Activity 层级的 UI 事件（Tab 切换等）
 * - Fragment 层级的 UI 更新由各 Fragment 自行订阅 RobotManager 的 StateFlow
 * - 全局告警（故障、连接断开）已迁移到 GlobalAlertWatcher 处理
 */
class MainViewModel : ViewModel() {

    // ── 暴露 RobotManager 的 StateFlow 供 Activity/Fragment 订阅 ──
    val realtimeData: StateFlow<RealtimeData?> = RobotManager.realtimeData
    val connectionState: StateFlow<Boolean> = RobotManager.connectionState
    val dataLoaded: StateFlow<Boolean> = RobotManager.dataLoaded
    val replyError: SharedFlow<String> = RobotManager.replyError

    // ── UI 一次性事件（Tab 切换、回复错误等） ──
    private val _uiEvent = MutableSharedFlow<MainUiEvent>(extraBufferCapacity = 4)
    val uiEvent: SharedFlow<MainUiEvent> = _uiEvent.asSharedFlow()

    /** 上次触发自动切换的地图指纹 */
    private var lastGridFingerprint: String = ""

    /** 上次 WebSocket 推送的 selected_map */
    private var lastSelectedMap: String? = null

    /** 发送给 Activity 的切换 Tab 事件 */
    private val _navigateToTab = MutableStateFlow<Int?>(null)
    val navigateToTab: StateFlow<Int?> = _navigateToTab.asStateFlow()

    /**
     * 处理收到的实时数据，生成 UI 事件
     * 注意：全局告警（故障、状态异常）已迁移到 RobotManager.detectAlerts() 处理
     */
    fun processRealtimeData(data: RealtimeData) {
        checkGridMapSwitch(data)
        syncSelectedMap(data)
    }

    /** 当收到地图数据与当前地图不同时，自动切换到导航页 */
    private fun checkGridMapSwitch(data: RealtimeData) {
        data.gridmap?.let { grid ->
            if (grid.available && grid.width > 0) {
                val fp = "${grid.width}x${grid.height}|${grid.originX}|${grid.originY}|${grid.resolution}"
                if (fp != lastGridFingerprint) {
                    lastGridFingerprint = fp
                    // 横屏形态下「导航页」对应侧边栏的「地图」模块
                    _navigateToTab.value = com.subei.ros2grindmaster.R.id.navigation_grinder_map
                }
            }
        }
    }

    /** 后台切换地图时只同步轻量身份信息；地图大对象由可见页面按需加载。 */
    private fun syncSelectedMap(data: RealtimeData) {
        data.selectedMap?.let { mapName ->
            if (mapName != lastSelectedMap) {
                lastSelectedMap = mapName
                RobotManager.syncSelectedMapSelection(mapName, data.selectedMapDisplayName)
            }
        }
    }

    /** 重置检测状态（连接断开/重连时） */
    fun resetDetectionState() {
        lastSelectedMap = null
        lastGridFingerprint = ""
    }

    /** 消耗 Tab 导航事件 */
    fun consumeNavigateTab() {
        _navigateToTab.value = null
    }

    /** 发布回复错误事件 */
    fun postReplyError(message: String) {
        _uiEvent.tryEmit(MainUiEvent.ShowReplyError(message))
    }
}

/** MainActivity 层级的一次性 UI 事件 */
sealed class MainUiEvent {
    data object NavigateToNavigation : MainUiEvent()
    data class ShowReplyError(val message: String) : MainUiEvent()
}
