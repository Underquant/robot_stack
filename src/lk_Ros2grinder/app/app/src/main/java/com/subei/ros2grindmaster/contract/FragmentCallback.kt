package com.subei.ros2grindmaster.contract

import com.subei.ros2grindmaster.ui.adapter.RobotLogAdapter
import com.subei.ros2grindmaster.network.api.ApiClient

interface FragmentCallback {
    val apiClient: ApiClient?
    val logAdapter: RobotLogAdapter
    /** 导航 Fragment 通知 Activity 更新标题栏地图名称 */
    fun onNavigationMapNameChanged(mapName: String) {}
    /** 检查当前 Fragment 是否有互动操作进行中 */
    fun isInteractiveOperationActive(): Boolean = false
    /** 取消当前 Fragment 的互动操作 */
    fun cancelInteractiveOperation() {}
}
