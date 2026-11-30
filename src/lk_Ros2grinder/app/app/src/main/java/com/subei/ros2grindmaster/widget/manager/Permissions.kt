package com.subei.ros2grindmaster.widget.manager

/**
 * 权限常量定义
 *
 * 三类角色：
 *   1 = 管理员    — 全部权限
 *   2 = 操作员    — 手动控制 / 导航 / 标原点 / 查看执行记录（无建图/管理）
 *   3 = 只读      — 仅可查看日志
 */
object Permissions {
    /** 建图 */
    const val SLAM = "slam"
    /** 人员管理 */
    const val USER_MANAGEMENT = "user_management"
    /** 日志查看 */
    const val LOG_VIEW = "log_view"
    /** 手动控制（行走/升降） */
    const val ROBOT_CTRL = "robot_ctrl"
    /** 导航（选点导航） */
    const val NAVIGATION = "navigation"
    /** 标原点 */
    const val MAP_ORIGIN = "map_origin"
    /** 地图管理（切换地图/添加标点/管理区域） */
    const val MAP_MANAGE = "map_manage"

    /** 管理员：全部权限 */
    val ALL = listOf(
        SLAM,
        USER_MANAGEMENT, LOG_VIEW, ROBOT_CTRL, NAVIGATION,
        MAP_ORIGIN, MAP_MANAGE
    )

    /** 操作员：手动控制 / 导航 / 标原点（无建图/地图管理） */
    val OPERATOR = listOf(ROBOT_CTRL, NAVIGATION, MAP_ORIGIN)

    /** 只读：仅可查看日志 */
    val READONLY = listOf(LOG_VIEW)
}
