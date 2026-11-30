package com.subei.ros2grindmaster.widget.manager

/**
 * 权限管理器 — 角色→权限组映射
 *
 * 角色定义（来自后端）：
 *   1 = 管理员    — 全部权限
 *   2 = 操作员    — 手动控制/导航/标原点
 *   3 = 只读      — 仅可查看日志
 *
 * 使用方式：
 *   PermissionManager.hasPermission(Permissions.SLAM)
 */
object PermissionManager {

    /** 角色 → 权限组 映射表 */
    private val rolePermissions = mapOf(
        1 to Permissions.ALL,        // 管理员 → 全部权限
        2 to Permissions.OPERATOR,   // 操作员 → 手动控制/导航/标原点
        3 to Permissions.READONLY    // 只读   → 仅查看日志
    )

    /** 获取当前角色的权限列表 */
    private fun currentPermissions(): List<String> {
        val role = TokenManager.getRole()
        return rolePermissions[role] ?: Permissions.OPERATOR
    }

    /** 当前角色是否拥有指定权限 */
    fun hasPermission(permission: String): Boolean {
        return permission in currentPermissions()
    }
}
