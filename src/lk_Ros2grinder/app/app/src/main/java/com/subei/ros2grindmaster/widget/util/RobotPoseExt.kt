package com.subei.ros2grindmaster.widget.util

import com.subei.ros2grindmaster.data.model.RealtimeData

/** 地图上机器人图标该用的位姿（栅格坐标 + 弧度朝向） */
data class RobotPose(val x: Double, val y: Double, val yaw: Double)

/**
 * 取「当前该画在地图上」的机器人位姿 —— 收敛 5 个地图页面里各写一遍的取位姿逻辑。
 *
 * 优先 [RealtimeData.mapPose]（地图坐标系）；mapPose 缺失**或** `available == false`
 * （定位丢失 / 重定位过渡态）时退回 [RealtimeData.odom]。两者都没有返回 null，
 * 调用方应保持上一帧显示。
 *
 * 两个坑：
 * 1. 必须判 `available` 而不只是判 null —— `RealtimeData.mergeWith` 让 mapPose 粘住旧值
 *    （`mapPose = mapPose ?: current.mapPose`），定位刚丢时 mapPose 仍非 null、只是
 *    available 变 false，只判 null 会卡在旧位置上不动。
 * 2. 写成 `mapPose?.let { if (it.available) {...} } ?: odom?.let {...}` 是**错的**：
 *    `let` 的返回值是 Unit，elvis 只在 mapPose 为 null 时才触发，`available == false`
 *    时既不用 mapPose 也不回落 odom（原 MapManageAreaActivity / MapManageLandmarkActivity
 *    就是这么写的，已随本次收敛修正）。
 */
fun RealtimeData?.displayPose(): RobotPose? {
    if (this == null) return null
    val mp = mapPose
    if (mp != null && mp.available) return RobotPose(mp.x, mp.y, mp.yaw)
    val od = odom ?: return null
    return RobotPose(od.x, od.y, od.yaw)
}
