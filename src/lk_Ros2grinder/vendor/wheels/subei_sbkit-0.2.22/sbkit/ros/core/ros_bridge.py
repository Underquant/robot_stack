"""ROS 桥接层 — 模块级封装函数 + 统一 re-export，供 api/ws/slam 等模块引用

所有外部模块通过 `from sbkit.ros import ros_bridge` 使用本模块的公共接口，
而不是直接访问 twist_node 的内部类或变量。
"""

from ..state.robot_state import robot_state, RobotMode
from ..state.robot_msg import robot_msg
from . import ros_twist as _tn
from ...common import log
from ...common import ok_result, err_result


# ════════════════════ 里程计 ════════════════════

def get_odom() -> dict:
    """获取里程计快照

    Returns:
        {"x", "y", "yaw", "yaw_deg", "linear_actual", "angular_actual", "total_distance"}
    """
    if _tn.twist_publisher:
        return _tn.twist_publisher.get_odom_snapshot()
    return {"x": 0, "y": 0, "yaw": 0, "yaw_deg": 0, "linear_actual": 0, "angular_actual": 0, "total_distance": 0}


# ════════════════════ map 帧位置 ════════════════════

def get_map_pose() -> dict:
    """获取机器人在地图坐标系（map 帧）中的位置

    由 TF map→base_link 定时查询更新，有定位时才可用。
    Returns:
        {"x", "y", "yaw", "yaw_deg", "available"}
    """
    x = robot_state.map_x
    y = robot_state.map_y
    yaw = robot_state.map_yaw
    import math
    return {
        "x": x, "y": y, "yaw": yaw,
        "yaw_deg": float(round(math.degrees(yaw), 2)),
        "available": robot_state.map_pose_available,
    }


def get_raw_map_pose() -> dict:
    """读取未经 odom_offset 修正的原始 ``map -> base_link`` 位姿。"""
    if _tn.twist_publisher:
        return _tn.twist_publisher.get_raw_tf_pose()
    return {
        "x": 0.0, "y": 0.0, "yaw": 0.0,
        "yaw_deg": 0.0, "available": False,
    }


# ════════════════════ 底盘反馈 ════════════════════

def get_chassis_fb() -> dict:
    """获取底盘反馈数据快照

    由 twist_node 的回调负责写入 robot_state，这里只读不写，避免覆盖持久化恢复的值。
    """
    return robot_state.get_chassis_fb_snapshot()


# ════════════════════ 消息订阅状态 ════════════════════

def get_msg_status() -> dict:
    """获取所有跟踪话题的订阅状态（是否有订阅 + 是否在响应）"""
    return robot_msg.full_snapshot()


# ════════════════════ 导航 ════════════════════

def get_nav_info() -> dict:
    """获取导航状态信息"""
    if not _tn.twist_publisher:
        return {
            "strategy": "action",
            "active": False, "stage": "idle",
            "goal_x": 0, "goal_y": 0,
            "obstacle_detected": False, "obstacle_distance": 0,
            "obstacle_direction": "", "progress": 0, "action_stage": "",
        }
    return _tn.twist_publisher.get_nav_status()


def set_nav_goal(goal_x: float, goal_y: float) -> dict:
    """设置导航目标点"""
    if robot_state.is_charging:
        return err_result("充电中禁止导航")
    if not _tn.twist_publisher:
        return err_result("ROS2 节点未初始化")
    return _tn.twist_publisher.set_nav_goal(goal_x, goal_y)


def cancel_nav() -> dict:
    """取消导航"""
    if not _tn.twist_publisher:
        return err_result("ROS2 节点未初始化")
    return _tn.twist_publisher.cancel_nav()


# ════════════════════ 模式切换 ════════════════════

def set_robot_mode(mode_str: str) -> dict:
    """切换机器人顶层模式

    Args:
        mode_str: "idle" / "manual" / "mapping" / "navigation"

    Returns:
        {"status": "success", "mode": ...} 或 err_result
    """
    try:
        mode = RobotMode(mode_str)
    except ValueError:
        return err_result(f"无效模式: {mode_str}，可选: idle, manual, mapping, navigation")
    if mode != RobotMode.IDLE and robot_state.is_charging:
        return err_result("充电中禁止切换模式")
    if robot_state.robot_mode == mode:
        return ok_result(f"已在 {mode_str} 模式")
    # set_mode 会拒绝"非空闲模式之间"的切换：必须区分"已在目标模式"与"被其他模式占用"，
    # 否则作业/导航/建图中请求切换会被误报成"已在 xxx 模式"，App 显示的状态与实际不符
    if not robot_state.set_mode(mode):
        return err_result(f"当前处于 {robot_state.robot_mode_str}，请先回到空闲再切换")
    log.info(f"机器人模式已切换: {mode_str}")
    return ok_result({"mode": mode_str})


# ════════════════════ 升降状态（主控资料无升降接口，仅读 robot_state）════════════════════

def get_lift_status() -> dict:
    """获取升降平台状态

    Returns:
        {"state": int}  0=停止, 1=升起中, 2=下降中
    """
    return robot_state.get_lift_snapshot()


# ════════════════════ 动态话题发布 / 订阅（薄封装到 twist_publisher）════════════════════

def publish_topic(topic: str, type_str: str, payload: dict) -> None:
    """
    按字符串类型动态发布 ROS 话题。
    - topic: "/xxx"
    - type_str: "std_msgs/String" / "geometry_msgs/Twist" / "nav_msgs/Path" / ...
    - payload: 字典形式消息体
    """
    if not _tn.twist_publisher:
        from ..state.robot_msg import robot_msg as _rm
        try:
            _rm.on_publish(topic)
        except Exception:
            pass
        log("ros_bridge", "SKIP", f"[未初始化] publish {topic} ({type_str})")
        return
    _tn.twist_publisher.publish_topic(topic, type_str, payload)


def topic_subscription_count(topic: str, type_str: str) -> int:
    """返回话题当前已发现的订阅者数；ROS 节点未初始化时返回 0。"""
    if not _tn.twist_publisher:
        return 0
    return _tn.twist_publisher.topic_subscription_count(topic, type_str)


def get_last_message(topic: str):
    """
    获取话题最新消息（按 get_last_message 的 payload 形式），
    首次访问时如未订阅会自动创建 Float32/String 类型的动态订阅。
    """
    if not _tn.twist_publisher:
        return None
    return _tn.twist_publisher.get_last_message(topic)


# ════════════════════ 重新导出（供 slam.py 等统一引用）═══════════════════

from ..actions.action_slam import (  # noqa: E402
    CMD_START_MAPPING,
    CMD_STOP_MAPPING,
    CMD_SAVE_MAP,
    send_command as send_slam_command,
)
from .ros_slam import wait_for_slam_server  # noqa: E402
from ..actions.action_nav import send_nav_command, CMD_NAV_GOTO, CMD_NAV_STOP  # noqa: E402
from ..actions.action_loc import send_loc_command, CMD_LOC_START, CMD_LOC_CANCEL, CMD_LOC_SWITCH  # noqa: E402
