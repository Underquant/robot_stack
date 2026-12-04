"""ROS 消息 -> JSON 可序列化 dict 的小工具，路由层统一用这几个函数，
避免每个 route 自己手搓字段映射。"""
import math


def yaw_of_quat(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def pose_stamped_to_dict(msg) -> dict:
    yaw = yaw_of_quat(msg.pose.orientation)
    return {
        'frame_id': msg.header.frame_id,
        'x': msg.pose.position.x,
        'y': msg.pose.position.y,
        'yaw': yaw,
        'yaw_deg': round(math.degrees(yaw), 2),
    }


def localization_status_to_dict(msg) -> dict:
    return {
        'state': msg.state,
        'ready': bool(msg.ready),
        'confidence': round(float(msg.confidence), 1),
        'overlap': round(float(msg.overlap), 4),
        'source': msg.source,
    }


def mission_state_to_dict(msg) -> dict:
    return {
        'state': msg.state,
        'mission_id': msg.mission_id,
        'current_index': int(msg.current_index),
        'total': int(msg.total),
        'message': msg.message,
    }


def chassis_state_to_dict(msg) -> dict:
    return {
        'battery_percent': float(msg.battery_percent),
        'battery_voltage': float(msg.battery_voltage),
        'estop_pressed': bool(msg.estop_pressed),
        'motor_fault': bool(msg.motor_fault),
        'error_code': int(msg.error_code),
    }


def path_to_points(msg, max_points: int = 2000) -> list:
    """nav_msgs/Path -> App 用的 [[x, y], ...]（map 世界坐标，米）。

    coverage_node 的 /coverage/path 是 latched 的纯 Python 规划折线：清区/IDLE 时
    它发一个 header-only 的空 Path（见 coverage_node.cmd_clear / _on_box），此时返回
    []，App 侧 syncNavPath 会据此清空路径图层；规划完成后返回折线顶点。

    点数上限对齐车机 segment_planner 的 /full_path 协议（2000 点）；超出时保留首尾
    等间隔抽样，避免 WS 每 0.5s 推送超大数组。空 Path / 非法坐标一律返回 []。
    """
    poses = getattr(msg, 'poses', None) or []
    if not poses:
        return []
    pts = []
    for ps in poses:
        try:
            pos = ps.pose.position
            x, y = float(pos.x), float(pos.y)
        except (AttributeError, TypeError, ValueError):
            continue
        if not (math.isfinite(x) and math.isfinite(y)):
            continue
        pts.append([x, y])
    if not pts:
        return []
    if len(pts) <= max_points:
        return pts
    # 等间隔抽样，首尾必留（App 的段号/着色区间按点序号定义，首尾不能丢）
    last = len(pts) - 1
    return [pts[round(i * last / (max_points - 1))] for i in range(max_points)]
