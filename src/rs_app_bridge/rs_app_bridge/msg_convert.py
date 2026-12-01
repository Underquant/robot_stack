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
