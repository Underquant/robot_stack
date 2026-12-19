"""状态报文构建 —— 对齐 sb 项目 sbkit/ros/state/robot_utils.py 的 build_status_data。

组装 MQTT status 心跳上报所需的完整字段（36 个一级字段），数据来源：
  - odom / map_pose   pose_collector.PoseCollector（/odom_base 主源 + TF fallback）
  - 路径点/段标签/区域/置信度  robot_state（/full_path、/segment_labels、/lightning/confidence）
  - system            psutil（cpu/memory）+ ISO 时间
  - 其余子结构        robot_state 缓存（缺省空结构，业务侧逐步填充）

缺失数据一律返回空结构（空 dict / 空 list / 0.0），保证报文结构稳定、App 可解析。
"""
import math
import time
from datetime import datetime, timezone

try:
    import psutil
    _HAS_PSUTIL = True
except Exception:
    psutil = None
    _HAS_PSUTIL = False

from .robot_state import robot_state


def _now_iso() -> str:
    return datetime.now(timezone.utc).astimezone().isoformat(timespec="seconds")


def _round_pts(pts, ndigits: int = 2):
    if not pts:
        return pts
    try:
        out = []
        for p in pts:
            if isinstance(p, (list, tuple)) and len(p) >= 2:
                head = [round(float(p[0]), ndigits), round(float(p[1]), ndigits)]
                if len(p) > 2:
                    head.extend(list(p[2:]))
                out.append(head)
            else:
                out.append(p)
        return out
    except Exception:
        return pts


def _build_uptime(total: float = 0.0) -> dict:
    return {
        "hours": int(total // 3600),
        "minutes": int((total % 3600) // 60),
        "seconds": int(total % 60),
        "total": total,
    }


def _build_system() -> dict:
    cpu = psutil.cpu_percent(interval=None) if _HAS_PSUTIL else 0.0
    mem = psutil.virtual_memory().percent if _HAS_PSUTIL else 0.0
    return {
        "cpu_usage": cpu,
        "memory_usage": mem,
        "current_time": _now_iso(),
    }


def _get_mode_direction(linear_actual: float, angular_actual: float):
    threshold_linear = 0.01
    threshold_angular = 0.05
    if abs(linear_actual) > threshold_linear:
        return "移动", ("前进" if linear_actual > 0 else "后退")
    if abs(angular_actual) > threshold_angular:
        return "移动", ("左转" if angular_actual > 0 else "右转")
    return "静止", "停止"


def build_status_data(pose: dict = None, extra: dict = None) -> dict:
    """构建完整 status 数据。

    Args:
        pose: PoseCollector.snapshot() 的结果 {"odom": {...}, "map_pose": {...}}
              传 None 时 odom/map_pose 用空结构。
        extra: 可选，合并进顶层（覆盖同名字段）。
    """
    if not pose:
        pose = {}
    odom = pose.get("odom") or {
        "x": 0.0, "y": 0.0, "yaw": 0.0, "yaw_deg": 0.0,
        "linear_actual": 0.0, "angular_actual": 0.0, "total_distance": 0.0,
    }
    map_pose = pose.get("map_pose") or {
        "x": 0.0, "y": 0.0, "yaw": 0.0, "yaw_deg": 0.0, "available": False,
    }

    snap = robot_state.snapshot()
    gsnap = robot_state.grinder_snapshot()

    motion_state, direction = _get_mode_direction(
        odom.get("linear_actual", 0.0), odom.get("angular_actual", 0.0)
    )

    _raw_conf = snap.get("ndt_confidence_raw", 0.0)

    data = {
        # 指令速度（顶层冗余，App RealtimeData 从顶层读）
        "linear_x": 0.0,
        "angular_z": 0.0,
        "uptime": _build_uptime(0.0),
        "message_count": 0,
        "system": _build_system(),
        "client_count": 0,
        # ── 位姿 ──
        "odom": odom,
        "map_pose": map_pose,
        # ── 状态 ──
        "robot_mode": "idle",
        "robot_status": "idle",
        "robot_status_reason": "",
        "robot_err": {},                       # 错误码表（robot_err 全量，缺省空）
        "motion_state": motion_state,
        "robot_direction": direction,
        # ── ROS2 生命周期 ──
        "ros2": {
            "rosbag_active": False,
            "node_alive": True,
            "disk_usage": 0.0,
        },
        # ── 导航 ──
        "nav": {
            "strategy": "action",
            "active": False,
            "stage": "idle",
            "goal_x": 0.0, "goal_y": 0.0,
            "distance": 0.0, "angle_error": 0.0,
            "obstacle_detected": False,
            "obstacle_distance": 0.0,
            "obstacle_direction": "",
            "progress": 0.0,
            "action_stage": "",
            "elapsed": 0.0,
        },
        # ── 升降 ──
        "lift": {
            "current_height": 0.0,
            "target_height": 0.0,
            "state": "idle",
        },
        # ── 底盘反馈 ──
        "chassis_fb": {
            "battery_voltage": 0.0,
            "battery_current": 0.0,
            "temperature": 0.0,
        },
        # ── 消息/话题状态诊断（缺省空）──
        "msg_status": {},
        # ── 地图选择 ──
        "selected_map": "",
        "selected_map_display_name": "",
        "origin_required": False,
        "estop_active": False,
        "map_view_yaw_deg": 0.0,
        # ── 作业机：VFD 变频器 ──
        "vfd": {
            "bus_voltage": 0.0,
            "vfd_current": 0.0,
            "disc_rpm": 0.0,
            "status": "",
        },
        "wheel_rpm": snap.get("wheel_rpm", [0.0, 0.0]),
        # ── 作业机顶层冗余字段 ──
        "path_variant": snap.get("path_variant", 1),
        "segment_progress": snap.get("segment_progress", ""),
        "job_state": snap.get("job_state", "idle"),
        "resume_pending": False,
        # ── 定位状态 ──
        "localization": {
            "state": "unknown",
            "source": "",
            "loc_status": snap.get("loc_status", 0),
        },
        "ndt_confidence": {
            "raw_score": round(_raw_conf, 3),
            "confidence_percent": 0.0,
            "start_navigation_allowed": False,
        },
        # ── 作业机 grinder 子对象（含路径点/区域/段标签，真正接上）──
        "grinder": {
            "path_variant": snap.get("path_variant", 1),
            "edge_sweep": gsnap.get("edge_sweep", False),
            "working_width": gsnap.get("working_width", 2.0),
            "robot_width": gsnap.get("robot_width", 2.5),
            "work_speed": gsnap.get("work_speed", 0.0),
            "turn_speed": gsnap.get("turn_speed", 0.0),
            "obstacle_mode": gsnap.get("obstacle_mode", "stop"),
            "servo_mode": gsnap.get("servo_mode", "manual"),
            "segment_progress": snap.get("segment_progress", ""),
            "job_state": snap.get("job_state", "idle"),
            "resume_pending": False,
            "ndt_confidence_raw": round(_raw_conf, 3),
            "ndt_confidence_percent": 0.0,
            "start_navigation_allowed": False,
            # ── 路径点/区域/段标签（数据来源：/full_path、/segment_labels、App 下发）──
            "full_path_pts": _round_pts(snap.get("full_path_pts", [])),
            "full_path_variant": snap.get("full_path_variant", -1),
            "segment_labels": snap.get("segment_labels", []),
            "region_polygon": _round_pts(snap.get("region_polygon", [])),
            "vfd_status": "",
            # ── 磨盘上装实时状态（缺省空）──
            "head_lift_state": gsnap.get("head_lift_state", 0),
            "grinder_runtime_min": gsnap.get("grinder_runtime_min", 0.0),
            "grinder_wear_pct": gsnap.get("grinder_wear_pct", 0.0),
            "pressure_level": gsnap.get("pressure_level", 0),
            "current_pressure": gsnap.get("current_pressure", 0.0),
        },
        # ── 辅助设备开关 + IO + 区域统计（缺省空）──
        "aux": {},
        "io": {},
        "region_stats": {},
    }
    if extra:
        data.update(extra)
    return data


__all__ = ["build_status_data"]
