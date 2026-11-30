"""状态数据构建 — api.py 和 ws.py 共享，避免重复"""

import math

import psutil

from .robot_state import robot_state
from .robot_err import robot_err
# 变频器量程来自**机型专属包**（ros/vendors/grinder）；删掉该包后降级为 {}，
# 状态里的 vfd 段只剩实时值、不带量程（App 需自行兜底）。
try:
    from ..vendors.grinder.vfd_hw import VFD_LIMITS
except ImportError:  # pragma: no cover —— 仅在删除机型包后触发
    VFD_LIMITS = {}
from ...common import log
from ...commonIot import util_iso_time


def _round_pts(pts, ndigits: int = 2) -> list:
    """规整二维点列表：对每个点的 x/y 四舍五入，无效点原样返回"""
    if not pts:
        return pts
    try:
        out = []
        for p in pts:
            if isinstance(p, (list, tuple)) and len(p) >= 2:
                head = [round(float(p[0]), ndigits), round(float(p[1]), ndigits)]
                if len(p) > 2:
                    head.extend(list(p[2:]))
                out.append(type(p)(head) if isinstance(p, tuple) else head)
            else:
                out.append(p)
        return out
    except Exception:
        return pts


def _round_labels(labels, ndigits: int = 2) -> list:
    """规整段标签列表 [(idx,x,y),...]：对 x/y 四舍五入"""
    if not labels:
        return labels
    try:
        out = []
        for l in labels:
            if isinstance(l, (list, tuple)) and len(l) >= 3:
                head = [int(l[0]), round(float(l[1]), ndigits), round(float(l[2]), ndigits)]
                if len(l) > 3:
                    head.extend(list(l[3:]))
                out.append(type(l)(head) if isinstance(l, tuple) else head)
            else:
                out.append(l)
        return out
    except Exception:
        return labels


def sanitize_float(v: float):
    """单个浮点规整：接近整数取整；否则最多保留 4 位小数。

    坐标 0.1mm、角度 1e-4 rad 精度对 App 显示与绘图足够，
    避免 JSON 里出现 2.1700328984693926 这类长尾（也显著缩小 WS 包体）。
    NaN/Inf 原样返回，保持既有行为。
    """
    if math.isnan(v) or math.isinf(v):
        return v
    if abs(v - round(v)) < 1e-9:
        return round(v)
    r2 = round(v, 2)
    if abs(v - r2) < 1e-9:
        return r2
    return round(v, 4)


def sanitize_floats(obj):
    """递归规整嵌套结构中的所有浮点（供 App / MQTT 使用）。

    非原地修改：返回全新的 dict/list，避免污染 ros_bridge / robot_state 的缓存对象。
    """
    if isinstance(obj, float):
        return sanitize_float(obj)
    if isinstance(obj, dict):
        return {k: sanitize_floats(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        cleaned = [sanitize_floats(v) for v in obj]
        return type(obj)(cleaned) if isinstance(obj, tuple) else cleaned
    return obj


def _build_uptime() -> dict:
    uptime = robot_state.uptime_seconds
    return {
        "hours": int(uptime // 3600),
        "minutes": int((uptime % 3600) // 60),
        "seconds": int(uptime % 60),
        "total": uptime,
    }


def _build_system() -> dict:
    # current_time 是**时刻**类字段（协议 00 § 时间）：一律 ISO 8601 带偏移字符串，
    # 不允许 `yyyy-MM-dd HH:mm:ss` 这类空格分隔、无时区的写法
    return {
        "cpu_usage": psutil.cpu_percent(interval=None),
        "memory_usage": psutil.virtual_memory().percent,
        "current_time": util_iso_time(),
    }


def quaternion_to_yaw(x, y, z, w):
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def get_mode_direction(linear_actual, angular_actual):
    threshold_linear = 0.01
    threshold_angular = 0.05

    if abs(linear_actual) > threshold_linear:
        mode = "移动"
        direction = "前进" if linear_actual > 0 else "后退"
    elif abs(angular_actual) > threshold_angular:
        mode = "移动"
        direction = "左转" if angular_actual > 0 else "右转"
    else:
        mode = "静止"
        direction = "停止"
    return mode, direction


def build_status_data(extra: dict = None, include_diag: bool = True) -> dict:
    """构建完整的状态数据，api 和 ws 共用

    include_diag=False 跳过 robot_err / msg_status 这两份"全表遍历"快照：
    WS 增量广播既不发 robot_err（每拍 pop 掉），也不发 msg_status（在
    HIGH_FREQ_FIELDS 里被跳过），带上是纯浪费。REST /status、MQTT 用默认 True。
    """
    from .. import ros_bridge, ros_lifecycle
    from ..config import SIMULATION_MODE as _SIM

    if _SIM:
        # 模拟模式：所有子结构从 simulation 模块统一生成
        from .simulation import build_simulated_status_snapshot
        _sim = build_simulated_status_snapshot()
        odom = _sim["odom"]
        map_pose = _sim["map_pose"]
        nav_info = _sim["nav"]
        lift_status = _sim["lift"]
        chassis_fb = _sim["chassis_fb"]
        ros2_info = _sim["ros2"]
        msg_status = _sim["msg_status"] if include_diag else None
        snap = _sim["snap"]
    else:
        odom = ros_bridge.get_odom()
        map_pose = ros_bridge.get_map_pose()
        nav_info = ros_bridge.get_nav_info()
        lift_status = ros_bridge.get_lift_status()
        ros2_info = ros_lifecycle.get_ros2_info()
        msg_status = ros_bridge.get_msg_status() if include_diag else None
        snap = robot_state.snapshot()
        chassis_fb = robot_state.get_chassis_fb_snapshot()

    motion_state, direction = get_mode_direction(
        odom.get("linear_actual", 0.0), odom.get("angular_actual", 0.0)
    )

    # 置信度百分比
    from ..vendors.grinder.job_utils import ndt_score_to_percent, can_start_navigation
    _raw_conf = snap.get("ndt_confidence_raw", 0.0)
    _conf_percent = ndt_score_to_percent(_raw_conf)
    _loc_state, _loc_source = robot_state.localization_state()
    _start_navigation_allowed = (
        _loc_state == "healthy" and can_start_navigation(_raw_conf)
    )
    # 磨盘上装实时状态（含工艺参数数据源），供 grinder 子对象使用
    _gsnap = robot_state.get_grinder_snapshot()

    data = {
        "linear_x": snap["command_linear"],
        "angular_z": snap["command_angular"],
        "uptime": _build_uptime(),
        "message_count": snap["message_count"],
        "system": _build_system(),
        "client_count": snap["client_count"],
        "odom": odom,
        "map_pose": map_pose,
        "robot_mode": snap["robot_mode"],
        "robot_status": snap["robot_status"],
        "robot_status_reason": snap["robot_status_reason"],
        "robot_err": robot_err.full_snapshot() if include_diag else None,
        "motion_state": motion_state,
        "robot_direction": direction,
        "ros2": ros2_info,
        "nav": nav_info,
        "lift": lift_status,
        "chassis_fb": chassis_fb,
        "msg_status": msg_status,
        "selected_map": snap["selected_map"],
        "selected_map_display_name": snap["selected_map_display_name"],
        "origin_required": snap["origin_required"],
        # 多端急停/视角同步：任一客户端急停或旋转地图后上报，其它客户端读同一份
        "estop_active": snap.get("estop_active", False),
        "map_view_yaw_deg": snap.get("map_view_yaw_deg", 0.0),
        # ── 作业机专用：VFD 状态 ──
        # 直接取 get_vfd_snapshot：母线电压/电流/转速已按新接口优先（/grinder/bus_voltage、/grinder/vfd_current、/grinder/disc_rpm）
        # 量程随响应下发（唯一来源 = utils/vfd_hw.py），App 滑条以此校准，
        # App 内 Config.kt / layout 的同名值只是离线兜底
        "vfd": {**robot_state.get_vfd_snapshot(), **VFD_LIMITS},
        "wheel_rpm": list(snap.get("wheel_rpm", [0.0, 0.0])),
        # ── 作业机专用：顶层冗余字段（前端 RealtimeData 从顶层读取，与 grinder 子对象保持一致）──
        "path_variant": snap.get("path_variant", 1),
        "segment_progress": snap.get("segment_progress", ""),
        "job_state": snap.get("job_state", robot_state.job_state),
        # 是否有"上次作业被断电/重启打断、待用户确认继续/放弃"的现场（App 开机弹框依据）
        "resume_pending": robot_state.resume_pending,
        "localization": {
            "state": _loc_state,
            "source": _loc_source,
            "loc_status": robot_state.loc_status,
        },
        "ndt_confidence": {
            "raw_score": round(_raw_conf, 3),
            "confidence_percent": _conf_percent,
            "start_navigation_allowed": _start_navigation_allowed,
        },
        # ── 作业机专用：路径/作业/置信度 ──
        "grinder": {
            "path_variant": snap.get("path_variant", 1),
            "edge_sweep": snap.get("edge_sweep", robot_state.edge_sweep),
            "working_width": snap.get("working_width", 2.0),
            "robot_width": snap.get("robot_width", 2.5),
            # Shared by every connected tablet.  These values must come from
            # the robot snapshot so a second UI cannot silently display or
            # re-send a stale speed.
            "work_speed": robot_state.work_speed,
            "turn_speed": robot_state.turn_speed,
            "obstacle_mode": snap.get("obstacle_mode", "stop"),
            "servo_mode": snap.get("servo_mode", "manual"),
            "segment_progress": snap.get("segment_progress", ""),
            "job_state": snap.get("job_state", robot_state.job_state),
            "resume_pending": robot_state.resume_pending,
            "ndt_confidence_raw": round(_raw_conf, 3),
            "ndt_confidence_percent": _conf_percent,
            "start_navigation_allowed": _start_navigation_allowed,
            "full_path_pts": _round_pts(snap.get("full_path_pts", robot_state.full_path_pts)),
            "full_path_variant": snap.get("full_path_variant", robot_state.full_path_variant),
            "segment_labels": _round_labels(snap.get("segment_labels", robot_state.segment_labels)),
            "region_polygon": _round_pts(snap.get("region_polygon", robot_state.region_polygon)),
            "vfd_status": snap.get("vfd_status", robot_state.vfd_status_str),
            # ── 磨盘上装实时状态（get_grinder_snapshot 补充：工艺参数 + aux 升降开关）──
            "head_lift_state": _gsnap.get("head_lift_state", 0),
            "grinder_runtime_min": _gsnap.get("grinder_runtime_min", 0.0),
            "grinder_wear_pct": _gsnap.get("grinder_wear_pct", 0.0),
            "pressure_level": _gsnap.get("pressure_level", 0),
            "current_pressure": _gsnap.get("current_pressure", 0.0),
        },
        # ── 作业机专用：辅助设备开关 + IO 状态表 + 区域统计 ──
        "aux": robot_state.get_aux_snapshot(),
        "io": robot_state.get_io_status(),
        "region_stats": robot_state.get_region_stats(),
    }
    if extra:
        data.update(extra)
    # 统一规整浮点精度后再对外输出（REST /status、WS 推送、MQTT 共用），
    # 避免 App 收到 2.1700328984693926 这类长尾小数
    return sanitize_floats(data)


def log_move_action(linear_x: float, angular_z: float) -> str:
    """记录移动指令日志，返回 direction 字符串（api/ws 共用）"""
    if linear_x > 0:
        direction = "前进"
    elif linear_x < 0:
        direction = "后退"
    elif angular_z > 0:
        direction = "左转"
    elif angular_z < 0:
        direction = "右转"
    else:
        direction = "停止"
    # level="INFO" 固定：默认日志级别 INFO 下 TX 会被自动判成 DEBUG 而丢弃，导致手动指令日志不落盘
    log("cmd", "TX", f"{direction} linear={linear_x:.2f} angular={angular_z:.2f}", console=False, level="INFO")
    return direction


def log_stop_action(is_emergency: bool = False):
    """记录停止指令日志（api/ws 共用）"""
    msg = "紧急停止" if is_emergency else "停止"
    log("cmd", "STOP", msg, console=False)
