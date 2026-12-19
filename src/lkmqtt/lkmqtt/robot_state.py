"""机器人状态缓存（单例）+ 作业机话题订阅。

对齐 sb 项目 sbkit/ros/state/robot_state.py + vendors/grinder/bridge.py：
缓存 status 报文所需的状态字段，并订阅作业机专用 ROS 话题，把路径点/段标签/
NDT 置信度等真正接上（而非空占位）。

关键字段来源：
  - full_path_pts    /full_path (visualization_msgs/Marker)          完整扫描路径 [[x,y],...]
  - segment_labels   /segment_labels (MarkerArray)                   段标签 [(idx,x,y),...]
  - ndt_confidence   /lightning/confidence (std_msgs/Float32)        NDT 定位置信度
  - region_polygon   非 ROS 话题：由 App 经 API /selected_region 下发，本模块只缓存

ROS 依赖函数内导入，未装 ROS 也能 import（订阅自动禁用，snapshot 返回空结构）。
"""
import math
import threading
import time

try:
    import rclpy
    from rclpy.node import Node
    from nav_msgs.msg import Odometry
    _HAS_ROS = True
except Exception:
    rclpy = None
    Node = object
    _HAS_ROS = False

# 作业机话题常量（对齐 sb robot_msg.py / grinder bridge）
TOPIC_FULL_PATH = "/full_path"
TOPIC_SEGMENT_LABELS = "/segment_labels"
TOPIC_LIGHTNING_CONF = "/lightning/confidence"
TOPIC_JOINT_STATES = "/joint_states"
TOPIC_WHEEL_RPM = "/wheel_rpm"

# NDT 置信度看门狗：超过该时长无消息即归零（对齐 sb）
_NDT_CONFIDENCE_TIMEOUT = 5.0


class RobotState:
    """线程安全的状态缓存 + 可选 ROS 话题订阅。"""

    def __init__(self):
        self._lock = threading.RLock()
        self._node = None

        # 路径点 / 段标签 / 区域（核心：这些此前是空占位，现在真正接上）
        self._full_path_pts = []          # [[x,y],...] 或含 None 段边界
        self._full_path_variant = -1
        self._segment_labels = []         # [(idx,x,y),...]
        self._region_polygon = []         # [[x,y,z],...] App 下发

        # NDT 置信度（防抖 + 看门狗）
        self._ndt_confidence_raw = 0.0
        self._ndt_conf_damped = 0.0
        self._ndt_conf_damped_t = 0.0
        self._NDT_CONF_DECAY_PER_SEC = 0.1
        self._last_confidence_t = 0.0

        # 底盘/作业状态占位（业务侧可写入，缺省空值）
        self._job_state = "idle"
        self._segment_progress = ""
        self._path_variant = 1
        self._loc_status = 0

    # ---------- ROS 订阅 ----------
    def attach(self, node):
        """绑定 rclpy Node 并订阅作业机话题（幂等）。"""
        if not _HAS_ROS or node is None:
            print("[robot_state] 未检测到 ROS，跳过话题订阅")
            return
        if self._node is not None:
            return
        self._node = node

        # /full_path (Marker)
        try:
            from visualization_msgs.msg import Marker
            node.create_subscription(Marker, TOPIC_FULL_PATH, self._on_full_path, 10)
            print(f"[robot_state] 订阅 {TOPIC_FULL_PATH} (Marker)")
        except Exception as e:
            print(f"[robot_state] 订阅 {TOPIC_FULL_PATH} 失败: {e}")

        # /segment_labels (MarkerArray)
        try:
            from visualization_msgs.msg import MarkerArray
            node.create_subscription(MarkerArray, TOPIC_SEGMENT_LABELS, self._on_segment_labels, 10)
            print(f"[robot_state] 订阅 {TOPIC_SEGMENT_LABELS} (MarkerArray)")
        except Exception as e:
            print(f"[robot_state] 订阅 {TOPIC_SEGMENT_LABELS} 失败: {e}")

        # /lightning/confidence (Float32)
        try:
            from std_msgs.msg import Float32
            node.create_subscription(Float32, TOPIC_LIGHTNING_CONF, self._on_confidence, 10)
            print(f"[robot_state] 订阅 {TOPIC_LIGHTNING_CONF} (Float32)")
        except Exception as e:
            print(f"[robot_state] 订阅 {TOPIC_LIGHTNING_CONF} 失败: {e}")

        # /wheel_rpm (Float32MultiArray，可选)
        try:
            from std_msgs.msg import Float32MultiArray
            node.create_subscription(Float32MultiArray, TOPIC_WHEEL_RPM, self._on_wheel_rpm, 10)
            print(f"[robot_state] 订阅 {TOPIC_WHEEL_RPM} (Float32MultiArray)")
        except Exception as e:
            print(f"[robot_state] 订阅 {TOPIC_WHEEL_RPM} 失败: {e}")

    # ---------- 回调 ----------
    def _on_full_path(self, msg):
        try:
            points = [(p.x, p.y) for p in msg.points]
        except Exception:
            points = []
        with self._lock:
            self._full_path_pts = [[round(float(p[0]), 2), round(float(p[1]), 2)]
                                   for p in points]
            self._full_path_variant = int(self._path_variant) if points else -1

    def _on_segment_labels(self, msg):
        try:
            labels = [(m.id, m.pose.position.x, m.pose.position.y) for m in msg.markers]
        except Exception:
            labels = []
        with self._lock:
            self._segment_labels = [(int(l[0]), round(float(l[1]), 2), round(float(l[2]), 2))
                                    for l in labels]

    def _on_confidence(self, msg):
        raw = float(msg.data)
        now = time.time()
        with self._lock:
            self._last_confidence_t = now
            if self._ndt_conf_damped_t > 0:
                dt = now - self._ndt_conf_damped_t
                damped = max(raw, self._ndt_conf_damped - self._NDT_CONF_DECAY_PER_SEC * dt)
            else:
                damped = raw
            self._ndt_conf_damped = damped
            self._ndt_conf_damped_t = now
            self._ndt_confidence_raw = damped

    def _on_wheel_rpm(self, msg):
        try:
            rpm = list(msg.data)
        except Exception:
            rpm = []
        with self._lock:
            self._wheel_rpm = rpm

    # ---------- 对外写接口（供 App 下发 region_polygon 等）----------
    def set_region_polygon(self, polygon: list):
        normalized = []
        for p in polygon or []:
            if isinstance(p, (list, tuple)) and len(p) >= 2:
                head = [round(float(p[0]), 2), round(float(p[1]), 2)]
                if len(p) > 2:
                    head.extend(list(p[2:]))
                normalized.append(head)
        with self._lock:
            changed = normalized != self._region_polygon
            self._region_polygon = normalized
            if changed:
                self._full_path_pts = []
                self._full_path_variant = -1

    def set_job_state(self, state: str):
        with self._lock:
            self._job_state = str(state or "idle")

    def set_segment_progress(self, text: str):
        with self._lock:
            self._segment_progress = str(text or "")

    # ---------- 看门狗（定时器调用）----------
    def check_confidence_timeout(self):
        """NDT 置信度看门狗：话题超时无消息即归零，避免残留旧分。"""
        now = time.time()
        with self._lock:
            if now - self._last_confidence_t <= _NDT_CONFIDENCE_TIMEOUT:
                return
            if self._ndt_confidence_raw <= 0.0:
                return
            self._ndt_confidence_raw = 0.0
            self._ndt_conf_damped = 0.0
            self._ndt_conf_damped_t = 0.0

    # ---------- 快照 ----------
    def snapshot(self) -> dict:
        with self._lock:
            return {
                "full_path_pts": [list(p) if isinstance(p, (list, tuple)) else p
                                  for p in self._full_path_pts],
                "full_path_variant": self._full_path_variant,
                "segment_labels": [list(l) for l in self._segment_labels],
                "region_polygon": [list(p) for p in self._region_polygon],
                "ndt_confidence_raw": round(self._ndt_confidence_raw, 3),
                "job_state": self._job_state,
                "segment_progress": self._segment_progress,
                "path_variant": self._path_variant,
                "loc_status": self._loc_status,
                "wheel_rpm": list(getattr(self, "_wheel_rpm", [0.0, 0.0])),
            }

    def grinder_snapshot(self) -> dict:
        """磨盘/作业机子对象字段（缺省空结构，供 build_status_data 使用）。"""
        return {
            "path_variant": 1,
            "edge_sweep": False,
            "working_width": 2.0,
            "robot_width": 2.5,
            "work_speed": 0.0,
            "turn_speed": 0.0,
            "obstacle_mode": "stop",
            "servo_mode": "manual",
            "segment_progress": "",
            "job_state": self._job_state,
            "resume_pending": False,
            "head_lift_state": 0,
            "grinder_runtime_min": 0.0,
            "grinder_wear_pct": 0.0,
            "pressure_level": 0,
            "current_pressure": 0.0,
        }


# 全局单例
robot_state = RobotState()


__all__ = [
    "RobotState",
    "robot_state",
    "TOPIC_FULL_PATH",
    "TOPIC_SEGMENT_LABELS",
    "TOPIC_LIGHTNING_CONF",
    "TOPIC_JOINT_STATES",
    "TOPIC_WHEEL_RPM",
]
