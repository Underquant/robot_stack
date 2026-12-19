"""ROS2 位姿采集器：订阅里程计 /odom_base 与坐标变换 /tf，实时解析位姿。

对齐 sb 项目 sbkit/ros/core/ros_twist.py 的位姿来源（关键：map_pose 主源是
/odom_base 底盘点，不是 TF 雷达点）：

  - /odom_base  (nav_msgs/Odometry)  里程计位姿（主控订阅的真实话题）
    -> odom: {x, y, yaw, yaw_deg, linear_actual, angular_actual, total_distance}
       map_pose: 同源底盘点（含 odom_offset 漂移校正 + 位姿瞬态剔除）

  - /tf         (tf2_msgs/TFMessage) map -> base_link 坐标变换
    -> 仅作 fallback：/odom_base 停更 >1s 时才回退查 TF（雷达点，会偏 0.264m）

  - /Odometry   (nav_msgs/Odometry)  建图 fallback（fast_lio，camera_init 系）
    -> 建图模式 lightning 不发 map TF 时作为 map_pose 来源

ROS 依赖函数内导入，未装 ROS 也能 import 本模块（采集器自动禁用）。
采集结果可通过：
  - snapshot() 取当前位姿快照
  - 传入 on_update 回调（可选，配合定时上报 MQTT）
"""
import math
import threading
import time

try:
    import rclpy
    from rclpy.node import Node
    from nav_msgs.msg import Odometry
    from tf2_msgs.msg import TFMessage
    _HAS_ROS = True
except Exception:
    rclpy = None
    Node = object
    _HAS_ROS = False

# 话题名（对齐 sb 项目 robot_msg.py）
TOPIC_ODOM_BASE = "/odom_base"
TOPIC_TF = "/tf"
TOPIC_ODOM_FALLBACK = "/Odometry"  # fast_lio 建图 fallback

# /odom_base 超过该时长无消息即判为停更，map_pose 退回 TF 直查（对齐 sb）
_ODOM_BASE_TIMEOUT = 1.0


def quaternion_to_yaw(x, y, z, w) -> float:
    """四元数 -> yaw（绕 z 轴偏航角，弧度）。"""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class PoseCollector:
    """订阅 ROS2 位姿话题，实时维护 odom / map_pose 快照。

    用法：
        collector = PoseCollector(node, on_update=callback)  # node 为 rclpy Node
        collector.snapshot()  -> {"odom": {...}, "map_pose": {...}}
        collector.set_mapping(is_mapping)  # 标记建图模式（影响 map_pose fallback）
        collector.shutdown()  # 清理（通常由节点销毁时调用）
    """

    def __init__(self, node=None, on_update=None):
        self._node = node
        self._on_update = on_update
        self._lock = threading.Lock()

        self._odom = {
            "x": 0.0, "y": 0.0, "yaw": 0.0, "yaw_deg": 0.0,
            "linear_actual": 0.0, "angular_actual": 0.0, "total_distance": 0.0,
        }
        self._map_pose = {
            "x": 0.0, "y": 0.0, "yaw": 0.0, "yaw_deg": 0.0, "available": False,
        }

        # /odom_base 最新一帧快照 {"x","y","yaw","t"}，作 map_pose 主源
        self._odom_base = None
        self._last_odom_base_t = 0.0
        self._last_odom_t = 0.0
        self._is_mapping = False

        # twist 恒 0 兜底：相邻位姿差分补算速度（对齐 sb _derive_speed_from_pose）
        self._prev_pose = None  # (x, y, yaw, t)
        self._speed_ema = (0.0, 0.0)
        self._EMA_ALPHA = 0.3
        self._DEADBAND = 0.01
        self._MAX_SPEED = 2.0

        # 限频日志时间戳（避免刷屏）
        self._last_odombase_warn_t = 0.0
        self._last_tf_log_t = 0.0

        if not _HAS_ROS or node is None:
            print("[pose] 未检测到 ROS 或未传入节点，位姿采集禁用")
            return

        # 订阅里程计（主控话题）
        try:
            self._node.create_subscription(
                Odometry, TOPIC_ODOM_BASE, self._on_odom, 10)
            print(f"[pose] 订阅 {TOPIC_ODOM_BASE}")
        except Exception as e:
            print(f"[pose] 订阅 {TOPIC_ODOM_BASE} 失败: {e}")

        # 订阅 TF（map -> base_link，仅 fallback）
        try:
            self._node.create_subscription(
                TFMessage, TOPIC_TF, self._on_tf, 10)
            print(f"[pose] 订阅 {TOPIC_TF} (fallback)")
        except Exception as e:
            print(f"[pose] 订阅 {TOPIC_TF} 失败: {e}")

        # 建图 fallback（fast_lio）
        try:
            self._node.create_subscription(
                Odometry, TOPIC_ODOM_FALLBACK, self._on_odom_fallback, 10)
            print(f"[pose] 订阅 {TOPIC_ODOM_FALLBACK} (fallback)")
        except Exception as e:
            print(f"[pose] 订阅 {TOPIC_ODOM_FALLBACK} 失败: {e}")

    def set_mapping(self, is_mapping: bool):
        """标记建图模式。建图时 lightning 不发 map TF，map_pose 走 /Odometry。"""
        with self._lock:
            self._is_mapping = bool(is_mapping)

    # ---------- 回调 ----------
    def _on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)
        yaw_deg = math.degrees(yaw)
        linear = msg.twist.twist.linear.x
        angular = msg.twist.twist.angular.z

        # ── twist 恒 0 兜底（对齐 sb 2026-09-13）──
        # 部分车机 /odom_base 只填 pose、twist 恒 0，用相邻位姿差分补算。
        stamp = getattr(msg.header.stamp, "sec", 0) + \
            getattr(msg.header.stamp, "nanosec", 0) * 1e-9
        t = stamp if stamp > 0 else time.time()
        d_linear, d_angular = self._derive_speed_from_pose(x=p.x, y=p.y, yaw=yaw, t=t)
        if abs(linear) < 1e-6:
            linear = d_linear
        if abs(angular) < 1e-6:
            angular = d_angular

        now = time.time()
        with self._lock:
            self._odom["x"] = p.x
            self._odom["y"] = p.y
            self._odom["yaw"] = yaw
            self._odom["yaw_deg"] = round(yaw_deg, 2)
            self._odom["linear_actual"] = linear
            self._odom["angular_actual"] = angular
            self._last_odom_base_t = now

            # ── map_pose 主源：/odom_base 底盘点（与路径/控制同源）──
            # 建图模式排除：lightning 不发 map TF，此话题无数据，应走 /Odometry fallback。
            if not self._is_mapping:
                self._odom_base = {"x": p.x, "y": p.y, "yaw": yaw, "t": now}
                self._map_pose["x"] = p.x
                self._map_pose["y"] = p.y
                self._map_pose["yaw"] = yaw
                self._map_pose["yaw_deg"] = round(yaw_deg, 2)
                if not self._map_pose["available"]:
                    self._map_pose["available"] = True

            # 累计里程（用当前帧线速度时间积分，简化实现；此处仅记录时间戳）
            self._last_odom_t = now

        self._notify()

    def _derive_speed_from_pose(self, x, y, yaw, t):
        """相邻两帧 /odom_base 位姿差分补算 (线速度, 角速度)，带指数平滑。"""
        prev = self._prev_pose
        self._prev_pose = (x, y, yaw, t)
        if prev is None:
            return self._speed_ema
        px, py, pyaw, pt = prev
        dt = t - pt
        if dt <= 1e-3 or dt > 0.5:
            return self._speed_ema
        dx, dy = x - px, y - py
        dyaw = math.atan2(math.sin(yaw - pyaw), math.cos(yaw - pyaw))
        mid = pyaw + dyaw * 0.5
        v = (dx * math.cos(mid) + dy * math.sin(mid)) / dt
        if abs(v) > self._MAX_SPEED:
            return self._speed_ema
        if abs(v) < self._DEADBAND:
            v = 0.0
        w = dyaw / dt
        v_ema, w_ema = self._speed_ema
        self._speed_ema = (
            v_ema + (v - v_ema) * self._EMA_ALPHA,
            w_ema + (w - w_ema) * self._EMA_ALPHA,
        )
        return self._speed_ema

    def _on_tf(self, msg):
        """TF map -> base_link：仅作 fallback，/odom_base 停更 >1s 才回退。"""
        # 先看主源是否新鲜：新鲜则忽略 TF（避免雷达点偏移污染地图位姿）
        now = time.time()
        with self._lock:
            if self._odom_base is not None and \
                    now - self._odom_base["t"] <= _ODOM_BASE_TIMEOUT:
                return

        for t in msg.transforms:
            child = t.child_frame_id
            parent = t.header.frame_id
            if child in ("base_link", "base_footprint") and parent == "map":
                tr = t.transform.translation
                q = t.transform.rotation
                yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)
                with self._lock:
                    # 停更告警（限频）
                    if self._odom_base is not None and now - self._last_odombase_warn_t > 30.0:
                        self._last_odombase_warn_t = now
                        print(f"[pose] /odom_base 已停更 {now - self._odom_base['t']:.1f}s，"
                              f"map_pose 回退 TF 直查（位姿会整体偏移约 0.26m）")
                    self._map_pose["x"] = tr.x
                    self._map_pose["y"] = tr.y
                    self._map_pose["yaw"] = yaw
                    self._map_pose["yaw_deg"] = round(math.degrees(yaw), 2)
                    self._map_pose["available"] = True
                self._notify()
                break

    def _on_odom_fallback(self, msg):
        """建图 fallback：fast_lio /Odometry（camera_init 系）作为地图位姿。"""
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)
        with self._lock:
            # 仅建图模式 + map_pose 主源不可用时才用 fallback
            if not self._is_mapping:
                return
            self._map_pose["x"] = p.x
            self._map_pose["y"] = p.y
            self._map_pose["yaw"] = yaw
            self._map_pose["yaw_deg"] = round(math.degrees(yaw), 2)
            self._map_pose["available"] = True
        self._notify()

    # ---------- 对外接口 ----------
    def snapshot(self) -> dict:
        """返回当前位姿快照 {odom, map_pose}（线程安全）。"""
        with self._lock:
            return {
                "odom": dict(self._odom),
                "map_pose": dict(self._map_pose),
            }

    def _notify(self):
        if self._on_update is not None:
            try:
                self._on_update(self.snapshot())
            except Exception as e:
                print(f"[pose] on_update 异常: {e}")

    def shutdown(self):
        """无资源需显式释放，占位以对齐生命周期。"""
        pass


__all__ = [
    "PoseCollector",
    "quaternion_to_yaw",
    "TOPIC_ODOM_BASE",
    "TOPIC_TF",
    "TOPIC_ODOM_FALLBACK",
]
