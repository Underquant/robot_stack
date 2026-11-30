"""ROS2 TwistPublisher 节点 — 订阅/发布 + Action/Service 客户端"""

from __future__ import annotations

import json
import math
import os
import threading
import time
from datetime import datetime

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

from ..state.robot_state import robot_state, RobotMode
from ..state.robot_utils import quaternion_to_yaw
from ..state import log_events  # 车机节点日志事件桥 (落库回调由 app 层注册)
from ..state.robot_msg import robot_msg, TOPIC_TF, TOPIC_ODOM_BASE, TOPIC_CMD_VEL_MANUAL
try:
    from ..vendors.grinder.bridge import GrinderBridgeMixin
except ImportError:
    class GrinderBridgeMixin:
        def _init_grinder_subscriptions(self, qos):
            return None
from ...common import log
from ...common import err_result, ok_result
from ..config import LOG_DIR, MANUAL_CMD_TIMEOUT_MS, MAX_ANGULAR, MAX_LINEAR
from ..hardware import VelocityCommand
from ..motion_authority import MOTION_AUTHORITY, SOURCE_MANUAL, MotionLease
from ..motion_safety import MotionLimits, MotionSafetySupervisor
from .. import check_action_timeout

from .msg_types import _dict_to_msg, _msg_to_payload, _resolve_msg_class

# ── TF2 坐标变换（可选）──
_HAS_TF2 = False
try:
    import tf2_ros
    from tf2_ros.buffer import Buffer
    from tf2_ros.transform_listener import TransformListener
    _HAS_TF2 = True
except (ModuleNotFoundError, ImportError):
    tf2_ros = None
    Buffer = None
    TransformListener = None

# ── 底盘反馈数据日志 ──
_fb_log_last_write: dict[str, float] = {}
_log_dir = LOG_DIR


def _fb_log_due(name: str) -> bool:  # 限频闸门：同一 topic 每秒最多写一次
    """距上次写该 topic 的反馈日志已满 1s 才返回 True。

    调用方必须在**构造 data 之前**先过这道闸门：否则限频只挡住了写盘，
    每帧的 json.dumps / 字符串拼接照样白算（odom 是 50Hz）。
    """
    now = time.time()
    if now - _fb_log_last_write.get(name, 0) < 1.0:
        return False
    _fb_log_last_write[name] = now
    return True


def _write_fb_log(name: str, data: str) -> None:  # 反馈数据写日志文件
    """将反馈数据写入按日分割的日志文件"""
    # 按日期分目录存储：logs/YYYYMMDD/msg_{name}.log
    day_dir = os.path.join(_log_dir, datetime.now().strftime('%Y%m%d'))
    os.makedirs(day_dir, exist_ok=True)
    path = os.path.join(day_dir, f"msg_{name}.log")
    try:
        with open(path, 'a') as f:
            f.write(f"[{datetime.now().strftime('%H:%M:%S.%f')[:12]}] {data}\n")
    except OSError:
        pass


twist_publisher: TwistPublisher | None = None
"""全局 TwistPublisher 单例"""


class TwistPublisher(GrinderBridgeMixin, Node):
    """ROS2 主节点 — 订阅 + /cmd_vel 发布 + Action/Service 客户端"""

    # 快定时器周期（秒）。rclpy 每次唤醒都要重建 wait set（实测约 0.21ms 固定 + 每订阅
    # 0.014ms），50Hz 空转 24 个订阅要吃掉 ~25% 一个核；空闲时降到 5Hz 只影响"检查是否
    # 需要发布"的频率，发布语义不变（空闲本就零速发 3 次后不再发）。
    _FAST_PERIOD_ACTIVE = 0.02   # 50Hz — 手动控制发布
    _FAST_PERIOD_IDLE = 0.2      # 5Hz  — 空闲（导航中 / 零速已发够）

    # /odom_base 超过该时长无消息即判为停更, map_pose 退回 TF 直查(见 _update_map_pose)
    _ODOM_BASE_TIMEOUT = 1.0

    def __init__(self, node_name: str = 'robot_controller'):  # ROS2 节点初始化
        log.info(f"TwistPublisher.__init__ 开始 (node={node_name})...")
        super().__init__(node_name)
        log.info("Node 创建完成")

        # ── 定时器 ──
        self._fast_timer = self.create_timer(
            self._FAST_PERIOD_ACTIVE, self._fast_timer_callback)
        self._fast_period_cur: float = self._FAST_PERIOD_ACTIVE
        self.create_timer(2.0, self._slow_timer_callback)     # 0.5Hz — 状态检查、TF 更新

        # ── 当前指令状态 ──
        self.current_twist: Twist = Twist()
        self._nav_running: bool = False  # 导航中标志，独立于 robot_state
        self.publish_count: int = 0
        self._last_pub_linear: float = 0.0
        self._last_pub_angular: float = 0.0
        self._last_move_time: float = 0.0
        self._MOVE_TIMEOUT: float = MANUAL_CMD_TIMEOUT_MS / 1000.0  # 手动指令看门狗（协议 03 § move 基线 1000ms）：超时值设备侧可配，实际取 config.yaml 的 manual_cmd_timeout_ms，见该键注释
        self._zero_pub_count: int = 0  # 收到停止后，零速已发次数
        self._manual_lease: MotionLease | None = None
        self._manual_timeout_logged: bool = False
        self.motion_safety = MotionSafetySupervisor(
            MotionLimits(
                max_linear=MAX_LINEAR,
                max_lateral=MAX_LINEAR,
                max_angular=MAX_ANGULAR,
                command_timeout=self._MOVE_TIMEOUT,
            )
        )

        # ── QoS ──
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
        _best_effort = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        # ── 注册到 robot_msg（必须在 set_subscribed 之前）──
        robot_msg.set_subscribed(TOPIC_CMD_VEL_MANUAL, False)

        # ── /cmd_vel_manual 发布（主控资料手动速度接口）──
        self.publisher_: rclpy.publisher.Publisher = self.create_publisher(Twist, TOPIC_CMD_VEL_MANUAL, 10)
        robot_msg.set_subscribed(TOPIC_CMD_VEL_MANUAL, True)
        log.info("Publisher 创建完成 /cmd_vel_manual")

        # ── 主控资料接口：订阅 /odom_base（master_panel.py 订阅的里程计话题）──
        try:
            self.odom_base_sub: rclpy.subscription.Subscription = self.create_subscription(
                Odometry, TOPIC_ODOM_BASE, self.odom_callback, _best_effort)
            robot_msg.set_subscribed(TOPIC_ODOM_BASE, True)
            log.info("订阅成功 /odom_base（与主控一致）")
        except Exception as e:
            log.info(f"订阅 /odom_base 失败: {e}")

        # ── 里程计 ──
        self._last_stamp: rclpy.time.Time | None = None
        self._last_odom_base_time: float = 0.0   # 最近一次收到 /odom_base 的时间
        self._last_wheel_rpm_time: float = 0.0   # 最近一次收到 /wheel_rpm 的时间
        self.odom_count: int = 0
        # map_pose 主源快照 {"x","y","yaw","t"}，在 odom_callback 内随 /odom_base 更新（见该回调）
        self._odom_base: dict | None = None
        # 车机 twist 缺值兜底：相邻位姿差分算速度，_prev_pose=(x, y, yaw, t)，_speed_ema=(线速度, 角速度)
        self._prev_pose: tuple[float, float, float, float] | None = None
        self._speed_ema: tuple[float, float] = (0.0, 0.0)

        # ── /map 栅格地图订阅（对齐 Ros1 gridmap：建图时实时推送 map_diff）──
        try:
            from .gridmap import attach_subscription
            attach_subscription(self)
            robot_msg.set_subscribed("/map", True)
            log.info("订阅成功 /map（gridmap）")
        except Exception as e:
            log.info(f"订阅 /map 失败: {e}")

        # ── TF2 坐标变换监听（map → base_link，驱动地图上机器人位姿 map_pose）──
        self._last_tf_log_time: float = 0.0        # TF 限频日志时间戳
        self._last_tf_fail_log_time: float = 0.0   # TF 失败限频日志时间戳
        self._last_odombase_warn_t: float = 0.0    # /odom_base 停更告警限频
        self.tf_buffer: Buffer | None = None
        self.tf_listener: TransformListener | None = None
        if _HAS_TF2:
            try:
                self.tf_buffer = Buffer()
                self.tf_listener = TransformListener(self.tf_buffer, self)
                robot_msg.set_subscribed(TOPIC_TF, True)
                log("tf2", "READY", "订阅成功 /tf（map → base_link）")
            except Exception as e:
                self.tf_buffer = None
                self.tf_listener = None
                robot_msg.set_subscribed(TOPIC_TF, False)
                log("tf2", "WARN", f"订阅失败 /tf: {e}")

        # ── fast_lio /Odometry 订阅（camera_init→body）──
        # 建图时 lightning 不发布 map→base_link TF，用 /Odometry 作为地图位姿 fallback
        #（simple_mapper 的 /map 即按 camera_init 系投影，坐标与 /Odometry 一致）
        self._fslio_odom: dict | None = None   # {"x","y","yaw","t"}
        try:
            self.fslio_odom_sub: rclpy.subscription.Subscription = self.create_subscription(
                Odometry, "/Odometry", self.fslio_odom_callback, _best_effort)
            log.info("订阅成功 /Odometry（fast_lio，建图位姿 fallback）")
        except Exception as e:
            log.info(f"订阅 /Odometry 失败: {e}")

        # ── 动态话题发布/订阅（供路由层按字符串类型调用）──
        self._dyn_pub_lock: threading.RLock = threading.RLock()
        self._dynamic_publishers: dict[tuple[str, str], rclpy.publisher.Publisher] = {}
        self._dyn_sub_lock: threading.RLock = threading.RLock()
        self._dynamic_subscriptions: dict[str, rclpy.subscription.Subscription] = {}
        self._latest_msgs_lock: threading.RLock = threading.RLock()
        self._latest_msgs: dict[str, object] = {}  # topic → 最新数据（原始字段 data/x/y/z 等）

        # ── 作业机专用话题订阅：/lightning/confidence + /segment_progress ──
        self._init_grinder_subscriptions(_best_effort)
        # ── 车机节点日志事件 /sb/log_event：车机节点写不了库，由本进程收下交 app 层落库 ──
        self._init_log_event_subscription(_best_effort)
        # 置信度看门狗基准：从订阅时刻起算，超过 _NDT_CONFIDENCE_TIMEOUT 无消息即触发归零
        self._NDT_CONFIDENCE_TIMEOUT: float = 5.0  # 置信度话题看门狗阈值（s）
        # 启动后"已标定"状态的确认宽限：状态文件恢复了 origin_required=False 时，
        # 需在此时长内收到置信度才算定位仍在（lightning 冷启动不发置信度），
        # 超时则翻回"需标原点"，避免断电重启后误判已定位。
        self._ORIGIN_VERIFY_GRACE: float = 30.0
        self._last_confidence_msg_t: float = time.time()
        self._last_conf_reset_log_t: float = 0.0

        from ..state.robot_node import node_holder
        node_holder.set(self)

        log.info("TwistPublisher.__init__ 完成")

    def check_mapping_sensors(self, duration_s: float = 2.5) -> dict:
        """Sample live LiDAR/IMU health before mapping starts.

        The backend node already runs in an executor, so callbacks fill the
        temporary subscriptions while this method waits in a worker thread.
        """
        from sensor_msgs.msg import Imu, PointCloud2
        from rclpy.qos import (
            DurabilityPolicy,
            HistoryPolicy,
            QoSProfile,
            ReliabilityPolicy,
        )
        from .mapping_preflight import assess_mapping_sensors

        lidar_samples: list[tuple[float, float]] = []
        imu_samples: list[tuple[float, float]] = []
        sample_lock = threading.Lock()
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
        )

        def stamp_seconds(msg) -> float:
            stamp = msg.header.stamp
            return float(stamp.sec) + float(stamp.nanosec) * 1e-9

        def on_lidar(msg) -> None:
            received = time.monotonic()
            stamp = stamp_seconds(msg)
            with sample_lock:
                lidar_samples.append((received, stamp))

        def on_imu(msg) -> None:
            received = time.monotonic()
            stamp = stamp_seconds(msg)
            with sample_lock:
                imu_samples.append((received, stamp))

        lidar_sub = self.create_subscription(PointCloud2, "/livox/lidar", on_lidar, qos)
        imu_sub = self.create_subscription(Imu, "/livox/imu", on_imu, qos)
        try:
            deadline = time.monotonic() + max(0.5, float(duration_s))
            while time.monotonic() < deadline:
                time.sleep(0.05)
            with sample_lock:
                lidar_copy = list(lidar_samples)
                imu_copy = list(imu_samples)
            return assess_mapping_sensors(lidar_copy, imu_copy, time.monotonic())
        finally:
            self.destroy_subscription(lidar_sub)
            self.destroy_subscription(imu_sub)

    # ════════════════════ 指令接口 ════════════════════

    def set_twist(self, linear_x: float, linear_y: float, angular_z: float) -> bool:
        """设置手动控制速度指令；被控制权或安全门拒绝时返回 False。"""
        if robot_state.robot_mode in (RobotMode.NAVIGATION, RobotMode.JOB) or self._nav_running:
            # JOB = 区域作业/续打。此前只拦 NAVIGATION，作业期间 robot_mode 是 idle，
            # 手动指令会直接放行：既清掉作业任务(nav_active)，又让 /cmd_vel_manual
            # 与执行端 path_follower 的 /cmd_vel_auto 同时驱动底盘。
            log.info("导航/作业中，忽略手动控制指令")
            return False
        claim = MOTION_AUTHORITY.claim(
            SOURCE_MANUAL,
            owner="twist_publisher",
            priority=20,
            metadata={"topic": TOPIC_CMD_VEL_MANUAL},
        )
        if not claim.granted:
            log("motion_safety", "DENY", f"手动控制被拒绝: {claim.reason}")
            return False
        self._manual_lease = claim.lease
        decision = self.motion_safety.submit(
            VelocityCommand(linear_x, angular_z, linear_y)
        )
        if not decision.accepted:
            MOTION_AUTHORITY.release(self._manual_lease)
            self._manual_lease = None
            log(
                "motion_safety",
                "DENY",
                f"手动速度被安全门拒绝: {','.join(decision.issues)}",
            )
            return False
        if robot_state.nav_active:
            robot_state.update_robot_nav_cancel()
        if robot_state.robot_mode == RobotMode.IDLE:
            robot_state.set_mode(RobotMode.MANUAL)
        self.current_twist.linear.x = decision.command.linear
        self.current_twist.linear.y = decision.command.lateral
        self.current_twist.angular.z = decision.command.angular
        self._last_move_time = time.time()
        self._manual_timeout_logged = False
        # 收到手动指令 → 立刻把快定时器升回 50Hz（空闲时它是 5Hz）
        self._set_fast_period(self._FAST_PERIOD_ACTIVE)
        return True

    def stop_manual_control(self, *, reason: str = "manual_stop") -> None:
        """Zero the manual command and release only the manual authority lease."""

        decision = self.motion_safety.stop(reason=reason)
        self.current_twist.linear.x = decision.command.linear
        self.current_twist.linear.y = decision.command.lateral
        self.current_twist.angular.z = decision.command.angular
        self._last_move_time = 0.0
        self._manual_timeout_logged = False
        if self._manual_lease is not None:
            MOTION_AUTHORITY.release(self._manual_lease)
            self._manual_lease = None
        self._zero_pub_count = 0
        self._set_fast_period(self._FAST_PERIOD_ACTIVE)

    def set_nav_goal(self, goal_x: float, goal_y: float) -> dict:
        """设置导航目标点（走 Action Server /nav_cmd_group 0x1401, 由 nav_server 执行）"""
        if robot_state.robot_mode != RobotMode.IDLE and robot_state.robot_mode != RobotMode.NAVIGATION:
            return err_result("当前非空闲状态，无法启动导航")
        self.stop_manual_control(reason="navigation_start")
        # 清零手动控制速度，防止残留的手动指令干扰导航
        self.current_twist.linear.x = 0.0
        self.current_twist.linear.y = 0.0
        self.current_twist.angular.z = 0.0
        self._nav_running = True  # 无论底盘回复什么，都认为导航中
        # 通过 Action Server 下发导航指令（action_nav 内处理导航状态与反馈）
        from ..actions.action_nav import send_nav_command
        result = send_nav_command("nav_goto", x=goal_x, y=goal_y)
        if result.get("status") != "success":
            self._nav_running = False
        return result

    def cancel_nav(self) -> dict:  # 取消导航
        """取消导航（取消 /nav_cmd_group 当前 goal, 服务端发 cmd=stop + mode=manual）"""
        # 通过 Action Server 取消当前导航（action_nav 内清除导航状态）
        from ..actions.action_nav import send_nav_command
        send_nav_command("nav_stop")
        self._nav_running = False
        # 速度归零，防止机器人继续运动
        self.current_twist.linear.x = 0.0
        self.current_twist.angular.z = 0.0
        return ok_result()

    def get_lift_status(self) -> dict:
        """获取升降状态（从 robot_state 读取）"""
        return robot_state.get_lift_snapshot()

    def get_nav_status(self) -> dict:  # 获取导航状态
        """获取导航状态（使用 robot_state 缓存的导航数据，避免重复计算）"""
        distance, angle_error, _ = robot_state.get_nav_cache()
        elapsed = robot_state.nav_elapsed
        status = {
            "strategy": "action",                                  # 导航策略：Action 服务端
            "active": robot_state.nav_active,                       # 导航是否激活
            "stage": robot_state.nav_stage,                         # 当前阶段：idle/rotating/moving/arrived
            "goal_x": robot_state.nav_goal_x,                       # 目标点 X
            "goal_y": robot_state.nav_goal_y,                       # 目标点 Y
            "distance": round(distance, 3),                         # 距目标点直线距离（米）
            "angle_error": round(angle_error, 3),                   # 朝向角度偏差（弧度）
            "obstacle_detected": robot_state.nav_obstacle_detected, # 是否检测到障碍物
            "obstacle_distance": robot_state.nav_obstacle_distance, # 障碍物距离
            "obstacle_direction": robot_state.nav_obstacle_direction, # 障碍物方向
            "progress": robot_state.nav_progress,                   # 导航进度百分比
            "action_stage": robot_state.nav_action_stage,           # Action 服务阶段
            "elapsed": round(elapsed, 1),                           # 导航已耗时（秒）
        }
        return status

    # ════════════════════ 定时发布 ════════════════════

    # ════════════════════ 定时器回调 ════════════════════

    def _set_fast_period(self, period: float) -> None:
        """切换快定时器周期（与当前相同则跳过，避免无谓改动）"""
        if self._fast_period_cur == period:
            return
        self._fast_period_cur = period
        self._fast_timer.timer_period_ns = int(period * 1e9)

    def _fast_timer_callback(self) -> None:  # 50Hz（空闲时 5Hz）
        """手动控制发布（仅手动模式下执行）；空闲自动降频见 _set_fast_period"""
        self._manual_publish_step()

    def _slow_timer_callback(self) -> None:  # 0.5Hz
        """0.5Hz — 状态检查、TF 更新、feedback 超时检测"""
        self._check_feedback_timeout()
        self._check_confidence_timeout()
        robot_msg.refresh()
        self._update_map_pose()

    # ──────────────── 慢速检查（~2s 一次） ────────────────

    def _check_feedback_timeout(self) -> None:
        """调用独立看门狗检查建图/导航 feedback 超时"""
        check_action_timeout()

    def _check_confidence_timeout(self) -> None:
        """NDT 置信度看门狗（0.5Hz 轮询）：话题超过 _NDT_CONFIDENCE_TIMEOUT 无消息即归零残留旧分。

        背景：robot_state.ndt_confidence_raw 会随状态文件持久化并在启动时恢复；
        lightning/NDT 进程未运行时（话题无发布者），旧分会残留并向上层显示"已定位/可导航"假象，
        与 nav_server 直接读话题得到的真实 0% 不一致。此处归零只影响后端/前端显示，
        导航启停门槛由 nav_server 自身订阅判定，不受影响。
        """
        now = time.time()
        # 启动时从状态文件恢复了"已标定"(origin_required=False)：需在宽限期内收到
        # 置信度才算定位仍在（set_ndt_confidence 会清掉该标记）。否则说明 lightning
        # 未运行或冷启动未收到 /initialpose（它不发置信度），恢复的"已标定"不成立。
        if robot_state.origin_verify_pending and now - self._last_confidence_msg_t > self._ORIGIN_VERIFY_GRACE:
            robot_state.origin_required = True
            robot_state.origin_verify_pending = False
            log("grinder", "NDT", f"启动 {self._ORIGIN_VERIFY_GRACE:.0f}s 内未收到定位置信度，"
                                  f"恢复的已标定状态失效（需重新标原点）")
        if now - self._last_confidence_msg_t <= self._NDT_CONFIDENCE_TIMEOUT:
            return
        if robot_state.ndt_confidence_raw <= 0.0:
            return
        robot_state.reset_ndt_confidence()
        if now - self._last_conf_reset_log_t > 10.0:
            self._last_conf_reset_log_t = now
            log("grinder", "NDT", "话题 /lightning/confidence 超时无消息，置信度残留已归零")

    def _update_map_pose(self) -> None:
        """更新机器人地图坐标（map_pose）

        主源: /odom_base (odom_offset 输出的 map 系底盘位姿, 50Hz 由回调直写)。
        回退: 定位模式查 TF map → base_link; 建图模式 lightning 不发布该 TF
        (/tf 仅 fast_lio 的 camera_init→body), 用 fast_lio /Odometry
        (camera_init 系, simple_mapper 的 /map 即按该系投影建图, 坐标与地图显示一致)。
        """
        now = time.time()
        # 0) 主源: /odom_base —— 与 path_follower/segment_planner 用的位姿同源(底盘点,
        #    含漂移校正与瞬态剔除)。用 TF 原值会在原地转向时把雷达点绕底盘中心的圆弧
        #    画到地图上(见 __init__ 中订阅处的说明), 故优先取它。
        if self._odom_base is not None and now - self._odom_base["t"] <= self._ODOM_BASE_TIMEOUT:
            robot_state.map_x = self._odom_base["x"]
            robot_state.map_y = self._odom_base["y"]
            robot_state.map_yaw = self._odom_base["yaw"]
            if not robot_state.map_pose_available:
                robot_state.map_pose_available = True
            return
        # 1) 回退: TF map → base_link（/odom_base 未就绪或已停更时, 保证地图上仍有位姿）
        #    ⚠ 回退到 TF 原值会让地图位姿整体偏 0.264m(雷达点 vs 底盘点) —— 只在
        #    odom_offset 异常时才走到这里, 故记 WARN 便于定位。
        if (self._odom_base is not None
                and now - self._last_odombase_warn_t > 30.0):
            self._last_odombase_warn_t = now
            log("tf2", "WARN",
                f"/odom_base 已停更 {now - self._odom_base['t']:.1f}s, map_pose 回退 TF 直查"
                "（位姿会整体偏移约 0.26m, 请检查 odom_offset 进程）")
        if self.tf_buffer is not None:
            try:
                trans = self.tf_buffer.lookup_transform(
                    "map", "base_link", rclpy.time.Time(), timeout=rclpy.duration.Duration(seconds=0.1))
                robot_state.map_x = trans.transform.translation.x
                robot_state.map_y = trans.transform.translation.y
                q = trans.transform.rotation
                robot_state.map_yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)
                if not robot_state.map_pose_available:
                    robot_state.map_pose_available = True
                    log("tf2", "INFO", "map → base_link TF 已就绪，地图位姿可用")
                elif now - self._last_tf_log_time > 30.0:
                    self._last_tf_log_time = now
                    log("tf2", "INFO",
                        f"map_pose: x={robot_state.map_x:.2f}, y={robot_state.map_y:.2f}, "
                        f"yaw={math.degrees(robot_state.map_yaw):.1f}°")
                robot_msg.on_message(TOPIC_TF)
                return
            except Exception:
                # 建图时无 map TF 属预期，不刷 WARN；非建图模式记录便于排查
                if not robot_state.is_mapping and now - self._last_tf_fail_log_time > 10.0:
                    self._last_tf_fail_log_time = now
                    log("tf2", "WARN", "/tf 查询失败（非建图模式），map→base_link 不可用")
        # 2) 建图模式 fallback：fast_lio /Odometry（camera_init 系）
        if robot_state.is_mapping and self._fslio_odom is not None:
            if now - self._fslio_odom["t"] <= 5.0:  # 数据 5s 内新鲜
                robot_state.map_x = self._fslio_odom["x"]
                robot_state.map_y = self._fslio_odom["y"]
                robot_state.map_yaw = self._fslio_odom["yaw"]
                if not robot_state.map_pose_available:
                    robot_state.map_pose_available = True
                    log("tf2", "INFO", "建图 fallback: /Odometry 地图位姿可用")
                elif now - self._last_tf_log_time > 30.0:
                    self._last_tf_log_time = now
                    log("tf2", "INFO",
                        f"map_pose(建图): x={robot_state.map_x:.2f}, y={robot_state.map_y:.2f}, "
                        f"yaw={math.degrees(robot_state.map_yaw):.1f}°")

    def fslio_odom_callback(self, msg: Odometry) -> None:
        """fast_lio /Odometry（camera_init→body）：建图模式下作为地图位姿来源"""
        q = msg.pose.pose.orientation
        self._fslio_odom = {
            "x": msg.pose.pose.position.x,
            "y": msg.pose.pose.position.y,
            "yaw": quaternion_to_yaw(q.x, q.y, q.z, q.w),
            "t": time.time(),
        }

    def _manual_publish_step(self) -> None:  # 手动控制发布步
        """手动控制发布：有变化才发布，超时自动停止"""
        # 导航模式下不发布手动速度（也不需要在 50Hz 检查）
        if self._nav_running:
            self._set_fast_period(self._FAST_PERIOD_IDLE)
            return
        if (
            self._manual_lease is not None
            and not MOTION_AUTHORITY.owns(self._manual_lease)
        ):
            self.motion_safety.stop(reason="authority_lost")
            self.current_twist.linear.x = 0.0
            self.current_twist.linear.y = 0.0
            self.current_twist.angular.z = 0.0
            self._manual_lease = None

        decision = self.motion_safety.watchdog()
        if not decision.accepted and "command_timeout" in decision.issues:
            if not self._manual_timeout_logged:
                log("pub", "INFO", "手动指令超时，自动停止")
                self._manual_timeout_logged = True
            if self._manual_lease is not None:
                MOTION_AUTHORITY.release(self._manual_lease)
                self._manual_lease = None
        self.current_twist.linear.x = decision.command.linear
        self.current_twist.linear.y = decision.command.lateral
        self.current_twist.angular.z = decision.command.angular

        lx = self.current_twist.linear.x
        ly = self.current_twist.linear.y
        az = self.current_twist.angular.z

        # 零速：最多发 3 次，之后跳过（并降频到 5Hz，避免 50Hz 空转）
        if lx == 0.0 and ly == 0.0 and az == 0.0:
            self._zero_pub_count += 1
            if self._zero_pub_count > 3:
                self._set_fast_period(self._FAST_PERIOD_IDLE)
                return
        else:
            self._zero_pub_count = 0
        self._set_fast_period(self._FAST_PERIOD_ACTIVE)

        self._last_pub_linear = lx
        self._last_pub_angular = az
        # 实际发布底盘指令
        self._publish_chassis_cmd(self.current_twist)
        robot_msg.on_publish(TOPIC_CMD_VEL_MANUAL)
        robot_state.increment_message_count()
        self.publish_count += 1
    # ════════════════════ 回调 ════════════════════

    def odom_callback(self, msg: Odometry) -> None:  # 里程计数据回调
        """里程计回调：更新 robot_state 中的位置/姿态/速度"""
        robot_msg.on_message(TOPIC_ODOM_BASE)
        self._last_odom_base_time = time.time()
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)
        linear = msg.twist.twist.linear.x
        angular = msg.twist.twist.angular.z
        # ── twist 恒 0 兜底（2026-09-13）──
        # 部分车机 /odom_base 只填 pose，twist 恒 0：站点实测车已走到 (1.97, 3.32)、nav=running 时
        # linear_actual / angular_actual / total_distance 仍全是 0，App 各页速度恒显示 0.00。
        # pose 是真实有效的，故用相邻位姿差分补算；车机 twist 有值时仍以上报值为准。
        _stamp_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        _t = _stamp_sec if _stamp_sec > 0 else time.time()
        d_linear, d_angular = self._derive_speed_from_pose(x, y, yaw, _t)
        if abs(linear) < 1e-6:
            linear = d_linear
        if abs(angular) < 1e-6:
            angular = d_angular
        robot_state.odom_x = x
        robot_state.odom_y = y
        robot_state.odom_yaw = yaw
        robot_state.odom_linear = linear
        robot_state.odom_angular = angular
        robot_state.robot_seen = True  # 主控 robot_seen：已收到 odom，允许开始导航
        # ── map_pose 同源（2026-09-12）──
        # map_pose 原先取 TF map→base_link 原值, 而那是**雷达点**; 本话题的 x/y 是
        # odom_offset 按 lidar 外参换算出的**底盘点**（含漂移校正 + 位姿瞬态剔除）,
        # 两者体坐标差 0.264m。后果: 原地转向时雷达点绕底盘中心扫出圆弧 —— 实测 40 次
        # 转向里 /odom_base 净位移中位 <2cm(确实原地转), 而原始 TF 走 28.5cm 弧(90° 转向
        # 弧长 0.41m), 地图上每次行末转向被画成一个"弯", 图标与规划路径也系统性错位。
        # 这里直接用同一个 x/y/yaw, 让"显示 = 控制 = 规划"同源。
        # 建图模式排除: 此时 lightning 不发 map TF, 本话题无数据(应走 /Odometry fallback);
        # 若上一轮残留消息仍到, 也不该覆盖建图位姿。
        if not robot_state.is_mapping:
            self._odom_base = {"x": x, "y": y, "yaw": yaw, "t": time.time()}
            robot_state.map_x = x
            robot_state.map_y = y
            robot_state.map_yaw = yaw
            if not robot_state.map_pose_available:
                robot_state.map_pose_available = True
                log("tf2", "INFO", "map_pose 已切到 /odom_base（底盘系, 与路径/控制同源）")
        if self._last_stamp is not None:
            dt_sec = (msg.header.stamp.sec - self._last_stamp.sec) + \
                     (msg.header.stamp.nanosec - self._last_stamp.nanosec) * 1e-9
            if dt_sec > 0:
                robot_state.add_distance(abs(linear) * dt_sec)
        self._last_stamp = msg.header.stamp
        self.odom_count += 1
        # odom 数据日志（先过限频闸门，避免 50Hz 下每帧都白做一次 json.dumps）
        if _fb_log_due("odom"):
            _write_fb_log("odom", json.dumps({
                "x": round(x, 3), "y": round(y, 3), "yaw": round(yaw, 3),
                "linear": round(linear, 3), "angular": round(angular, 3),
            }))

    def _derive_speed_from_pose(self, x: float, y: float, yaw: float, t: float) -> tuple[float, float]:
        """用相邻两帧 /odom_base 位姿差分补算 (线速度 m/s, 角速度 rad/s)，带指数平滑。

        仅在车机 twist 恒 0 时被采用。位移投影到两帧中间航向：原地转向时投影≈0，
        不会虚报线速度；低于 0.01 m/s 视为静止、差分超过 2 m/s 视为位姿跳变，均丢弃。
        """
        _EMA_ALPHA = 0.3        # 平滑系数，抑制单帧差分噪声
        _DEADBAND = 0.01        # m/s，低于此值按静止处理
        _MAX_SPEED = 2.0        # m/s，超过视为位姿跳变（重定位瞬态），丢弃该帧

        prev = self._prev_pose
        self._prev_pose = (x, y, yaw, t)
        if prev is None:
            return self._speed_ema
        px, py, pyaw, pt = prev
        dt = t - pt
        if dt <= 1e-3 or dt > 0.5:   # 丢帧 / 时间戳跳变，本帧不更新
            return self._speed_ema
        dx, dy = x - px, y - py
        dyaw = math.atan2(math.sin(yaw - pyaw), math.cos(yaw - pyaw))
        mid = pyaw + dyaw * 0.5
        v = (dx * math.cos(mid) + dy * math.sin(mid)) / dt
        if abs(v) > _MAX_SPEED:
            return self._speed_ema
        if abs(v) < _DEADBAND:
            v = 0.0
        w = dyaw / dt
        v_ema, w_ema = self._speed_ema
        self._speed_ema = (v_ema + (v - v_ema) * _EMA_ALPHA,
                           w_ema + (w - w_ema) * _EMA_ALPHA)
        return self._speed_ema

    # ════════════════════ 底盘指令发布 ════════════════════

    def _publish_chassis_cmd(self, twist: Twist) -> None:
        """发布底盘指令：手动速度 → /cmd_vel_manual（主控资料接口）"""
        linear_x = twist.linear.x
        angular_z = twist.angular.z

        # ── 发送速度指令到 /cmd_vel_manual ──
        log("debug", "DEBUG", f"[publish] lx={linear_x:.4f}, az={angular_z:.4f}")
        self.publisher_.publish(twist)
        robot_msg.on_publish(TOPIC_CMD_VEL_MANUAL)
        # 零速降级为 DEBUG 日志，避免停止后日志反复刷 "cmd_vel: ..."
        if abs(linear_x) < 0.01 and abs(angular_z) < 0.01:
            log("pub", "DEBUG", f"cmd_vel: zero")
        else:
            log.info(f"cmd_vel: {str(twist)}")

    # ════════════════════ 快照 ════════════════════

    def get_odom_snapshot(self) -> dict:
        """获取里程计快照：当前位置/姿态/速度/总距离"""
        return {
            "x": robot_state.odom_x,
            "y": robot_state.odom_y,
            "yaw": robot_state.odom_yaw,
            "yaw_deg": float(round(math.degrees(robot_state.odom_yaw), 2)),
            "linear_actual": robot_state.odom_linear,
            "angular_actual": robot_state.odom_angular,
            "total_distance": float(round(robot_state.total_distance, 2))
        }

    def get_raw_tf_pose(self) -> dict:
        """直接读取原始 ``map -> base_link``，不经过 odom_offset 的 yaw 锚点。

        标原点页的初始朝向必须以定位器原始 TF 为准。若改读 /odom_base，
        上一次人工锚点会被当成当前真实朝向再次提交，形成 -90° 等错误角度的
        自循环。
        """
        if self.tf_buffer is None:
            return {"available": False, "x": 0.0, "y": 0.0,
                    "yaw": 0.0, "yaw_deg": 0.0}
        try:
            trans = self.tf_buffer.lookup_transform(
                "map", "base_link", rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.1))
            x = float(trans.transform.translation.x)
            y = float(trans.transform.translation.y)
            q = trans.transform.rotation
            yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)
            return {
                "available": all(math.isfinite(v) for v in (x, y, yaw)),
                "x": x,
                "y": y,
                "yaw": yaw,
                "yaw_deg": float(round(math.degrees(yaw), 2)),
            }
        except Exception:
            return {"available": False, "x": 0.0, "y": 0.0,
                    "yaw": 0.0, "yaw_deg": 0.0}

    # ════════════════════ 底盘反馈（委派给 robot_state）════════════════════

    def get_chassis_fb_snapshot(self) -> dict:  # 获取底盘反馈数据
        return robot_state.get_chassis_fb_snapshot()

    # ════════════════════ 车机节点日志事件 ════════════════════

    def _init_log_event_subscription(self, qos) -> None:
        """订阅车机节点日志事件 /sb/log_event (std_msgs/String JSON)

        车机 Action Server / path_follower 等进程 import 不到后端包, 只能把指令日志与
        错误日志经这条话题送过来; 本回调只做转发, 落库由上层工程注册的回调完成
        (见 state/log_events.py 与上层工程的生命周期钩子)。
        """
        from std_msgs.msg import String

        try:
            self._sub_log_event = self.create_subscription(
                String, log_events.TOPIC_LOG_EVENT, self._log_event_cb, qos)
            log("sys_log", "SUB", "订阅成功 /sb/log_event (车机节点日志事件)")
        except Exception as e:
            log("sys_log", "WARN", f"订阅 /sb/log_event 失败: {e}")

    def _log_event_cb(self, msg) -> None:
        """车机节点日志事件 → log_events.emit (不在此处落库, 也不影响 ROS 回调线程)"""
        try:
            payload = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        if isinstance(payload, dict):
            log_events.emit(payload)

    # ════════════════════ 作业机专用话题订阅 ════════════════════

    # ════════════════════ 动态话题发布 ════════════════════

    def publish_msg(self, topic: str, type_str: str, msg) -> None:
        """用缓存发布器发送已构造好的消息对象（供导航/定位等话题发布使用）

        与 publish_topic 的区别：本方法直接接受已构造的 ROS2 msg 实例，
        避免复杂消息（Path / PoseWithCovarianceStamped）在 dict→msg 转换中的限制。
        """
        pub = self._get_or_create_publisher(topic, type_str)
        pub.publish(msg)
        try:
            robot_msg.on_publish(topic)
        except Exception:
            pass

    def publish_topic(self, topic: str, type_str: str, payload: dict) -> None:
        """
        按 话题 + 字符串类型 动态发布消息。首次调用时内部缓存发布器。

        Args:
            topic: 话题名（/xxx）
            type_str: 字符串消息类型，如 "std_msgs/String"、"geometry_msgs/Twist"、
                      "nav_msgs/Path"、"geometry_msgs/PolygonStamped"、"std_msgs/Int32"
            payload:  字典形式消息体，结构必须匹配目标类型
        """
        pub = self._get_or_create_publisher(topic, type_str)
        msg = _dict_to_msg(type_str, payload)
        pub.publish(msg)
        try:
            robot_msg.on_publish(topic)
        except Exception:
            pass

    def _get_or_create_publisher(self, topic: str, type_str: str):
        key = (topic, type_str)
        with self._dyn_pub_lock:
            pub = self._dynamic_publishers.get(key)
            if pub is not None:
                return pub
            msg_cls = _resolve_msg_class(type_str)
            pub = self.create_publisher(msg_cls, topic, 10)
            self._dynamic_publishers[key] = pub
            return pub

    def topic_subscription_count(self, topic: str, type_str: str) -> int:
        """返回该话题当前已发现的订阅者数，用于发送前握手。

        DDS 发现是异步的：刚拉起的 Lightning 可能还未建立 `/initialpose`
        订阅，这时直接发布会把初始位姿静默丢掉。调用方应轮询本方法。
        """
        try:
            pub = self._get_or_create_publisher(topic, type_str)
            return int(pub.get_subscription_count())
        except Exception as exc:
            log("ros", "WARN", f"查询 {topic} 订阅者数失败: {exc}")
            return 0

    # ════════════════════ 动态话题订阅 + 最新消息缓存 ════════════════════

    def get_last_message(self, topic: str):
        """
        获取某个话题的最新一条"原始 payload"（与 publish_topic 相反的语义，
        即 std_msgs/Float32 -> float(data)，String -> str(data)）。
        首次访问该话题时如果没订阅过，自动创建订阅（Float32/String 兼容）。
        """
        # 已有缓存直接返回
        with self._latest_msgs_lock:
            if topic in self._latest_msgs:
                return self._latest_msgs[topic]
        # 首次访问且未订阅 → 尝试动态订阅（Float32 先，失败再 String）
        with self._dyn_sub_lock:
            if topic not in self._dynamic_subscriptions:
                try:
                    self._ensure_dynamic_subscription(topic, "std_msgs/Float32")
                except Exception:
                    try:
                        self._ensure_dynamic_subscription(topic, "std_msgs/String")
                    except Exception:
                        pass
        return None

    def _ensure_dynamic_subscription(self, topic: str, type_str: str) -> None:
        """确保订阅存在，不存在就创建"""
        with self._dyn_sub_lock:
            if topic in self._dynamic_subscriptions:
                return
            from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
            qos = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
                history=HistoryPolicy.KEEP_LAST,
                depth=10,
            )
            msg_cls = _resolve_msg_class(type_str)
            sub = self.create_subscription(
                msg_cls, topic,
                lambda m, t=topic, ts=type_str: self._generic_sub_cb(t, ts, m),
                qos)
            self._dynamic_subscriptions[topic] = sub
            log("dyn_sub", "OK", f"动态订阅 {topic} ({type_str})")

    def _generic_sub_cb(self, topic: str, type_str: str, msg) -> None:
        """通用订阅回调：把 msg 的主值塞进 latest_msgs，供 get_last_message 读取"""
        raw = _msg_to_payload(type_str, msg)
        with self._latest_msgs_lock:
            self._latest_msgs[topic] = raw
        try:
            robot_msg.on_message(topic)
        except Exception:
            pass
