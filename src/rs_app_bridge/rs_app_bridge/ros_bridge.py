"""ROS2 桥接核心：在独立线程里跑一个 rclpy 节点，FastAPI 路由通过本模块的
同步/异步封装调用 ROS 话题、服务、action，不直接接触 rclpy 的 executor。

设计上完全对标 lk_Ros2grinder/robot-controller 的"FastAPI + ROS2 常驻桥接"模式
（见 app/lifespan.py、app/services/location.py 等），但目标话题/服务/action
全部换成 robot_stack 自己的实现（coverage_node、relocalization、mission_manager、
grinder_remote 等），不依赖 lk_Ros2grinder 的 sbRosPackage/robot_actions 协议层
（0x1301~0x1509 的 cmd_id 体系是旧架构的协议，这里不复用，只在接口清单里对照
"这个 App 接口原来对应哪个动作"，新的实现直接打到 robot_stack 的话题/服务上）。

线程模型：
  - 一个 rclpy.Node（AppBridgeNode）常驻，用 MultiThreadedExecutor 跑在后台线程；
  - 所有订阅的最新消息缓存在 self._latest 字典里，FastAPI 路由用 get_latest() 读，
    不会阻塞、不会在高频话题上造成积压；
  - 服务调用（Trigger 等）和话题发布用 call_service_sync()/publish() 做了
    "从任意线程安全调用 rclpy" 的包装（用 concurrent.futures 等 executor 调度完成，
    不在 FastAPI 的 asyncio loop 里直接跑 rclpy 阻塞调用）。
"""
import json
import math
import os
import threading
import time
from concurrent.futures import Future
from typing import Any, Callable, Optional

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry, OccupancyGrid, Path
from nav2_msgs.action import NavigateToPose
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Empty, Float32, Int16, Int32, String
from std_srvs.srv import Trigger

from rs_interfaces.msg import ChassisState, LocalizationStatus, MissionState
from rs_interfaces.srv import CalibrateVoxel, GetScanPoints, MissionCommand

from .msg_convert import path_to_points


_LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                      reliability=ReliabilityPolicy.RELIABLE)

# /slam/scan 真正采样的最小间隔（秒）。App 点云对齐界面可能高频轮询该接口，
# 若每次都打到 relocalization/get_scan_points，会在 RK3588 上反复采样+抽点。
# 1 秒内的请求复用同一帧缓存，等效把点云发送频率限制到 1Hz。设为 0 可关闭节流。
SCAN_SAMPLE_INTERVAL_S = 1.0

# 必须与 coverage_node.TOPIC_SELECTED_REGION_POINTS 一致，且用绝对路径。
# 之前两侧都是相对名，任一侧带命名空间就会变成两个不同话题，
# 表现是 App 报 "subscriber not available"。
TOPIC_SELECTED_REGION_POINTS = '/selected_region_points'
# 与 coverage_node.TOPIC_JOB_STATE / TOPIC_SEGMENT_PROGRESS / TOPIC_JOB_SEG_RANGE 一致，
# 同样用绝对路径：任一侧被 launch 放进命名空间，相对名都会变成两个不同话题。
TOPIC_JOB_STATE = '/job_state'
TOPIC_SEGMENT_PROGRESS = '/segment_progress'
# coverage_node 规划完成即发的总段数（latched）——App「开始作业」弹窗的「总段数」字段。
TOPIC_SEGMENT_TOTAL = '/segment_total'
TOPIC_JOB_SEG_RANGE = '/job_seg_range'
# 段号标签（latched JSON [[段号,x,y],...]）：App 在路径上画「第 N 段开始」标记。
# coverage_node 规划/清区时覆盖发布，bridge 与 /region/current、WS 共用同一份缓存。
TOPIC_SEGMENT_LABELS = '/segment_labels'
# 路径方案切换/回执（与 coverage_node 同名常量一致）。
TOPIC_PATH_VARIANT = '/path_variant'
TOPIC_EDGE_SWEEP = '/edge_sweep'
TOPIC_VARIANT_APPLIED = '/coverage/variant_applied'
# App「作业参数」里的工作宽度：App /working/params 的 working_width 经此话题
# 覆盖 coverage_node 的 plan.clean_width（与速度 /work_speed 同款 latched 话题，
# 避免 coverage_node 晚启动时收不到、一直用 yaml 默认 1.55）。
TOPIC_WORKING_WIDTH = '/working_width'

# 建图/切图清历史作业时要失效的桥侧缓存。coverage_node 的这些话题都是 latched，
# 不清缓存时 /region/current 与 WS 会继续展示上一轮 DONE/100%/旧路径（2026-12-19）。
_JOB_CACHE_KEYS = (
    'coverage/state', 'coverage/active', 'coverage/path',
    TOPIC_SEGMENT_PROGRESS, TOPIC_SEGMENT_TOTAL, TOPIC_JOB_STATE,
    TOPIC_SEGMENT_LABELS, TOPIC_JOB_SEG_RANGE,
)


def _double_param(name: str, value: float) -> Parameter:
    """构造 DOUBLE 类型的 ROS2 Parameter（给 SetParameters 服务用）。"""
    p = Parameter(name=name)
    p.value = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(value))
    return p


class AppBridgeNode(Node):
    """缓存关键话题的最新值，提供发话题/调服务/发 action 的统一入口。"""

    def __init__(self):
        super().__init__('app_bridge')
        self._latest: dict[str, Any] = {}
        self._lock = threading.RLock()
        # App 当前框选的作业区域顶点（map 系）：由 /region/selected 提交成功后写入，
        # 清区/中止/切图时清空。WS 状态帧的 grinder.region_polygon 从此处回推给 App——
        # App 的 MapManagerFragment.observeRegionPolygon 只认这个字段作为区域图层来源，
        # 写成空数组会把本地刚画的选区抹掉（原 bug），所以这里必须是权威且持久的。
        self._selected_region: list = []
        # App 最近一次成功下发的方案/贴边（本进程内权威的"用户意图"）。
        # coverage_node 拒绝切换（作业中）或尚未回执时，path_variant 回显用这里兜底，
        # 不再回退硬编码 0 —— 否则 App 从 WS 读到 0，下次 set-variant 又发 0，
        # 表现为"所有 variant 都是 0"（2026-12-15 实车日志）。coverage 的实时回执
        # /coverage/variant_applied 优先级更高，生效后覆盖此值。
        self._requested_variant: int = 0
        self._requested_edge_sweep: bool = False
        cb = ReentrantCallbackGroup()

        # ---- 状态类话题：直接缓存最新一条 ----
        subs = [
            (OccupancyGrid, 'map', _LATCHED),
            (String, 'robot_mode', 10),                       # 占位：当前栈未发布全局 robot_mode，
                                                                 # 这里先订阅以防后续补上；拿不到时
                                                                 # 由 /api/v1/status 用别的信号推断
            (String, 'coverage/state', _LATCHED),
            (Bool, 'coverage/active', _LATCHED),
            # App 作业规划路径：coverage_node 在 cmd_plan/cmd_clear 时发布（latched，空 Path 表示已清除）。
            # WS 状态帧的 grinder.full_path_pts 从这里读，不再硬编码 []。
            (Path, 'coverage/path', _LATCHED),
            # —— segment_planner 对齐的分段执行协议（coverage_node 新增，见 ros/coverage_node.py）——
            # /segment_progress 不是 latched（低频、无需给新订阅者补发历史值，拿不到就是"还没跑过"）；
            # /job_state 是 latched，节点重启后新连的订阅者也能立刻拿到当前值。
            (String, TOPIC_SEGMENT_PROGRESS, 10),
            (Int32, TOPIC_SEGMENT_TOTAL, _LATCHED),
            (String, TOPIC_JOB_STATE, _LATCHED),
            (String, TOPIC_SEGMENT_LABELS, _LATCHED),
            # coverage_node 的生效回执（latched JSON）：WS/接口读真实方案值而非硬编码。
            (String, TOPIC_VARIANT_APPLIED, _LATCHED),
            (String, 'localization/state', _LATCHED),
            (Bool, 'localization/ready', _LATCHED),
            # 手动 /initialpose 的 hint 连续失败信号（latched）：收到新 initialpose 时
            # relocalization 发 false 清旧标志，连续失败达阈值发 true。/slam/origin
            # 用它实现"失败立即返回、提示重新选点"，避免干等 60s。
            (Bool, 'localization/hint_failed', _LATCHED),
            (LocalizationStatus, 'localization/status', _LATCHED),
            (PoseStamped, 'global_pose', 10),
            # LIO 看门狗用：direct /odom（lio_bridge 由 FAST-LIO 的 /Odometry 转发），
            # 判断 FAST-LIO 是否还在递推。缓存最新帧，get_latest('odom') 的 age 即停流时长。
            (Odometry, 'odom', 10),
            (MissionState, 'mission/state', _LATCHED),
            (ChassisState, 'chassis/state', 10),
            (Int16, 'grinder/left_speed', 10),
            (Int16, 'grinder/right_speed', 10),
            (Int16, 'grinder/left_fault', 10),
            (Int16, 'grinder/right_fault', 10),
            (Int16, 'grinder/left_voltage', 10),
            (Int16, 'grinder/right_voltage', 10),
            (Int16, 'grinder/left_current', 10),
            (Int16, 'grinder/right_current', 10),
            (Int16, 'grinder/bus_voltage', 10),
            (Int16, 'grinder/vfd_current', 10),
            (Int16, 'grinder/disc_rpm', 10),
            (String, 'safety/state', _LATCHED),
            (String, 'speed/current', _LATCHED),
            (String, 'system/navigation_state', _LATCHED),
        ]
        for msg_type, topic, qos in subs:
            self.create_subscription(
                msg_type, topic, self._make_cache_cb(topic), qos, callback_group=cb)

        # ---- 发布者：手动遥控、建图/区域打磨相关的空指令触发等 ----
        # 手动遥控走 cmd_vel_joy（twist_mux 里优先级 100，最高——发了就能抢到控制权，
        # 比导航的 cmd_vel_gated（优先级 10）高；safety_guard 的急停/限速仍在后面生效）。
        # 不要发 cmd_vel_out：那是 safety_guard 的最终输出话题，手动遥控绕过安全层直接
        # 发那里会跳过急停/限速保护。
        self.cmd_vel_manual_pub = self.create_publisher(Twist, 'cmd_vel_joy', 10)
        self.initialpose_pub = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
        self.selected_region_pub = self.create_publisher(String, TOPIC_SELECTED_REGION_POINTS, 10)
        self.coverage_empty_pubs = {
            name: self.create_publisher(Empty, f'coverage/{name}', 1)
            for name in ('start', 'pause', 'stop')
        }
        # 运动底盘：磨盘转速/开关走 grinder_remote 真实订阅的话题名（不是参考项目的
        # /vfd/run_speed、/vfd/status——那套名字这版 grinder_remote.py 没有用）。
        # App「作业参数」里的直行/旋转速度（0x1507 的 work_speed/turn_speed）。
        # 必须用 latched：2026-12-13 实车出现 App POST 200 但速度不更新又被改回默认
        # ——根因是这两个话题是 volatile，coverage_node 晚启动时收不到，就一直按
        # yaml 默认值跑。改成 TRANSIENT_LOCAL 后后加入的订阅者也能立刻拿到最后一次下发值。
        self.work_speed_pub = self.create_publisher(Float32, '/work_speed', _LATCHED)
        self.work_turn_speed_pub = self.create_publisher(Float32, '/work_turn_speed', _LATCHED)
        self.working_width_pub = self.create_publisher(Float32, TOPIC_WORKING_WIDTH, _LATCHED)
        self.disc_speed_pub = self.create_publisher(Int16, 'grinder/disc_speed', 10)
        self.disc_switch_pub = self.create_publisher(Int16, 'grinder/disc_switch', 10)
        self.disc_lift_pub = self.create_publisher(Int16, 'grinder/disc_lift', 10)
        self.light_pub = self.create_publisher(Int16, 'grinder/light', 10)
        self.grinder_reset_pub = self.create_publisher(Int16, 'grinder/reset', 10)
        # App「开始作业」确认框指定的起止段：coverage_node 订阅绝对话题 /job_seg_range，
        # 在下一次 coverage/start 时一次性消费（见 coverage_node._on_seg_range / cmd_start）。
        self.job_seg_range_pub = self.create_publisher(String, TOPIC_JOB_SEG_RANGE, 10)
        # 路径方案切换：App POST /path/set-variant 后由这两个话题下发到 coverage_node。
        self.path_variant_pub = self.create_publisher(Int32, TOPIC_PATH_VARIANT, _LATCHED)
        self.edge_sweep_pub = self.create_publisher(Bool, TOPIC_EDGE_SWEEP, _LATCHED)

        # ---- 服务客户端 ----
        self._trigger_clients: dict[str, Any] = {'save_map': self.create_client(Trigger, 'save_map')}
        self._set_params_clients: dict[str, Any] = {}
        self._mission_cmd_client = self.create_client(
            MissionCommand, 'mission/command', callback_group=cb)
        # 自动标定：标定要几十秒，必须用独立回调组，避免阻塞其它 service/订阅
        self._calib_client = self.create_client(
            CalibrateVoxel, 'relocalization/calibrate_voxel', callback_group=cb)
        # App 点云对齐取点：relocalization 按需采样，无请求时不发布/不计算。
        self._scan_points_client = self.create_client(
            GetScanPoints, 'relocalization/get_scan_points', callback_group=cb)
        # 取点节流缓存：1 秒内复用同一帧结果，避免 App 高频轮询反复触发采样。
        # 时间戳用 monotonic（取点方法在 to_thread 里调用，可能并发进入）。
        self._scan_cache: dict = {'at': 0.0, 'key': None, 'data': None}

        # ---- Nav2 NavigateToPose action（单点导航）----
        self._nav_action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose',
                                               callback_group=cb)
        self._nav_goal_handle = None
        self._nav_status = {'state': 'idle', 'message': ''}

    # ------------------------------------------------------------------ cache
    def _make_cache_cb(self, key):
        def _cb(msg):
            with self._lock:
                entry = (msg, time.monotonic())
                self._latest[key] = entry
                # 协议话题常量带前导斜杠（TOPIC_SEGMENT_TOTAL='/segment_total' 等），
                # 而 HTTP/WS 路由历来用不带斜杠的 key 读（get_latest('segment_total')）。
                # 两种写法都存一份，否则缓存里明明有值却永远 miss——2026-12-15 实车
                # 规划完成（segment_count=5）但 App 弹窗「总段数」一直 0 的根因。
                if key.startswith('/'):
                    self._latest[key[1:]] = entry
        return _cb

    def get_latest(self, key, max_age: Optional[float] = None):
        """返回 (msg, age_sec) 或 None（没收到过/太旧）。"""
        with self._lock:
            entry = self._latest.get(key)
        if entry is None:
            return None
        msg, t = entry
        age = time.monotonic() - t
        if max_age is not None and age > max_age:
            return None
        return msg, age

    def full_path_points(self, max_points: int = 2000) -> list:
        """App 用的作业路径点 [[x,y], ...]；无规划/已清区时返回 []。"""
        entry = self.get_latest('coverage/path')
        return path_to_points(entry[0], max_points) if entry else []

    def segment_labels(self) -> list:
        """段号标签 [[段号,x,y], ...]；解析 coverage_node 的 latched JSON。

        任何异常都降级为空数组：接口不能因为一段坏报文 500，App 最多是不画标记。
        """
        entry = self.get_latest(TOPIC_SEGMENT_LABELS, max_age=None)
        if entry is None:
            return []
        try:
            data = json.loads(getattr(entry[0], 'data', '') or '[]')
            if not isinstance(data, list):
                return []
            labels = []
            for row in data:
                if not isinstance(row, (list, tuple)) or len(row) < 3:
                    continue
                labels.append([int(row[0]), float(row[1]), float(row[2])])
            return labels
        except (ValueError, TypeError, IndexError):
            return []

    def clear_job_cache(self) -> list[str]:
        """清掉桥侧缓存的上一轮作业现场，返回实际清掉的 key（规范名，不带 /）。

        TRANSIENT_LOCAL 话题在 coverage_node 重发空值前仍可能送到，所以调用方还要
        通过 coverage/stop + coverage/clear_region 让 ROS 侧也覆盖发布一次。
        """
        names = list(dict.fromkeys(k.lstrip('/') for k in _JOB_CACHE_KEYS))
        cleared = []
        with self._lock:
            for name in names:
                hit = False
                for key in (name, '/' + name):
                    if key in self._latest:
                        self._latest.pop(key, None)
                        hit = True
                if hit:
                    cleared.append(name)
        return cleared

    # ------------------------------------------------------------------ region (App 作业选区，供 WS 回推)
    def set_selected_region(self, points):
        """记录 App 提交成功的框选区域（map 系顶点列表），供 WS 回推。"""
        with self._lock:
            self._selected_region = [[float(p[0]), float(p[1])] for p in (points or [])]

    def clear_selected_region(self):
        with self._lock:
            self._selected_region = []

    def selected_region(self) -> list:
        with self._lock:
            return [list(p) for p in self._selected_region]

    # ------------------------------------------------------------------ publish
    def publish_cmd_vel_manual(self, linear_x: float, angular_z: float):
        t = Twist()
        t.linear.x = float(linear_x)
        t.angular.z = float(angular_z)
        self.cmd_vel_manual_pub.publish(t)

    def publish_coverage_empty(self, name: str) -> bool:
        pub = self.coverage_empty_pubs.get(name)
        if pub is None:
            return False
        pub.publish(Empty())
        return True

    def publish_selected_region(self, points, timeout: float = 5.0) -> tuple[bool, str]:
        """发布 App 框选区域；只有 coverage_node 真的订阅了才返回成功。

        旧版本只返回一句 "subscriber not available"，分不清是 coverage 没启动、
        还是话题被命名空间/remap 改掉、或是根本没重建安装，排查成本很高。
        这里在超时后补上这几个可核查信号。
        """
        deadline = time.monotonic() + timeout
        while self.selected_region_pub.get_subscription_count() == 0:
            if time.monotonic() >= deadline:
                cov = self.get_latest('coverage/state', max_age=5.0)
                namespace = self.get_namespace() or '/'
                env = (f"ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', '<unset>')}, "
                       f"RMW_IMPLEMENTATION={os.environ.get('RMW_IMPLEMENTATION', '<unset>')}")
                if cov is None:
                    hint = ('coverage_node 未运行，或 /coverage/state 已超过 5s 未更新；'
                            '先在车上查 coverage 进程，必要时重启 app 模块')
                else:
                    hint = (f'coverage 在线（state={cov[0].data}）但没有订阅 '
                            f'{TOPIC_SELECTED_REGION_POINTS}；检查是否重建/重启过 coverage_node、'
                            'launch 是否传了 start_coverage:=false，以及两侧 namespace/remap 是否一致')
                return False, (f'{TOPIC_SELECTED_REGION_POINTS} subscriber not available: {hint} '
                               f'(bridge namespace={namespace}; {env})')
            time.sleep(0.05)
        self.selected_region_pub.publish(String(data=json.dumps({'points': points}, ensure_ascii=False)))
        return True, 'region accepted'

    # ------------------------------------------------------------------ 作业速度 (App /working/params)
    def publish_work_speed(self, v: float):
        self.work_speed_pub.publish(Float32(data=float(v)))

    def publish_work_turn_speed(self, w: float):
        self.work_turn_speed_pub.publish(Float32(data=float(w)))

    def _set_params_client(self, node_name: str):
        with self._lock:
            key = f'/{node_name}/set_parameters'
            client = self._set_params_clients.get(key)
            if client is None:
                client = self.create_client(SetParameters, key)
                self._set_params_clients[key] = client
            return client

    def force_work_speed(self, v: float | None = None, w: float | None = None,
                         timeout: float = 3.0) -> tuple[bool, str]:
        """强制下发作业速度并等待确认，保证「立刻生效」且不被默认值改写。

        2026-12-14：速度只由控制模块 coverage_node 决定。此前还会写
        speed_manager 的 max_linear/max_angular，它再乘 safety_margin=1.2
        下发到 safety_guard.max_v，默认值 0.03×1.2=0.036 会把 App 的 0.1
        钳到 0.036。speed_manager 已从启动链移除，这里也不再写它的参数；
        安全链不做任何限速/换算，急停除外。

        两重保障：
          1) 用 SetParameters 服务直接写 coverage_node 的 motion.v_cmd/w_cmd；
          2) 再发布 latched 话题，覆盖任何晚加入的订阅者。
        任一步失败都返回 False，API 不应谎报成功。
        """
        errors = []
        targets = (
            ('coverage', v, 'motion.v_cmd', w, 'motion.w_cmd'),
        )
        for node_name, pv, pk, pw, wk in targets:
            params = []
            if pv is not None:
                params.append(_double_param(pk, pv))
            if pw is not None:
                params.append(_double_param(wk, pw))
            if not params:
                continue
            client = self._set_params_client(node_name)
            if not client.wait_for_service(timeout_sec=timeout):
                errors.append(f'{node_name}/set_parameters 不可用')
                continue
            future = client.call_async(SetParameters.Request(parameters=params))
            done = threading.Event()
            future.add_done_callback(lambda _f: done.set())
            if not done.wait(timeout=timeout):
                errors.append(f'{node_name}/set_parameters 超时')
                continue
            res = future.result()
            if res is None or any(not r.successful for r in res.results):
                errors.append(f'{node_name} 拒绝速度参数')
        if errors:
            return False, '; '.join(errors)

        if v is not None:
            self.publish_work_speed(v)
        if w is not None:
            self.publish_work_turn_speed(w)
        return True, 'speed applied'

    # ------------------------------------------------------------------ chassis / grinder (运动底盘)
    def publish_disc_speed(self, rpm: int):
        self.disc_speed_pub.publish(Int16(data=int(rpm)))

    def publish_disc_switch(self, on: bool):
        self.disc_switch_pub.publish(Int16(data=1 if on else 0))

    def publish_disc_lift(self, value: int):
        self.disc_lift_pub.publish(Int16(data=int(value)))

    def publish_initial_pose(self, x: float, y: float, yaw: float):
        """发布 map 系下的位姿提示（/initialpose），让 relocalization 以该位姿重新配准。

        与 /slam/origin 手动设原点走同一个话题/同一套语义，供 LIO 看门狗在重启
        FAST-LIO 后把「原位置」作为初值重新全局定位（不是从零盲搜，避免认错位置）。
        """
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(x), float(y)
        msg.pose.pose.orientation.z = math.sin(float(yaw) / 2.0)
        msg.pose.pose.orientation.w = math.cos(float(yaw) / 2.0)
        self.initialpose_pub.publish(msg)

    def publish_light(self, on: bool):
        self.light_pub.publish(Int16(data=1 if on else 0))

    def publish_motor_reset(self, side: int):
        """side: 1=左电机复位, 2=右电机复位（见 grinder_remote.py 的 /grinder/reset 约定）。"""
        self.grinder_reset_pub.publish(Int16(data=int(side)))

    def publish_job_seg_range(self, seg_from: int, seg_to: int = -1):
        """下发 App 选定的作业段范围；coverage_node 在下一次 coverage/start 时消费。"""
        self.job_seg_range_pub.publish(
            String(data=json.dumps({'from': int(seg_from), 'to': int(seg_to)})))

    def publish_working_width(self, width: float):
        """下发 App 的工作宽度（磨盘有效清扫宽 m）→ coverage_node 的 plan.clean_width。

        latched：coverage_node 晚启动也能拿到 App 已设的值，不会退回 yaml 默认 1.55。
        """
        self.working_width_pub.publish(Float32(data=float(width)))

    # ------------------------------------------------------------------ 路径方案（24 variant）
    def set_path_variant(self, variant: int, edge_sweep: bool | None = None) -> tuple[bool, str, dict]:
        """发布路径方案切换指令，返回 (ok, message, applied)。

        coverage_node 收到 /path_variant 后用当前选区重新规划；是否真的生效由
        /coverage/variant_applied（latched）回执体现。作业进行中 coverage_node 会
        拒绝切换（话题单向，这里无法同步得知），以 WS 回显的真实方案为准。
        """
        v = int(variant) % 24
        self.path_variant_pub.publish(Int32(data=v))
        # 记录用户意图：HTTP 已受理就立刻记下，不等 coverage 回执。WS/接口回显优先读
        # coverage 的实时回执，但 coverage 拒绝（作业中）/回执丢失时以这里兜底，
        # 避免 App 读到默认 0 后一直重发 0（variant 锁死 0）。
        with self._lock:
            self._requested_variant = v
            if edge_sweep is not None:
                self._requested_edge_sweep = bool(edge_sweep)
        if edge_sweep is not None:
            self.edge_sweep_pub.publish(Bool(data=bool(edge_sweep)))
        applied = {'variant': v}
        if edge_sweep is not None:
            applied['edge_sweep'] = bool(edge_sweep)
        return True, f'path variant {v} applied', applied

    def applied_variant(self) -> dict:
        """当前生效方案：优先读 coverage_node 的实时回执，未收到/解析失败时回退到
        App 最近一次成功下发的方案（本进程内记录），最后才回退 0/False。

        之前只认回执、无回执就回退硬编码 0：coverage 重启早于 bridge、或作业中拒绝
        切换时，回执不更新，App 永远读到 0 并持续下发 0（2026-12-15 实车日志）。
        coverage 回执一旦到达即覆盖本地记录，仍是权威来源。
        """
        with self._lock:
            fallback_variant = self._requested_variant
            fallback_es = self._requested_edge_sweep
        entry = self.get_latest(TOPIC_VARIANT_APPLIED, max_age=None)
        if entry is None:
            return {'variant': fallback_variant, 'edge_sweep': fallback_es, 'available': False}
        try:
            data = json.loads(getattr(entry[0], 'data', '{}') or '{}')
            return {'variant': int(data.get('variant', fallback_variant)) % 24,
                    'edge_sweep': bool(data.get('edge_sweep', fallback_es)),
                    'available': True}
        except (ValueError, TypeError):
            return {'variant': fallback_variant, 'edge_sweep': fallback_es, 'available': False}

    # ------------------------------------------------------------------ services
    def _trigger_client(self, service_name: str):
        with self._lock:
            client = self._trigger_clients.get(service_name)
            if client is None:
                client = self.create_client(Trigger, service_name)
                self._trigger_clients[service_name] = client
            return client

    def mapping_online(self):
        return self._trigger_clients['save_map'].service_is_ready()

    def localization_readiness(self) -> tuple[bool, str]:
        status = self.get_latest('localization/status', max_age=2.0)
        state = self.get_latest('localization/state', max_age=2.0)
        ready = self.get_latest('localization/ready', max_age=2.0)
        state_name = status[0].state if status else (state[0].data if state else '')
        is_ready = bool(ready and ready[0].data) or bool(status and status[0].ready)
        # status.ready=true 的语义就是"已有有效位姿"。不再把 /global_pose 的缓存
        # 新鲜度作为硬门槛：DDS 发现偶发延迟时它会误判，导致 App 明明 TRACKING 却
        # 一直提示"定位未就绪"。位姿展示仍由 /global_pose 缓存负责。
        if state_name != 'TRACKING' or not is_ready:
            return False, '定位未就绪，请先启动定位并等待 TRACKING 与有效位姿'
        return True, '定位已就绪'

    def live_grid(self):
        if not self.mapping_online():
            return None
        with self._lock:
            return self._latest.get('map')

    def clear_grid(self):
        with self._lock:
            self._latest.pop('map', None)

    def call_trigger(self, service_name: str, timeout: float = 5.0) -> tuple[bool, str]:
        """同步调用一个 std_srvs/Trigger 服务，阻塞调用方线程直到结果或超时。
        仅能从非 rclpy executor 线程调用（FastAPI 的线程池里调用是安全的）。"""
        client = self._trigger_client(service_name)
        if not client.wait_for_service(timeout_sec=timeout):
            return False, f'service {service_name} not available'
        future = client.call_async(Trigger.Request())
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(timeout=timeout):
            return False, f'service {service_name} timed out'
        res = future.result()
        if res is None:
            return False, f'service {service_name} returned no result'
        return bool(res.success), res.message

    def call_calibrate_voxel(self, voxel_min: float = 0.5, voxel_max: float = 2.0,
                             candidates: int = 8, trials: int = 3, trial_interval: float = 1.0,
                             apply_best: bool = False, timeout: float = 180.0):
        """调用 relocalization/calibrate_voxel 自动标定，阻塞直到完成（仅从非 executor 线程调用）。
        返回 (success, message, best_voxel, report_json)。"""
        if not self._calib_client.wait_for_service(timeout_sec=5.0):
            return False, 'calibrate_voxel service not available', 0.0, ''
        req = CalibrateVoxel.Request()
        req.voxel_min = float(voxel_min)
        req.voxel_max = float(voxel_max)
        req.candidates = int(candidates)
        req.trials = int(trials)
        req.trial_interval = float(trial_interval)
        req.apply_best = bool(apply_best)
        future = self._calib_client.call_async(req)
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(timeout=timeout):
            return False, f'calibrate_voxel timed out after {timeout}s', 0.0, ''
        res = future.result()
        if res is None:
            return False, 'calibrate_voxel returned no result', 0.0, ''
        return bool(res.success), res.message, float(res.best_voxel), res.report

    def get_scan_points(self, max_points: int = 1000, timeout: float = 5.0) -> dict:
        """按需取一帧底盘系点云（仅 xy、最多 1000 个），供 App 与 PGM 对齐设初始位姿。

        relocalization 侧完全按需计算：没有请求就不采样、不发布。返回 dict：
          {available, points: [[x, y], ...], frame, count, reason?}
        仅从非 executor 线程调用（FastAPI 里用 asyncio.to_thread）。

        节流：SCAN_SAMPLE_INTERVAL_S（默认 1s）内对相同 max_points 的请求复用缓存，
        把真正打向 relocalization 的采样频率限制到 1Hz。只缓存成功结果；取点失败
        不缓存，避免把 service 暂不可用的瞬时故障固化成 1 秒陈旧数据。
        """
        key = int(max_points)
        now = time.monotonic()
        with self._lock:
            cached = self._scan_cache
            if (SCAN_SAMPLE_INTERVAL_S > 0.0 and cached['data'] is not None
                    and cached['key'] == key
                    and now - cached['at'] < SCAN_SAMPLE_INTERVAL_S):
                return cached['data']

        # 真正的取点放在锁外，避免并发请求串行等待 ROS service（最长 timeout 秒）。
        data = self._fetch_scan_points(key, timeout)

        with self._lock:
            if data.get('available'):
                self._scan_cache = {
                    'at': time.monotonic(), 'key': key, 'data': data}
            return data

    def _fetch_scan_points(self, max_points: int, timeout: float) -> dict:
        """真正向 relocalization 取一帧点（无节流），供 get_scan_points 调用。"""
        if not self._scan_points_client.wait_for_service(timeout_sec=timeout):
            return {'available': False, 'reason': 'service relocalization/get_scan_points not available'}
        req = GetScanPoints.Request()
        req.max_points = int(max_points)
        future = self._scan_points_client.call_async(req)
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(timeout=timeout):
            return {'available': False, 'reason': f'get_scan_points timed out after {timeout}s'}
        res = future.result()
        if res is None or not res.success:
            reason = getattr(res, 'message', '') if res is not None else 'no response'
            return {'available': False, 'reason': reason or 'get_scan_points failed'}
        flat = list(res.points)
        points = [[float(flat[i]), float(flat[i + 1])] for i in range(0, len(flat) - 1, 2)]
        return {'available': True, 'points': points, 'frame': res.frame, 'count': int(res.count)}

    def call_mission_command(self, command: str, payload: str, timeout: float = 5.0):
        if not self._mission_cmd_client.wait_for_service(timeout_sec=timeout):
            return False, 'mission/command service not available'
        req = MissionCommand.Request(command=command, payload=payload)
        future = self._mission_cmd_client.call_async(req)
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(timeout=timeout):
            return False, 'mission/command timed out'
        res = future.result()
        if res is None:
            return False, 'mission/command returned no result'
        return bool(res.success), res.message

    # ------------------------------------------------------------------ nav2 single-point action
    def send_nav_goal(self, x: float, y: float, yaw: float) -> tuple[bool, str]:
        if not self._nav_action_client.wait_for_server(timeout_sec=2.0):
            return False, 'navigate_to_pose action server not available'
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        import math
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        self._nav_status = {'state': 'sending', 'message': ''}
        send_future = self._nav_action_client.send_goal_async(
            goal, feedback_callback=self._on_nav_feedback)

        def _on_goal_response(fut):
            handle = fut.result()
            if handle is None or not handle.accepted:
                self._nav_status = {'state': 'rejected', 'message': 'goal rejected'}
                return
            self._nav_goal_handle = handle
            self._nav_status = {'state': 'running', 'message': ''}
            handle.get_result_async().add_done_callback(self._on_nav_result)

        send_future.add_done_callback(_on_goal_response)
        return True, 'goal sent'

    def _on_nav_feedback(self, feedback_msg):
        fb = feedback_msg.feedback
        self._nav_status = {
            'state': 'running',
            'message': '',
            'distance_remaining': float(getattr(fb, 'distance_remaining', 0.0)),
        }

    def _on_nav_result(self, fut):
        result = fut.result()
        status = result.status if result is not None else GoalStatus.STATUS_UNKNOWN
        state = {
            GoalStatus.STATUS_SUCCEEDED: 'succeeded',
            GoalStatus.STATUS_CANCELED: 'canceled',
            GoalStatus.STATUS_ABORTED: 'aborted',
        }.get(status, 'unknown')
        self._nav_status = {'state': state, 'message': ''}
        self._nav_goal_handle = None

    def cancel_nav_goal(self) -> tuple[bool, str]:
        if self._nav_goal_handle is None:
            return False, 'no active navigation goal'
        self._nav_goal_handle.cancel_goal_async()
        self._nav_status = {'state': 'canceling', 'message': ''}
        return True, 'cancel requested'

    def nav_status(self):
        return dict(self._nav_status)


class RosBridge:
    """FastAPI 侧的单例封装：拥有后台 executor 线程，暴露给路由调用的方法
    都是普通同步方法（FastAPI 路由里用 `await asyncio.to_thread(...)` 调用，
    和参考实现的 `asyncio.to_thread(invoke, ...)` 风格一致）。"""

    def __init__(self):
        self._node: Optional[AppBridgeNode] = None
        self._executor: Optional[MultiThreadedExecutor] = None
        self._thread: Optional[threading.Thread] = None

    def start(self):
        if self._node is not None:
            return
        if not rclpy.ok():
            rclpy.init(args=None)
        self._node = AppBridgeNode()
        self._executor = MultiThreadedExecutor(num_threads=4)
        self._executor.add_node(self._node)
        self._thread = threading.Thread(target=self._executor.spin, daemon=True)
        self._thread.start()

    def stop(self):
        if self._executor is not None:
            self._executor.shutdown()
        if self._node is not None:
            self._node.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()
        self._node = self._executor = self._thread = None

    @property
    def node(self) -> AppBridgeNode:
        if self._node is None:
            raise RuntimeError('RosBridge not started')
        return self._node


ros_bridge = RosBridge()
