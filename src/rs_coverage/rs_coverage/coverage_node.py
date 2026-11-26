"""洗地机全覆盖清扫节点：规划 + RViz 显示 + 执行。

规划：rs_coverage.boustrophedon（静态地图 /map，起点 = 离机器人最近的区域角点，终点 = 最远角点）
执行：逐段调用 Nav2 —— 直线段 FollowPath（RPP 严格跟踪给定路径），行末直角转弯 Spin（停车原地转 90°）
避障：清扫行被挡住 → ComputePathToPose 绕行到行上障碍后方的空闲点（平滑路线，不要求直角）→ 继续本行
启动：RViz 中点击 “▶ 开始清扫” 按钮（InteractiveMarker），或 /coverage/start（std_msgs/Empty / Trigger）

话题
  订阅  /map  /global_pose  /localization/ready  /global_costmap/costmap  /coverage/start /pause /stop (Empty)
  发布  /coverage/path (nav_msgs/Path，全路径)  /coverage/markers (MarkerArray)
        /coverage/avoidance_path (nav_msgs/Path，当前绕障路线)  /coverage/state (String, latched)  /coverage/active (Bool)
服务  /coverage/start /pause /stop /replan (std_srvs/Trigger)
参数可用 ros2 param set 在线修改，空闲时自动重新规划（clean_width、overlap、sweep_angle ...）
"""
import json
import math
import time
from collections import deque

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point, PoseStamped, Twist
from interactive_markers import InteractiveMarkerServer
from nav2_msgs.action import ComputePathToPose, FollowPath, NavigateToPose, Spin
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rcl_interfaces.msg import SetParametersResult
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, ColorRGBA, Empty, Header, String
from std_srvs.srv import Trigger
from visualization_msgs.msg import InteractiveMarker, InteractiveMarkerControl, Marker, MarkerArray

from .boustrophedon import CoveragePlanner, Params, Step

PARAMS = dict(clean_width=0.50, overlap=0.10, adaptive_spacing=True, sweep_angle=float('nan'), angle_step=5.0,
              footprint=[0.10, 0.195, 0.10, -0.195, -0.32, -0.195, -0.32, 0.195],
              drive_margin=0.15, turn_margin=0.12, start_clearance=0.9, drive_clearance=-1.0, turn_clearance=-1.0,
              plan_resolution=0.10, min_row_length=0.30, occupied_threshold=50, unknown_is_free=False)
COLORS = {'sweep': (0.12, 0.47, 0.96, 0.9), 'lateral': (0.90, 0.20, 0.20, 0.95),
          'transit': (1.0, 0.55, 0.0, 0.9), 'done': (0.15, 0.80, 0.30, 0.9), 'avoid': (1.0, 0.0, 1.0, 1.0)}


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def rgba(c):
    return ColorRGBA(r=float(c[0]), g=float(c[1]), b=float(c[2]), a=float(c[3]))


class CoverageNode(Node):
    def __init__(self):
        super().__init__('coverage')
        for k, v in PARAMS.items():
            self.declare_parameter(k, v)
        self.declare_parameter('path_step', 0.05)              # 发给控制器的路径点间距
        self.declare_parameter('sweep_goal_checker', 'precise_goal_checker')
        self.declare_parameter('transit_goal_checker', 'general_goal_checker')
        self.declare_parameter('controller_id', 'FollowPath')
        self.declare_parameter('turn_skip_angle', 0.05)        # rad，小于此角度不原地转
        self.declare_parameter('avoid_lookahead', 0.8)         # 绕障重回行线时，跳过障碍后至少前进的距离 m
        self.declare_parameter('avoid_retries', 2)
        self.declare_parameter('max_consecutive_skips', 3)
        # 转移路径拆成“原地转 + 直线”：纯追踪在拐角会切弯，贴墙拐角处会顶墙
        self.declare_parameter('straight_transit', True)
        # 直线跟踪器：清扫行/横移/直线转移/原地转弯由本节点直接闭环控制（横向误差 + 航向误差，精确停车），
        # 只有绕障路线交给 Nav2 FollowPath。tracker: line | nav2
        self.declare_parameter('tracker', 'line')
        # 转移（去起点、区域之间）：nav2 = NavigateToPose（全局重规划 + 局部避障）；line = 直线跟踪
        self.declare_parameter('transit_mode', 'nav2')
        self.declare_parameter('track.creep_dist', 0.25)       # 末段距离：线速度线性降到 0
        self.declare_parameter('track.creep_speed', 0.12)      # 进入末段时的最大速度
        self.declare_parameter('track.max_turn_w', 0.8)        # 原地转弯最大角速度（与调速取小）
        self.declare_parameter('track.settle_time', 0.3)       # 停稳保持时间 s
        self.declare_parameter('track.stop_v', 0.02)           # 判定停稳：|v| <
        self.declare_parameter('track.stop_w', 0.05)           # 判定停稳：|w| <
        self.declare_parameter('track.lookahead_min', 0.35)    # 前视距离下限 m
        self.declare_parameter('track.lookahead_time', 1.0)    # 前视距离 = 速度 × 此时间
        self.declare_parameter('track.max_w_straight', 0.6)    # 直行时最大纠偏角速度
        self.declare_parameter('track.realign_angle', 0.5)     # 航向偏差 > 此值先原地对正 rad
        self.declare_parameter('track.k_turn', 2.0)
        self.declare_parameter('track.accel', 0.8)
        self.declare_parameter('track.ang_accel', 3.0)
        self.declare_parameter('track.ang_decel', 1.5)
        self.declare_parameter('track.goal_tolerance', 0.03)
        self.declare_parameter('track.turn_tolerance', 0.03)
        self.declare_parameter('track.decel', 0.6)
        self.declare_parameter('track.min_speed', 0.05)
        self.declare_parameter('track.min_turn_speed', 0.15)
        self.declare_parameter('track.stall_time', 4.0)        # 无进展超过此时间 → 判定被挡，触发绕障
        self.declare_parameter('track.pose_timeout', 0.5)
        self.declare_parameter('replan_on_start_dist', 1.0)    # 开始时机器人离规划起点 > 此距离则重新规划
        self.add_on_set_parameters_callback(self.on_params)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.map = None
        self.costmap = None
        self.pose = None            # (x, y, yaw) 控制用（融合）
        self.gpose = None           # 最近全局位姿
        self.ready = False
        self.plan = None
        self.plan_robot = None
        self.state = 'IDLE'
        self.idx = 0
        self.goal_handle = None
        self.retries = 0
        self.avoid_queue = []       # 绕障时插入的临时步骤
        self.dirty_params = False
        self.viz_dirty = True

        self.create_subscription(OccupancyGrid, 'map', self.on_map, latched)
        self.create_subscription(OccupancyGrid, 'global_costmap/costmap', lambda m: setattr(self, 'costmap', m), 1)
        self.create_subscription(PoseStamped, 'global_pose', self.on_pose, 10)
        # 控制用位姿 = 最近一次全局位姿 ⊕ 之后的轮速里程计增量（50 Hz，无配准延迟）→ 消除 10 Hz 定位滞后导致的过冲
        self.declare_parameter('wheel_odom_topic', '/wheel/odom')
        self.wheel_hist = deque(maxlen=200)        # (t, x, y, yaw, v, w)
        self.anchor = None                         # (global (x,y,yaw), wheel (x,y,yaw) at same stamp)
        self.meas_v = self.meas_w = 0.0
        self.create_subscription(Odometry, self.get_parameter('wheel_odom_topic').value, self.on_wheel, 50)
        self.create_subscription(Bool, 'localization/ready', lambda m: setattr(self, 'ready', m.data), latched)
        self.create_subscription(Empty, 'coverage/start', lambda _m: self.cmd_start(), 1)
        self.create_subscription(Empty, 'coverage/pause', lambda _m: self.cmd_pause(), 1)
        self.create_subscription(Empty, 'coverage/stop', lambda _m: self.cmd_stop(), 1)
        self.path_pub = self.create_publisher(Path, 'coverage/path', latched)
        self.avoid_pub = self.create_publisher(Path, 'coverage/avoidance_path', latched)
        self.marker_pub = self.create_publisher(MarkerArray, 'coverage/markers', latched)
        self.state_pub = self.create_publisher(String, 'coverage/state', latched)
        self.active_pub = self.create_publisher(Bool, 'coverage/active', latched)
        for name, fn in (('start', self.cmd_start), ('pause', self.cmd_pause), ('stop', self.cmd_stop),
                         ('replan', self.cmd_replan), ('confirm_region', lambda: self.cmd_confirm_region()),
                         ('next_start_corner', lambda: self.cmd_cycle_start())):
            self.create_service(Trigger, f'coverage/{name}', self._srv(fn))
        # 清扫区域：RViz 中的可拖拽矩形框（InteractiveMarker）。拖 4 个角点调整大小、拖中心平移，
        # 点“✔ 规划区域”才规划；“⇄ 起点”在 4 个角之间切换清扫起点（默认离机器人最近的角）
        self.box = None             # [x0, y0, x1, y1] 编辑中的框（未确认）
        self.region = None          # 已确认的 (x0, y0, x1, y1)
        self.region_start = None
        self.start_corner = None    # 0..3，None = 离机器人最近
        self.declare_parameter('require_region', True)
        self.declare_parameter('default_box_size', 6.0)
        self.create_service(Trigger, 'coverage/clear_region', self._srv(self.cmd_clear_region))
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel_nav', 10)
        self.create_subscription(String, 'speed/current', self.on_speed, latched)
        self.vmax, self.wmax = 0.35, 0.6
        self.track = None
        self.pose_time = None
        self.create_timer(0.05, self.track_loop)
        self.follow = ActionClient(self, FollowPath, 'follow_path')
        self.spin = ActionClient(self, Spin, 'spin')
        self.compute = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.navigate = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.ui = InteractiveMarkerServer(self, 'coverage_ui')
        self.set_state('IDLE')
        self.path_pub.publish(Path(header=self.header()))      # 清掉上一次运行残留的显示
        self.viz_dirty = True
        self.get_logger().info('coverage ready: drag the box in RViz, press ✔ 规划区域, then ▶ START')
        self.create_timer(0.5, self.tick)

    # ------------------------------------------------------------------ inputs
    def _srv(self, fn):
        def cb(_req, res):
            res.success, res.message = fn()
            return res
        return cb

    def on_params(self, params):
        if any(p.name in PARAMS for p in params):
            self.dirty_params = True
        return SetParametersResult(successful=True)

    def on_map(self, m):
        key = (m.info.width, m.info.height, round(m.info.resolution, 4),
               round(m.info.origin.position.x, 3), round(m.info.origin.position.y, 3), hash(bytes(np.asarray(m.data, np.int8))))
        changed = key != getattr(self, '_map_key', None)
        self._map_key = key
        self.map = m
        if changed and self.state in ('IDLE', 'DONE', 'FAILED'):
            self.plan = None
            self._plan_failed = False            # 地图内容变化才重新规划（重复收到同一张地图不刷新）

    def on_pose(self, m):
        self.gpose = (m.pose.position.x, m.pose.position.y, yaw_of(m.pose.orientation))
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        w = self.wheel_at(t)
        self.anchor = (self.gpose, w) if w is not None else None
        self.pose = self.fused_pose() or self.gpose
        self.pose_time = time.monotonic()

    def on_wheel(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        p = m.pose.pose
        self.wheel_hist.append((t, p.position.x, p.position.y, yaw_of(p.orientation)))
        self.meas_v, self.meas_w = m.twist.twist.linear.x, m.twist.twist.angular.z
        fp = self.fused_pose()
        if fp is not None:
            self.pose = fp
            self.pose_time = time.monotonic()

    def wheel_at(self, t):
        if not self.wheel_hist:
            return None
        best = min(self.wheel_hist, key=lambda s: abs(s[0] - t))
        return best[1:4] if abs(best[0] - t) < 0.1 else None

    def fused_pose(self):
        if self.anchor is None or not self.wheel_hist:
            return None
        (gx, gy, gyaw), (ax, ay, ayaw) = self.anchor
        _, wx, wy, wyaw = self.wheel_hist[-1]
        c, s = math.cos(-ayaw), math.sin(-ayaw)
        dx, dy = c * (wx - ax) - s * (wy - ay), s * (wx - ax) + c * (wy - ay)   # 增量（锚点车体系）
        dyaw = wrap(wyaw - ayaw)
        c2, s2 = math.cos(gyaw), math.sin(gyaw)
        return (gx + c2 * dx - s2 * dy, gy + s2 * dx + c2 * dy, wrap(gyaw + dyaw))

    # ------------------------------------------------------------------ region box
    def corners(self, box):
        x0, y0, x1, y1 = box
        return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]

    def init_box(self):
        if self.box is not None or self.map is None:
            return
        i = self.map.info
        mx0, my0 = i.origin.position.x, i.origin.position.y
        mx1, my1 = mx0 + i.width * i.resolution, my0 + i.height * i.resolution
        h = self.get_parameter('default_box_size').value / 2
        cx, cy = self.pose[:2] if self.pose else ((mx0 + mx1) / 2, (my0 + my1) / 2)
        self.box = [max(mx0, cx - h), max(my0, cy - h), min(mx1, cx + h), min(my1, cy + h)]
        self.draw_box()

    def start_index(self, box):
        if self.start_corner is not None:
            return self.start_corner
        ref = self.pose[:2] if self.pose else (box[0], box[1])
        cs = self.corners(box)
        return min(range(4), key=lambda k: math.hypot(cs[k][0] - ref[0], cs[k][1] - ref[1]))

    def box_handle(self, name, x, y, color, size):
        im = InteractiveMarker(header=self.header(), name=name, description='', scale=size * 2.5)
        im.pose.position.x, im.pose.position.y, im.pose.position.z = float(x), float(y), 0.05
        im.pose.orientation.w = 1.0
        mk = Marker(type=Marker.CYLINDER)
        mk.scale.x = mk.scale.y = size
        mk.scale.z = 0.08
        mk.color = rgba(color)
        ctrl = InteractiveMarkerControl(interaction_mode=InteractiveMarkerControl.MOVE_PLANE, always_visible=True)
        ctrl.orientation.w = ctrl.orientation.y = 0.7071068     # 平面法向 = z → 在 xy 平面拖动
        ctrl.markers = [mk]
        im.controls.append(ctrl)
        return im

    def draw_box(self):
        if self.box is None:
            return
        cs = self.corners(self.box)
        si = self.start_index(self.box)
        for k, (x, y) in enumerate(cs):
            col = (0.1, 1.0, 0.2, 1.0) if k == si else (0.0, 0.9, 1.0, 1.0)
            self.ui.insert(self.box_handle(f'box_c{k}', x, y, col, 0.3), feedback_callback=self.on_box)
        cx, cy = (self.box[0] + self.box[2]) / 2, (self.box[1] + self.box[3]) / 2
        self.ui.insert(self.box_handle('box_center', cx, cy, (0.0, 0.9, 1.0, 0.5), 0.4), feedback_callback=self.on_box)
        self.ui.applyChanges()
        self.viz_dirty = True

    def on_box(self, fb):
        if self.state in ('RUNNING', 'AVOIDING'):
            self.draw_box()                                  # 执行中不允许改框：弹回
            return
        if fb.event_type not in (fb.POSE_UPDATE, fb.MOUSE_UP):
            return
        x, y = fb.pose.position.x, fb.pose.position.y
        x0, y0, x1, y1 = self.box
        if fb.marker_name == 'box_center':
            cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
            dx, dy = x - cx, y - cy
            self.box = [x0 + dx, y0 + dy, x1 + dx, y1 + dy]
        else:
            k = int(fb.marker_name[-1])
            ox, oy = self.corners(self.box)[(k + 2) % 4]    # 对角保持不动
            self.box = [min(x, ox), min(y, oy), max(x, ox), max(y, oy)]
            if self.start_corner is not None:               # 拖动后保持起点在同一物理角
                self.start_corner = None
        if fb.event_type == fb.MOUSE_UP:
            if self.region is not None:                     # 改了框：之前的规划作废，需重新确认
                self.region = self.region_start = None
                self.plan = None
                self.publish_path()
            self.draw_box()
        self.viz_dirty = True

    def cmd_confirm_region(self):
        if self.state in ('RUNNING', 'AVOIDING'):
            return False, 'busy'
        self.init_box()
        if self.box is None:
            return False, 'no map yet'
        x0, y0, x1, y1 = self.box
        if x1 - x0 < 0.5 or y1 - y0 < 0.5:
            return False, 'region too small (< 0.5 m)'
        cs = self.corners(self.box)
        self.region = (x0, y0, x1, y1)
        self.region_start = cs[self.start_index(self.box)]
        self.set_state('IDLE')
        self._plan_failed = False
        ok, msg = self.make_plan()
        self.update_ui()
        return ok, msg

    def cmd_cycle_start(self):
        if self.box is None or self.state in ('RUNNING', 'AVOIDING'):
            return False, 'busy or no box'
        self.start_corner = (self.start_index(self.box) + 1) % 4
        if self.region is not None:
            return self.cmd_confirm_region()
        self.draw_box()
        return True, f'start corner {self.start_corner}'

    def cmd_clear_region(self):
        if self.state in ('RUNNING', 'AVOIDING'):
            return False, 'busy'
        self.region = self.region_start = None
        self.plan = None
        self.publish_path()
        self.viz_dirty = True
        return True, 'region cleared'

    def on_speed(self, m):
        try:
            d = json.loads(m.data)
            self.vmax, self.wmax = float(d['linear']), float(d['angular'])
        except (ValueError, KeyError):
            pass

    def params(self):
        g = {k: self.get_parameter(k).value for k in PARAMS}
        g['sweep_angle'] = float(g['sweep_angle']) if g['sweep_angle'] is not None else float('nan')
        g['footprint'] = tuple(float(v) for v in g['footprint'])
        return Params(**g)

    # ------------------------------------------------------------------ planning
    def make_plan(self):
        if self.map is None or self.pose is None:
            return False, 'waiting for /map and /global_pose'
        if self.region is None and self.get_parameter('require_region').value:
            return False, 'adjust the box in RViz and press ✔ 规划区域 first'
        m = self.map
        t0 = time.time()
        try:
            plan = CoveragePlanner(self.params()).plan(
                m.data, m.info.width, m.info.height, m.info.resolution,
                (m.info.origin.position.x, m.info.origin.position.y), self.pose[:2],
                region=self.region, start_xy=self.region_start)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'coverage planning failed: {e}')
            return False, str(e)
        if self.get_parameter('transit_mode').value == 'nav2':
            plan.steps = self.merge_transits(plan.steps)
        elif self.get_parameter('straight_transit').value:
            plan.steps = self.straighten(plan.steps)
        self.plan, self.plan_robot, self.idx = plan, self.pose[:2], 0
        self.get_logger().info(f'coverage plan in {time.time() - t0:.2f}s: {plan.stats}')
        self.publish_path()
        self.viz_dirty = True
        return True, f'{plan.stats}'

    @staticmethod
    def merge_transits(steps):
        # 连续的 transit（以及夹在中间的 turn）合并为一个目标点，交给 Nav2
        out = []
        for s in steps:
            if s.kind == 'transit' and out and out[-1].kind == 'transit':
                out[-1] = Step('transit', np.vstack([out[-1].points, s.points[1:]]), s.heading, s.cell)
            elif s.kind == 'turn' and out and out[-1].kind == 'transit':
                continue                                     # Nav2 到点时朝向已对正
            else:
                out.append(s)
        return out

    @staticmethod
    def straighten(steps):
        out = []
        for s in steps:
            if s.kind != 'transit' or len(s.points) < 2:
                out.append(s)
                continue
            pts = s.points
            for a, b in zip(pts[:-1], pts[1:]):
                if np.linalg.norm(b - a) < 0.05:
                    continue
                h = math.atan2(b[1] - a[1], b[0] - a[0])
                out.append(Step('turn', np.array([a]), h, s.cell))
                out.append(Step('transit', np.array([a, b]), h, s.cell))
        return out

    def cmd_replan(self):
        if self.state not in ('IDLE', 'DONE', 'FAILED'):
            return False, f'busy ({self.state})'
        self.set_state('IDLE')
        return self.make_plan()

    # ------------------------------------------------------------------ commands
    def cmd_start(self):
        if self.state == 'PAUSED':
            self.set_state('RUNNING')
            self.dispatch()
            return True, 'resumed'
        if self.state in ('RUNNING', 'AVOIDING'):
            return False, 'already running'
        if not self.ready:
            return False, 'localization not ready'
        if self.region is None and self.get_parameter('require_region').value:
            return False, 'press ✔ 规划区域 first (drag the box in RViz to set the area)'
        if self.plan is None or self.state in ('DONE', 'FAILED') or (
                self.pose and np.hypot(self.pose[0] - self.plan_robot[0], self.pose[1] - self.plan_robot[1])
                > self.get_parameter('replan_on_start_dist').value):
            ok, msg = self.make_plan()
            if not ok:
                return False, msg
        self.idx, self.retries, self.avoid_queue = 0, 0, []
        self.set_state('RUNNING')
        self.dispatch()
        return True, 'started'

    def cmd_pause(self):
        if self.state not in ('RUNNING', 'AVOIDING'):
            return False, 'not running'
        self.cancel()
        self.avoid_queue = []
        self.set_state('PAUSED')
        return True, 'paused'

    def cmd_stop(self):
        self.cancel()
        self.avoid_queue, self.idx = [], 0
        self.set_state('IDLE')
        self.avoid_pub.publish(Path(header=self.header()))
        return True, 'stopped'

    def cancel(self):
        if self.track is not None:
            self.track = None
            self.cmd_pub.publish(Twist())
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None

    def set_state(self, s):
        if getattr(self, '_last_state', None) == s:
            return
        if True:
            self.get_logger().info(f'coverage: {s}' + (f' step {self.idx}/{len(self.plan.steps)}' if self.plan else ''))
        self._last_state = s
        self.state = s
        self.state_pub.publish(String(data=s))
        self.active_pub.publish(Bool(data=s in ('RUNNING', 'AVOIDING')))
        self.update_ui()
        self.viz_dirty = True

    # ------------------------------------------------------------------ execution
    def current(self):
        if self.avoid_queue:
            return self.avoid_queue[0]
        return self.plan.steps[self.idx] if self.plan and self.idx < len(self.plan.steps) else None

    def advance(self):
        if self.avoid_queue:
            self.avoid_queue.pop(0)
            if not self.avoid_queue:
                self.set_state('RUNNING')
                self.avoid_pub.publish(Path(header=self.header()))
        else:
            self.idx += 1
        self.retries = 0
        if self.current() is not None and self.current().kind != 'turn':
            self.skips = 0
        self.viz_dirty = True
        self.dispatch()

    def dispatch(self):
        if self.state not in ('RUNNING', 'AVOIDING'):
            return
        step = self.current()
        if step is None:
            self.set_state('DONE')
            self.get_logger().info('coverage finished')
            return
        if step.kind == 'turn':
            delta = wrap(step.heading - self.pose[2]) if self.pose else 0.0
            if abs(delta) < self.get_parameter('turn_skip_angle').value:
                self.advance()
                return
        if step.kind == 'transit' and self.get_parameter('transit_mode').value == 'nav2' \
                and not getattr(step, 'avoid', False):
            goal = NavigateToPose.Goal()
            goal.pose = PoseStamped(header=self.header())
            p_end = step.points[-1]
            goal.pose.pose.position.x, goal.pose.pose.position.y = float(p_end[0]), float(p_end[1])
            h = self.next_heading(step)
            goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(h / 2), math.cos(h / 2)
            self.send(self.navigate, goal, step)
            return
        line_ok = self.get_parameter('tracker').value == 'line'
        if line_ok and (step.kind == 'turn' or (len(step.points) == 2 and not getattr(step, 'avoid', False))):
            self.track = dict(step=step, t_prog=time.monotonic(), best=-1e9, v=0.0, w=0.0)
            return
        if step.kind == 'turn':
            goal = Spin.Goal()
            goal.target_yaw = float(delta)
            goal.time_allowance = Duration(sec=30)
            self.send(self.spin, goal, step)
            return
        pts = step.points
        if step.kind in ('sweep', 'lateral') and self.pose is not None and not self.avoid_queue:
            pts = self.trim_to_robot(pts)            # 暂停/绕障后从机器人投影点续扫
        checker = self.get_parameter('sweep_goal_checker' if step.kind in ('sweep', 'lateral')
                                     else 'transit_goal_checker').value
        goal = FollowPath.Goal()
        goal.path = self.to_path(pts, step.heading if (step.kind != 'transit' or len(pts) == 2) else None)
        goal.controller_id = self.get_parameter('controller_id').value
        goal.goal_checker_id = checker
        self.send(self.follow, goal, step)

    def next_heading(self, step):
        # 转移终点朝向 = 下一条清扫行的方向（到达后少转一次）
        seq = self.avoid_queue[1:] if self.avoid_queue else self.plan.steps[self.idx + 1:]
        for s in seq:
            if s.kind in ('sweep', 'lateral'):
                return s.heading
            if s.kind == 'transit':
                break
        return step.heading

    def send(self, client, goal, step):
        if not client.wait_for_server(timeout_sec=1.0):
            self.get_logger().warn(f'{client._action_name} not available, retry')
            self.later(1.0, self.dispatch)
            return
        fut = client.send_goal_async(goal)
        fut.add_done_callback(lambda f: self.on_goal(f, step))

    def later(self, sec, fn):
        holder = {}

        def run():
            self.destroy_timer(holder['t'])
            fn()
        holder['t'] = self.create_timer(sec, run)

    def on_goal(self, fut, step):
        gh = fut.result()
        if not gh.accepted:
            self.on_fail(step, 'goal rejected')
            return
        self.goal_handle = gh
        gh.get_result_async().add_done_callback(lambda f: self.on_result(f, step, gh))

    def on_result(self, fut, step, gh):
        if gh is not self.goal_handle:
            return                                   # 已取消/被替换
        self.goal_handle = None
        status = fut.result().status
        if self.state not in ('RUNNING', 'AVOIDING'):
            return
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.advance()
        else:
            self.on_fail(step, f'status {status}')

    def on_fail(self, step, why):
        self.get_logger().warn(f'{step.kind} step failed ({why})')
        self.retries += 1
        self.skips = getattr(self, 'skips', 0)
        if self.retries > self.get_parameter('avoid_retries').value:
            self.skips += 1
            if self.skips >= self.get_parameter('max_consecutive_skips').value:
                self.get_logger().error('too many consecutive failed steps, stopping (check clearance / localization)')
                self.cancel()
                self.avoid_queue = []
                self.set_state('FAILED')
                return
            self.get_logger().warn('giving up on this step, skipping')
            if self.avoid_queue:
                self.avoid_queue = []
                self.set_state('RUNNING')
            self.advance()
            return
        if step.kind in ('sweep', 'lateral', 'transit') and not self.avoid_queue:
            self.start_avoidance(step)
        else:
            self.later(1.0, self.dispatch)

    # ------------------------------------------------------------------ line tracker
    def track_loop(self):
        """分阶段控制：直线 = 加速/巡航/减速（距离-速度曲线平滑到 0）→ 停稳；
        转弯 = 梯形角速度 → 停稳。停稳（实测速度≈0 且保持 settle_time）后才进入下一段，杜绝行末过冲。"""
        tr = self.track
        if tr is None:
            return
        if self.state not in ('RUNNING', 'AVOIDING'):
            self.track = None
            self.cmd_pub.publish(Twist())
            return
        g = lambda k: self.get_parameter('track.' + k).value  # noqa: E731
        now = time.monotonic()
        if self.pose is None or self.pose_time is None or now - self.pose_time > g('pose_timeout'):
            tr['v'] = tr['w'] = 0.0
            self.cmd_pub.publish(Twist())
            return
        x, y, yaw = self.pose
        step = tr['step']
        dt = 0.05
        cmd = Twist()

        # ---- 停稳阶段 ----
        if tr.get('phase') == 'settle':
            self.cmd_pub.publish(Twist())
            still = abs(self.meas_v) < g('stop_v') and abs(self.meas_w) < g('stop_w')
            if still:
                tr['still'] = tr.get('still') or now
                if now - tr['still'] >= g('settle_time'):
                    return self.track_done()
            else:
                tr['still'] = None
            if now - tr['t_settle'] > 2.0:            # 无轮速反馈时最多等 2 s
                return self.track_done()
            return

        if step.kind == 'turn':
            err = wrap(step.heading - yaw)
            if abs(err) < g('turn_tolerance'):
                return self.enter_settle(tr, now)
            # 角速度曲线：w = sqrt(2·α·|err|)，限幅 → 到位前平滑减到 min_turn_speed
            w_ref = min(g('max_turn_w'), self.wmax, math.sqrt(2.0 * g('ang_decel') * abs(err)))
            w_ref = max(w_ref, g('min_turn_speed'))
            cmd.angular.z = self.rate_limit(math.copysign(w_ref, err), tr, 'w', g('ang_accel'), dt)
            prog = -abs(err)
        else:
            a, b = np.asarray(step.points[0], float), np.asarray(step.points[-1], float)
            L = float(np.linalg.norm(b - a))
            d = (b - a) / max(L, 1e-6)
            rel = np.array([x, y]) - a
            s = float(rel @ d)
            e = float(d[0] * rel[1] - d[1] * rel[0])           # 横向误差，左正
            remaining = L - s
            if remaining < g('goal_tolerance'):                # 到点或已越过：不倒车，直接停稳
                return self.enter_settle(tr, now)
            eh = wrap(step.heading - yaw)
            if abs(eh) > g('realign_angle') and remaining > 0.2:
                tr['v'] = 0.0
                w_ref = min(g('max_turn_w'), math.sqrt(2.0 * g('ang_decel') * abs(eh)))
                cmd.angular.z = self.rate_limit(math.copysign(max(w_ref, g('min_turn_speed')), eh),
                                                tr, 'w', g('ang_accel'), dt)
            else:
                # 速度曲线：v = min(vmax, sqrt(2·decel·剩余距离))，末段 creep_dist 内线性降到 0
                v_ref = min(self.vmax, math.sqrt(2.0 * g('decel') * remaining))
                if remaining < g('creep_dist'):
                    v_ref = min(v_ref, g('creep_speed') * remaining / g('creep_dist'))
                v_ref = max(v_ref, g('min_speed') if remaining > g('goal_tolerance') * 2 else 0.0)
                v = self.rate_limit(v_ref, tr, 'v', g('accel') if v_ref > tr.get('v', 0.0) else g('decel') * 1.5, dt)
                # 横向：前视点追踪；末段冻结纠偏，避免停车前甩头
                ld = max(g('lookahead_min'), g('lookahead_time') * abs(v))
                alpha = eh + math.atan2(-e, ld)
                w = 2.0 * max(v, 0.05) * math.sin(alpha) / ld
                if remaining < g('creep_dist'):
                    w *= remaining / g('creep_dist')
                w = max(-g('max_w_straight'), min(g('max_w_straight'), w))
                cmd.linear.x = v
                cmd.angular.z = self.rate_limit(w, tr, 'w', g('ang_accel'), dt)
            prog = s
        if prog > tr['best'] + (0.02 if step.kind == 'turn' else 0.03):
            tr['best'], tr['t_prog'] = prog, now
        elif now - tr['t_prog'] > g('stall_time'):
            self.track = None
            self.cmd_pub.publish(Twist())
            self.on_fail(step, 'blocked (no progress)')
            return
        self.cmd_pub.publish(cmd)

    def enter_settle(self, tr, now):
        tr['phase'] = 'settle'
        tr['t_settle'] = now
        tr['still'] = None
        tr['v'] = tr['w'] = 0.0
        self.cmd_pub.publish(Twist())

    @staticmethod
    def rate_limit(target, tr, key, acc, dt):
        cur = tr.get(key, 0.0)
        step = acc * dt
        cur = cur + max(-step, min(step, target - cur))
        tr[key] = cur
        return cur

    def track_done(self):
        self.track = None
        self.cmd_pub.publish(Twist())
        self.advance()

    # ------------------------------------------------------------------ avoidance
    def start_avoidance(self, step):
        rejoin = self.rejoin_point(step.points) if step.kind != 'transit' else step.points[-1]
        if rejoin is None:
            self.get_logger().warn('no free rejoin point on this row, skipping rest of row')
            self.advance()
            return
        goal = ComputePathToPose.Goal()
        goal.goal = PoseStamped(header=self.header())
        goal.goal.pose.position.x, goal.goal.pose.position.y = float(rejoin[0]), float(rejoin[1])
        q = step.heading
        goal.goal.pose.orientation.z, goal.goal.pose.orientation.w = math.sin(q / 2), math.cos(q / 2)
        goal.use_start = False
        goal.planner_id = 'GridBased'
        if not self.compute.wait_for_server(timeout_sec=1.0):
            self.later(1.0, self.dispatch)
            return
        self.set_state('AVOIDING')

        def on_path(f):
            gh = f.result()
            if not gh.accepted:
                self.on_fail(step, 'planner rejected')
                return
            gh.get_result_async().add_done_callback(lambda r: self.on_avoid_path(r, step, rejoin))
        self.compute.send_goal_async(goal).add_done_callback(on_path)

    def on_avoid_path(self, fut, step, rejoin):
        res = fut.result()
        if res.status != GoalStatus.STATUS_SUCCEEDED or not res.result.path.poses:
            self.set_state('RUNNING')
            self.on_fail(step, 'no avoidance path')
            return
        path = res.result.path
        self.avoid_pub.publish(path)                 # RViz：预期绕障路线
        pts = np.array([[p.pose.position.x, p.pose.position.y] for p in path.poses])
        av = Step('transit', pts, step.heading)
        av.avoid = True                                # 绕障路线：交给 Nav2 FollowPath（平滑）
        self.avoid_queue = [av]
        if step.kind != 'transit':
            rest = np.array([rejoin, step.points[-1]])
            if np.linalg.norm(rest[1] - rest[0]) > 0.05:
                self.avoid_queue.append(Step('turn', rest[:1], step.heading))
                self.avoid_queue.append(Step(step.kind, rest, step.heading))
        self.idx += 1                                # 原步骤由 avoid_queue 接管
        self.retries = 0
        self.viz_dirty = True
        self.dispatch()

    def rejoin_point(self, pts):
        """沿当前行（机器人投影点之后）找第一个代价地图空闲、且离障碍区之后至少 avoid_lookahead 的点。"""
        a, b = np.asarray(pts[0], float), np.asarray(pts[-1], float)
        L = np.linalg.norm(b - a)
        if L < 1e-3 or self.costmap is None:
            return None
        d = (b - a) / L
        s0 = float(np.clip(np.dot(np.array(self.pose[:2]) - a, d), 0, L)) if self.pose else 0.0
        cm = self.costmap
        info = cm.info
        data = np.asarray(cm.data, np.int16).reshape(info.height, info.width)
        blocked_seen = False
        clear_run = 0.0
        step = 0.05
        for s in np.arange(s0 + 0.3, L + 1e-6, step):
            p = a + d * s
            ix = int((p[0] - info.origin.position.x) / info.resolution)
            iy = int((p[1] - info.origin.position.y) / info.resolution)
            c = data[iy, ix] if 0 <= ix < info.width and 0 <= iy < info.height else 100
            if c >= 50 or c < 0:
                blocked_seen, clear_run = True, 0.0
            elif blocked_seen:
                clear_run += step
                if clear_run >= self.get_parameter('avoid_lookahead').value:
                    return p
        return b if not blocked_seen else None

    # ------------------------------------------------------------------ geometry
    def header(self):
        return Header(frame_id='map', stamp=self.get_clock().now().to_msg())

    def densify(self, pts):
        step = self.get_parameter('path_step').value
        out = [pts[0]]
        for a, b in zip(pts[:-1], pts[1:]):
            n = max(1, int(np.ceil(np.linalg.norm(b - a) / step)))
            for k in range(1, n + 1):
                out.append(a + (b - a) * k / n)
        return np.array(out)

    def to_path(self, pts, fixed_heading=None):
        pts = self.densify(np.asarray(pts, float))
        path = Path(header=self.header())
        for k, p in enumerate(pts):
            if fixed_heading is not None:
                h = fixed_heading
            else:
                q = pts[min(k + 1, len(pts) - 1)] - pts[max(k - 1, 0)]
                h = math.atan2(q[1], q[0])
            ps = PoseStamped(header=path.header)
            ps.pose.position.x, ps.pose.position.y = float(p[0]), float(p[1])
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(h / 2), math.cos(h / 2)
            path.poses.append(ps)
        return path

    def trim_to_robot(self, pts):
        a, b = np.asarray(pts[0], float), np.asarray(pts[-1], float)
        L = np.linalg.norm(b - a)
        if L < 1e-3:
            return pts
        d = (b - a) / L
        s = float(np.dot(np.array(self.pose[:2]) - a, d))
        if s <= 0.05 or s >= L:
            return pts
        return np.array([a + d * s, b])

    # ------------------------------------------------------------------ visualization
    def publish_path(self):
        if self.plan is None:
            self.path_pub.publish(Path(header=self.header()))
            return
        pts = [s.points for s in self.plan.steps if s.kind != 'turn']
        self.path_pub.publish(self.to_path(np.vstack(pts)) if pts else Path(header=self.header()))

    def line_marker(self, mid, ns, segs, color, width, dashed=False):
        m = Marker(header=self.header(), ns=ns, id=mid, type=Marker.LINE_LIST, action=Marker.ADD)
        m.scale.x = width
        m.color = rgba(color)
        m.pose.orientation.w = 1.0
        for pts in segs:
            pts = self.densify(pts) if dashed else pts
            stride = 2 if dashed else 1
            rng = range(0, len(pts) - 1, stride)
            for k in rng:
                m.points.append(Point(x=float(pts[k][0]), y=float(pts[k][1]), z=0.02))
                m.points.append(Point(x=float(pts[k + 1][0]), y=float(pts[k + 1][1]), z=0.02))
        return m

    def region_markers(self, ma):
        if self.box is None:
            return
        x0, y0, x1, y1 = self.box
        line = Marker(header=self.header(), ns='region', id=40, type=Marker.LINE_STRIP, action=Marker.ADD)
        line.scale.x = 0.06
        confirmed = self.region is not None
        line.color = rgba((0.0, 0.9, 1.0, 1.0) if confirmed else (1.0, 1.0, 1.0, 0.8))
        line.pose.orientation.w = 1.0
        line.points = [Point(x=float(x), y=float(y), z=0.04) for x, y in
                       ((x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0))]
        ma.markers.append(line)
        txt = Marker(header=self.header(), ns='region', id=41, type=Marker.TEXT_VIEW_FACING, action=Marker.ADD)
        txt.pose.position.x, txt.pose.position.y, txt.pose.position.z = float(x0), float(y1) + 0.35, 0.3
        txt.pose.orientation.w = 1.0
        txt.scale.z = 0.28
        txt.color = rgba((1, 1, 1, 1))
        txt.text = (f'{x1 - x0:.1f} x {y1 - y0:.1f} m  ' + ('已规划' if confirmed else '拖动角点/中心调整，点 ✔ 规划区域'))
        ma.markers.append(txt)

    def publish_markers(self):
        ma = MarkerArray()
        ma.markers.append(Marker(header=self.header(), action=Marker.DELETEALL))
        self.region_markers(ma)
        if self.plan is None:
            self.marker_pub.publish(ma)
            return
        steps = self.plan.steps
        done = self.idx if self.state not in ('IDLE',) else 0
        by = {'sweep': [], 'lateral': [], 'transit': [], 'done': []}
        turns = []
        for k, s in enumerate(steps):
            if s.kind == 'turn':
                if k >= done:
                    turns.append(s)
                continue
            by['done' if k < done else s.kind].append(s.points)
        ma.markers.append(self.line_marker(1, 'sweep', by['sweep'], COLORS['sweep'], 0.04))
        ma.markers.append(self.line_marker(2, 'lateral_turn', by['lateral'], COLORS['lateral'], 0.05))
        ma.markers.append(self.line_marker(3, 'transit_avoid', by['transit'], COLORS['transit'], 0.03, dashed=True))
        ma.markers.append(self.line_marker(4, 'done', by['done'], COLORS['done'], 0.06))
        tp = Marker(header=self.header(), ns='right_angle_turns', id=5, type=Marker.SPHERE_LIST, action=Marker.ADD)
        tp.scale.x = tp.scale.y = tp.scale.z = 0.09
        tp.color = rgba((1.0, 0.85, 0.0, 0.9))
        tp.pose.orientation.w = 1.0
        tp.points = [Point(x=float(s.points[0][0]), y=float(s.points[0][1]), z=0.03) for s in turns]
        ma.markers.append(tp)
        for mid, (xy, col, shape, label) in enumerate([
                (self.plan.start_corner, (0.1, 0.9, 0.2, 1.0), Marker.SPHERE, 'START'),
                (self.plan.end_corner, (0.95, 0.1, 0.1, 1.0), Marker.CUBE, 'END')], start=10):
            m = Marker(header=self.header(), ns='endpoints', id=mid, type=shape, action=Marker.ADD)
            m.pose.position.x, m.pose.position.y, m.pose.position.z = float(xy[0]), float(xy[1]), 0.15
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 0.3
            m.color = rgba(col)
            ma.markers.append(m)
            t = Marker(header=self.header(), ns='endpoints', id=mid + 10, type=Marker.TEXT_VIEW_FACING,
                       action=Marker.ADD, text=label)
            t.pose.position.x, t.pose.position.y, t.pose.position.z = float(xy[0]), float(xy[1]), 0.6
            t.pose.orientation.w = 1.0
            t.scale.z = 0.35
            t.color = rgba(col)
            ma.markers.append(t)
        st = self.plan.stats
        info = Marker(header=self.header(), ns='info', id=30, type=Marker.TEXT_VIEW_FACING, action=Marker.ADD)
        info.text = (f"{self.state}  step {min(self.idx, len(steps))}/{len(steps)}\n"
                     f"rows {st['rows']}  spacing<={st['max_spacing']}m  angle {st['angle_deg']}deg\n"
                     f"sweep {st['sweep_length']}m  transit {st['transit_length']}m")
        x0, y0 = self.ui_anchor()
        info.pose.position.x, info.pose.position.y, info.pose.position.z = x0 + 3.2, y0, 0.5
        info.pose.orientation.w = 1.0
        info.scale.z = 0.3
        info.color = rgba((1, 1, 1, 1))
        ma.markers.append(info)
        self.marker_pub.publish(ma)

    def ui_anchor(self):
        if self.map is None:
            return 0.0, 0.0
        i = self.map.info
        return i.origin.position.x + 1.0, i.origin.position.y + i.height * i.resolution + 0.8

    def update_ui(self):
        # 3D 视图里不放按钮：只保留可拖拽的区域框；开始/暂停/停止/规划通过命令行（/coverage/* 服务或话题）
        if hasattr(self, 'ui'):
            self.draw_box()

    def button(self, name, text, col, x, y):
        im = InteractiveMarker(header=self.header(), name=name, description='', scale=1.0)
        im.pose.position.x, im.pose.position.y, im.pose.position.z = float(x), float(y), 0.1
        im.pose.orientation.w = 1.0
        box = Marker(type=Marker.CUBE)
        box.scale.x, box.scale.y, box.scale.z = 1.4, 0.6, 0.1
        box.color = rgba((*col, 0.9))
        txt = Marker(type=Marker.TEXT_VIEW_FACING, text=text)
        txt.pose.position.z = 0.35
        txt.scale.z = 0.25
        txt.color = rgba((1, 1, 1, 1))
        ctrl = InteractiveMarkerControl(interaction_mode=InteractiveMarkerControl.BUTTON, always_visible=True)
        ctrl.markers = [box, txt]
        im.controls.append(ctrl)
        return im

    def on_button(self, fb):
        if fb.event_type != fb.BUTTON_CLICK:
            return
        if fb.marker_name == 'start_pause':
            ok, msg = self.cmd_pause() if self.state in ('RUNNING', 'AVOIDING') else self.cmd_start()
        elif fb.marker_name == 'stop':
            ok, msg = self.cmd_stop()
        elif fb.marker_name == 'confirm':
            ok, msg = self.cmd_confirm_region()
        else:
            ok, msg = self.cmd_cycle_start()
        # rclpy 不允许同一调用点用不同日志级别，分开写
        if ok:
            self.get_logger().info(f'{fb.marker_name}: {msg}')
        else:
            self.get_logger().warning(f'{fb.marker_name}: {msg}')

    # ------------------------------------------------------------------ loop
    def tick(self):
        if self.box is None and self.map is not None and self.pose is not None:
            self.init_box()
        if self.dirty_params and self.state in ('IDLE', 'DONE', 'FAILED'):
            self.dirty_params = False
            self._plan_failed = False
            if self.plan is not None or self.region is not None:   # 参数变化只重算已有区域
                self.make_plan()
        # 只在“已选区域”（或明确关闭 require_region）时自动规划；未选点时不产生任何路线
        if (self.plan is None and self.state == 'IDLE' and self.map is not None and self.pose is not None
                and self.ready and not getattr(self, '_plan_failed', False)
                and not self.get_parameter('require_region').value):
            ok, _ = self.make_plan()
            self._plan_failed = not ok
            self.update_ui()
        if self.viz_dirty:
            self.viz_dirty = False
            self.publish_markers()


def main():
    rclpy.init()
    node = CoverageNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
