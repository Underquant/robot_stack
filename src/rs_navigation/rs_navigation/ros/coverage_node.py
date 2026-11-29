"""洗地全覆盖节点：只做“接线”，算法都在纯 Python 模块里。

  coverage/boustrophedon.py   弓字形规划
  coverage/runner.py          任务状态机（步骤 → 动作，失败重试 / 绕障 / 跳过）
  control/segment_controller  上层 S 型/梯形轨迹 + 摩擦前馈；下层 位置环 P/过阻尼 + 速度环 PI（防饱和）
  fusion.py                   控制位姿 = 全局位姿 ⊕ 轮速增量
  geometry.py                 代价地图视线检查、路径拉直、回归点
  ros/region_box.py           RViz 可拖拽矩形框
  ros/viz.py                  RViz 显示

命令（std_srvs/Trigger）：/coverage/confirm_region /start /pause /stop /next_start_corner /clear_region
话题：/coverage/start|pause|stop (Empty)；/coverage/state (String, latched)；/coverage/active (Bool, latched)
"""
import json
import math
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from sensor_msgs.msg import Imu
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import OccupancyGrid, Path
from rcl_interfaces.msg import SetParametersResult
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Empty, Header, String
from std_srvs.srv import Trigger
from visualization_msgs.msg import MarkerArray

from ..control import BLOCKED, DONE, LateralParams, MotionParams, SegmentController
from ..coverage import CoveragePlanner, CoverageRunner, Params
from ..fusion import PoseFusion
from ..geometry import GridView, find_rejoin, simplify_path
from .region_box import RegionBox
from .viz import path_msg, plan_markers

IDLE, PLANNED, RUNNING, PAUSED, DONE_S, FAILED = 'IDLE', 'PLANNED', 'RUNNING', 'PAUSED', 'DONE', 'FAILED'


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def stamp_sec(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


PLAN_KEYS = list(Params.__dataclass_fields__)
# lateral 字段是嵌套的 LateralParams dataclass，不能直接当 ROS 参数声明（无对应基础类型），
# 单独用 LATERAL_KEYS 展开成 motion.lateral.* 参数，MOTION_KEYS 排除这一项。
MOTION_KEYS = [k for k in MotionParams.__dataclass_fields__ if k != 'lateral']
LATERAL_KEYS = list(LateralParams.__dataclass_fields__)


class CoverageNode(Node):
    def __init__(self):
        super().__init__('coverage')
        for k, f in Params.__dataclass_fields__.items():
            v = f.default
            self.declare_parameter('plan.' + k, list(v) if isinstance(v, tuple) else v)
        for k in MOTION_KEYS:
            f = MotionParams.__dataclass_fields__[k]
            self.declare_parameter('motion.' + k, f.default)
        for k, f in LateralParams.__dataclass_fields__.items():
            self.declare_parameter('motion.lateral.' + k, f.default)
        for k, v in dict(rate=50.0, cmd_topic='cmd_vel_out', imu_topic='/livox/imu',
                         pose_timeout=0.3, imu_timeout=0.3, box_size=6.0, require_region=True,
                         costmap_topic='global_costmap/costmap', lethal_cost=90, rejoin_clear=0.8,
                         path_min_segment=0.3, max_retries=2, max_skips=3, planner_id='GridBased',
                         preview_path='/tmp/coverage_preview.png',
                         # 2026-11-29 修复"只旋转不前进"：新 /global_pose 到达时融合进累积 yaw 的
                         # 权重，不再是 1.0（直接覆盖）。见 fusion.py add_global() 的说明。
                         fusion_global_weight=0.15).items():
            self.declare_parameter(k, v)
        self.add_on_set_parameters_callback(self._on_params)
        g = self._g
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)

        self.speed = None                     # 必须在 _motion_params() 之前初始化
        self.fusion = PoseFusion(global_weight=self.get_parameter('fusion_global_weight').value)
        self.ctrl = SegmentController(self._motion_params())
        self.map = self.costmap = None
        self.plan = self.runner = None
        self.region = None
        self.state = None
        self.ready = False
        self.pose_wall = None
        self.imu_wall = None
        self.active_seg = None
        self.viz_dirty = True
        self.plan_pending = False

        self.create_subscription(OccupancyGrid, 'map', self._on_map, latched)
        self.create_subscription(OccupancyGrid, g('costmap_topic'), lambda m: setattr(self, 'costmap', m), 1)
        self.create_subscription(PoseStamped, 'global_pose', self._on_global, 10)
        # 2026-11-29：不再用 /wheel/odom 做高频位姿外推（电机控制协议优先保证 cmd_vel
        # 执行，轮速反馈这条支路让不出更多串口带宽）；改用 IMU 角速度高频积分航向。
        self.create_subscription(Imu, g('imu_topic'), self._on_imu, 50)
        self.create_subscription(Bool, 'localization/ready', lambda m: setattr(self, 'ready', m.data), latched)
        self.create_subscription(String, 'speed/current', self._on_speed, latched)
        for name, fn in (('start', self.cmd_start), ('pause', self.cmd_pause), ('stop', self.cmd_stop)):
            self.create_subscription(Empty, f'coverage/{name}', lambda _m, fn=fn: self._log(*fn()), 1)
        for name, fn in (('confirm_region', self.cmd_plan), ('start', self.cmd_start), ('pause', self.cmd_pause),
                         ('stop', self.cmd_stop), ('next_start_corner', self.cmd_corner),
                         ('clear_region', self.cmd_clear),
                         # 2026-11-29：跨机无法在 RViz 里拖框时的替代方案——以当前 /global_pose
                         # 为起点角、按 box_size 画一个正方形区域，直接规划，并把预览图渲染到
                         # 磁盘文件（不启动，等人工看图后再单独 cov start）。
                         ('plan_from_pose', self.cmd_plan_from_pose)):
            self.create_service(Trigger, f'coverage/{name}', self._srv(fn))
        self.cmd_pub = self.create_publisher(Twist, g('cmd_topic'), 10)
        self.path_pub = self.create_publisher(Path, 'coverage/path', latched)
        self.marker_pub = self.create_publisher(MarkerArray, 'coverage/markers', latched)
        self.state_pub = self.create_publisher(String, 'coverage/state', latched)
        self.active_pub = self.create_publisher(Bool, 'coverage/active', latched)
        self.planner = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.box = RegionBox(self, self._header, self._on_box)

        self._set_state(IDLE)
        self.path_pub.publish(Path(header=self._header()))
        self.create_timer(1.0 / g('rate'), self._control_tick)
        self.create_timer(0.5, self._slow_tick)
        self.get_logger().info('coverage ready: drag the box in RViz, then `cov plan`, `cov start`')

    # ================================================================== helpers
    def _g(self, k):
        return self.get_parameter(k).value

    def _header(self):
        return Header(frame_id='map', stamp=self.get_clock().now().to_msg())

    def _log(self, ok, msg):
        if ok:
            self.get_logger().info(msg)
        else:
            self.get_logger().warning(msg)

    def _srv(self, fn):
        def cb(_req, res):
            res.success, res.message = fn()
            self._log(res.success, res.message)
            return res
        return cb

    def _plan_params(self):
        kw = {k: self._g('plan.' + k) for k in PLAN_KEYS}
        kw['footprint'] = tuple(float(v) for v in kw['footprint'])
        kw['sweep_angle'] = float(kw['sweep_angle'])
        return Params(**kw)

    def _motion_params(self):
        lat = LateralParams(**{k: self._g('motion.lateral.' + k) for k in LATERAL_KEYS})
        mp = MotionParams(**{k: self._g('motion.' + k) for k in MOTION_KEYS}, lateral=lat)
        if self.speed:                                            # 调速模块（/speed/current）覆盖恒定速度
            mp.v_cmd, mp.w_cmd = self.speed
            lat.v_ref = abs(mp.v_cmd) or lat.v_ref
        return mp

    def _on_params(self, params):
        if any(p.name.startswith('motion.') for p in params):
            self.get_logger().info('motion params changed: applied from next segment')
        return SetParametersResult(successful=True)

    def _set_state(self, s):
        if s == self.state:
            return
        self.state = s
        self.state_pub.publish(String(data=s))
        self.active_pub.publish(Bool(data=s == RUNNING))
        self.box.locked = s == RUNNING
        self.get_logger().info(f'coverage: {s}')
        self.viz_dirty = True

    def _pose(self):
        p = self.fusion.pose()
        if p is None or self.pose_wall is None or time.monotonic() - self.pose_wall > self._g('pose_timeout'):
            return None
        return p[:3]

    # ================================================================== inputs
    def _on_map(self, m):
        self.map = m

    def _on_global(self, m):
        self.fusion.add_global(stamp_sec(m.header), m.pose.position.x, m.pose.position.y, yaw_of(m.pose.orientation))
        self.pose_wall = time.monotonic()

    def _on_imu(self, m):
        self.fusion.add_imu(stamp_sec(m.header), m.angular_velocity.z)
        self.imu_wall = time.monotonic()

    def _on_speed(self, m):
        try:
            d = json.loads(m.data)
            self.speed = (float(d['linear']), float(d['angular']))
        except (ValueError, KeyError):
            pass

    def _on_box(self, final):
        if final and self.state in (PLANNED, DONE_S, FAILED):
            self.plan = self.runner = self.region = None
            self.path_pub.publish(Path(header=self._header()))
            self._set_state(IDLE)
        self.viz_dirty = True

    # ================================================================== commands
    def cmd_plan(self):
        if self.state in (RUNNING, PAUSED):
            return False, f'busy ({self.state}), stop first'
        if self.map is None or self._pose() is None:
            return False, 'waiting for /map and /global_pose'
        if self.box.box is None:
            return False, 'no region box yet'
        x0, y0, x1, y1 = self.box.box
        if x1 - x0 < 0.5 or y1 - y0 < 0.5:
            return False, 'region too small (< 0.5 m)'
        robot = self._pose()[:2]
        start = RegionBox.corners(self.box.box)[self.box.start_index(robot)]
        m = self.map
        t0 = time.time()
        try:
            plan = CoveragePlanner(self._plan_params()).plan(
                m.data, m.info.width, m.info.height, m.info.resolution,
                (m.info.origin.position.x, m.info.origin.position.y), robot,
                region=tuple(self.box.box), start_xy=start)
        except Exception as e:  # noqa: BLE001
            return False, f'planning failed: {e}'
        self.plan, self.region, self.runner = plan, tuple(self.box.box), None
        pts = [s.points for s in plan.steps if s.kind != 'turn']
        self.path_pub.publish(path_msg(self._header(), np.vstack(pts)) if pts else Path(header=self._header()))
        self._set_state(PLANNED)
        self._render_preview()
        return True, f'planned in {time.time() - t0:.2f}s: {plan.stats}'

    def cmd_plan_from_pose(self):
        """跨机无法在 RViz 拖框时的替代方案：不依赖 RegionBox 交互，直接以当前
        /global_pose 为起点角，画一个边长 box_size 的正方形区域并规划。
        规划完只渲染预览图、停在 PLANNED，不自动 cov start——必须人工看图确认后
        再单独调用 start，行为和"RViz 拖框 → confirm_region"完全对齐，只是跳过
        了拖框这一步的交互。"""
        if self.state in (RUNNING, PAUSED):
            return False, f'busy ({self.state}), stop first'
        if self.map is None:
            return False, 'waiting for /map'
        pose = self._pose()
        if pose is None:
            return False, 'waiting for /global_pose'
        size = self._g('box_size')
        rx, ry = pose[0], pose[1]
        # 当前位置为"起点角"：框从机器人位置向 +x +y 方向展开（简单、可预测，不依赖朝向，
        # 避免车头歪一点就把框画到背后的意外）。要换方向用 cov corner 之后的 cmd_plan 走
        # 正常拖框流程，这个服务只覆盖"以当前位置为起点，边长 size"这一种最常用场景。
        box = [rx, ry, rx + size, ry + size]
        i = self.map.info
        bounds = (i.origin.position.x, i.origin.position.y,
                  i.origin.position.x + i.width * i.resolution, i.origin.position.y + i.height * i.resolution)
        box = [max(bounds[0], box[0]), max(bounds[1], box[1]), min(bounds[2], box[2]), min(bounds[3], box[3])]
        if box[2] - box[0] < 0.5 or box[3] - box[1] < 0.5:
            return False, f'区域超出地图边界或太小（地图范围 {bounds}，机器人位置 {(rx, ry)}）'
        self.box.box = box
        self.box.start_corner = 0           # corners(box)[0] == (x0, y0) == 机器人起点
        self.box.draw((rx, ry))
        self.viz_dirty = True
        return self.cmd_plan()

    def _render_preview(self):
        """把当前 self.plan 画到 PNG：栅格地图 + 清扫/横移/转移路径 + 起终点 + 机器人位置。
        文件名可用 preview_path 参数覆盖；失败（没装 matplotlib 等）只记警告，不影响规划本身。
        """
        if self.plan is None or self.map is None:
            return
        try:
            import matplotlib
            matplotlib.use('Agg')
            import matplotlib.pyplot as plt
        except Exception as e:  # noqa: BLE001
            self.get_logger().warning(f'预览图渲染跳过（matplotlib 不可用）: {e!r}')
            return
        m = self.map
        occ = np.asarray(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
        img = np.where(occ < 0, 205, np.where(occ >= 50, 0, 254)).astype(np.uint8)   # 未知灰/占用黑/空闲白
        ox, oy, res = m.info.origin.position.x, m.info.origin.position.y, m.info.resolution
        extent = (ox, ox + m.info.width * res, oy, oy + m.info.height * res)
        fig, ax = plt.subplots(figsize=(8, 8 * m.info.height / max(1, m.info.width)))
        ax.imshow(img, cmap='gray', vmin=0, vmax=254, extent=extent, origin='lower')
        style = {'sweep': ('#1f77b4', '-', 1.5), 'lateral': ('#d62728', '-', 2.0), 'transit': ('#ff7f0e', '--', 1.2)}
        for st in self.plan.steps:
            if st.kind in style and len(st.points):
                c, ls, lw = style[st.kind]
                ax.plot(st.points[:, 0], st.points[:, 1], color=c, ls=ls, lw=lw)
        if self.region is not None:
            x0, y0, x1, y1 = self.region
            ax.plot([x0, x1, x1, x0, x0], [y0, y0, y1, y1, y0], color='lime', ls=':', lw=1.2, label='region')
        ax.plot(*self.plan.start_corner, 'o', color='lime', ms=10, label='start')
        ax.plot(*self.plan.end_corner, 's', color='red', ms=10, label='end')
        pose = self._pose()
        if pose is not None:
            ax.plot(pose[0], pose[1], '^', color='black', ms=10, label='robot')
        ax.legend(loc='upper right', fontsize=8)
        ax.set_title(f'coverage plan: {self.plan.stats}', fontsize=8)
        out = self._g('preview_path')
        try:
            fig.savefig(out, dpi=110, bbox_inches='tight')
            self.get_logger().info(f'规划预览图已保存: {out}（确认无误后再 cov start）')
        finally:
            plt.close(fig)

    def cmd_corner(self):
        if self.state in (RUNNING, PAUSED) or self.box.box is None:
            return False, 'busy or no box'
        pose = self._pose()
        self.box.cycle_start(pose[:2] if pose else self.box.box[:2])
        if self.plan is not None:
            return self.cmd_plan()
        return True, 'start corner changed'

    def cmd_start(self):
        if self.state == PAUSED:
            self._set_state(RUNNING)
            return True, 'resumed'
        if self.state == RUNNING:
            return False, 'already running'
        if not self.ready:
            return False, 'localization not ready'
        if self.plan is None:
            return False, 'no plan: drag the box, then `cov plan`'
        self.runner = CoverageRunner(self.plan.steps, self._rejoin, self._g('max_retries'), self._g('max_skips'))
        self._set_state(RUNNING)
        return True, 'started'

    def cmd_pause(self):
        if self.state != RUNNING:
            return False, 'not running'
        self._abort_motion(requeue=True)
        self._set_state(PAUSED)
        return True, 'paused'

    def cmd_stop(self):
        self._abort_motion(requeue=False)
        self.runner = None
        self._set_state(PLANNED if self.plan is not None else IDLE)
        return True, 'stopped'

    def cmd_clear(self):
        if self.state in (RUNNING, PAUSED):
            return False, 'busy'
        self.plan = self.runner = self.region = None
        self.path_pub.publish(Path(header=self._header()))
        self._set_state(IDLE)
        return True, 'region cleared'

    def _abort_motion(self, requeue):
        if self.ctrl.kind is not None and requeue and self.runner is not None and self.runner.current is not None:
            self.runner.queue.insert(0, self.runner.current)      # 暂停：当前动作恢复后重做
            self.runner.current = None
        self.ctrl.stop()
        self.plan_pending = False
        self.active_seg = None
        self.cmd_pub.publish(Twist())

    # ================================================================== execution
    def _control_tick(self):
        if self.state != RUNNING or self.runner is None:
            return
        pose = self._pose()
        if pose is None:
            self.cmd_pub.publish(Twist())                        # 定位过期：原地等
            return
        if self.plan_pending:
            return
        if self.ctrl.kind is None:
            self._next_action(pose)
            return
        v_meas, w_meas = self.fusion.velocity
        meas_ok = self.imu_wall is not None and time.monotonic() - self.imu_wall < self._g('imu_timeout')
        v, w, st = self.ctrl.update(pose, v_meas, w_meas, 1.0 / self._g('rate'), meas_ok)
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = float(v), float(w)
        self.cmd_pub.publish(cmd)
        if st in (DONE, BLOCKED):
            self.ctrl.stop()
            self.active_seg = None
            self.runner.on_result(st == DONE)
            self.viz_dirty = True

    def _next_action(self, pose):
        act = self.runner.next_action(yaw_now=pose[2])
        if act is None:
            self._set_state(DONE_S if self.runner.status == 'DONE' else FAILED)
            for line in self.runner.log:
                self.get_logger().warning(line)
            self.cmd_pub.publish(Twist())
            return
        self.ctrl.p = self._motion_params()
        if act[0] == 'turn':
            self.ctrl.start_turn(pose[2], act[1])
        elif act[0] == 'line':
            a = np.array(pose[:2]) if act[3] == 'transit' else np.asarray(act[1], float)
            self.ctrl.start_line(a, act[2])
            self.active_seg = np.array([a, act[2]])
        else:
            self._request_path(act[1], act[2])
        self.viz_dirty = True

    def _request_path(self, goal_xy, heading):
        if not self.planner.wait_for_server(timeout_sec=0.5):
            self.runner.on_result(False)
            return
        goal = ComputePathToPose.Goal()
        goal.goal = PoseStamped(header=self._header())
        goal.goal.pose.position.x, goal.goal.pose.position.y = float(goal_xy[0]), float(goal_xy[1])
        goal.goal.pose.orientation.z, goal.goal.pose.orientation.w = math.sin(heading / 2), math.cos(heading / 2)
        goal.use_start = False
        goal.planner_id = self._g('planner_id')
        self.plan_pending = True
        self.planner.send_goal_async(goal).add_done_callback(self._on_plan_goal)

    def _on_plan_goal(self, fut):
        gh = fut.result()
        if not gh.accepted:
            self._on_path(None)
            return
        gh.get_result_async().add_done_callback(
            lambda f: self._on_path(f.result().result.path if f.result().status == GoalStatus.STATUS_SUCCEEDED else None))

    def _on_path(self, path):
        if not self.plan_pending:
            return                                               # 暂停/停止后迟到的结果
        self.plan_pending = False
        if path is None or not path.poses:
            self.get_logger().warning('global planner failed, retry')
            self.runner.on_result(False)
            return
        pts = np.array([[p.pose.position.x, p.pose.position.y] for p in path.poses])
        grid = GridView.from_msg(self.costmap, self._g('lethal_cost')) if self.costmap is not None else None
        pts = simplify_path(pts, grid, self._g('path_min_segment'))
        self.runner.on_result(True, path=pts)
        self.viz_dirty = True

    def _rejoin(self, a, b):
        if self.costmap is None:
            return None
        pose = self._pose()
        grid = GridView.from_msg(self.costmap, self._g('lethal_cost'))
        return find_rejoin(a, b, pose[:2] if pose else None, grid, self._g('rejoin_clear'))

    # ================================================================== slow tick
    def _slow_tick(self):
        if self.box.box is None and self.map is not None and self._pose() is not None:
            i = self.map.info
            bounds = (i.origin.position.x, i.origin.position.y,
                      i.origin.position.x + i.width * i.resolution, i.origin.position.y + i.height * i.resolution)
            self.box.ensure(self._pose()[:2], self._g('box_size'), bounds)
            self.box.draw(self._pose()[:2])
            self.viz_dirty = True
        if self.viz_dirty:
            self.viz_dirty = False
            done = self.runner.progress[0] if self.runner is not None else 0
            status = self.state
            if self.runner is not None:
                status += f'  step {done}/{len(self.plan.steps)}'
            self.marker_pub.publish(plan_markers(self._header(), self.plan, done, self.box.box,
                                                 self.plan is not None, status, self.active_seg))


def main():
    rclpy.init()
    node = CoverageNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.cmd_pub.publish(Twist())
    node.destroy_node()
    rclpy.try_shutdown()
