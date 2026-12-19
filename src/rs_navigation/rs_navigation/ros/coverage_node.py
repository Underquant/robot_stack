"""洗地全覆盖节点：只做“接线”，算法都在纯 Python 模块里。

  coverage/boustrophedon.py   弓字形规划（旧规划器，use_variant_planner=False 时回滚对照）
  planning/variant_planner.py 轻量 variant 规划（默认，纯几何毫秒级，边框起线全覆盖）
  coverage/runner.py          任务状态机（步骤 → 动作，失败重试 / 绕障 / 跳过）
  control/segment_controller  上层 S 型/梯形轨迹 + 摩擦前馈；下层 位置环 P/过阻尼 + 速度环 PI（防饱和）
  fusion.py                   控制位姿 = 全局位姿 ⊕ 轮速增量
  geometry.py                 代价地图视线检查、路径拉直、回归点
  ros/region_box.py           RViz 可拖拽矩形框
  ros/viz.py                  RViz 显示

命令（std_srvs/Trigger）：/coverage/confirm_region /start /pause /stop /next_start_corner /clear_region
话题：/coverage/start|pause|stop (Empty)；/coverage/state (String, latched)；/coverage/active (Bool, latched)
分段协议：/segment_progress (String "N/M 已完成X%", M=末段号)、/segment_total (Int32, latched, 总段数)、
/job_state (String, latched)、/job_seg_range (String JSON, App 起止段)、
/segment_labels (String JSON [[段号,x,y],...], latched, App「段开始」标记)
"""
import json
import math
import os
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
from std_msgs.msg import Bool, Empty, Float32, Header, Int32, String
from std_srvs.srv import Trigger
from visualization_msgs.msg import MarkerArray

from ..control import BLOCKED, DONE, LateralParams, MotionParams, SegmentController
from ..coverage import CheckpointStore, CoveragePlanner, CoverageRunner, Params
from ..planning import (normalize_engine, order_region_points, plan_by_engine,
                        seg_range_to_steps, segment_start_labels, set_active_engine)
from ..fusion import PoseFusion
from ..geometry import GridView, find_rejoin, simplify_path
from .region_box import RegionBox
from ..coverage.region_geom import as_oriented_rect
from .viz import path_msg, plan_markers

IDLE, PLANNED, RUNNING, PAUSED, DONE_S, FAILED = 'IDLE', 'PLANNED', 'RUNNING', 'PAUSED', 'DONE', 'FAILED'


def _dilate_mask(mask: np.ndarray, radius_cells: int) -> np.ndarray:
    """圆盘膨胀障碍掩码（numpy 位移叠加，无 cv2 依赖）。radius_cells<=0 时原样返回。

    供轻量 variant 规划的阶段2避障使用：膨胀后「不穿障」等价于「磨盘离真障碍留了
    安全余量」。圆盘而非方形，避免 45° 方向过度膨胀封死窄通道。
    """
    r = int(radius_cells)
    if r <= 0:
        return mask
    h, w = mask.shape
    out = np.zeros_like(mask)
    yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
    for dy, dx in zip(yy.ravel(), xx.ravel()):
        if dy * dy + dx * dx > r * r:
            continue
        # 把 mask 平移 (dy, dx) 叠加到 out，边界外当空
        ys = slice(max(0, dy), min(h, h + dy))
        xs = slice(max(0, dx), min(w, w + dx))
        ys_src = slice(max(0, -dy), min(h, h - dy))
        xs_src = slice(max(0, -dx), min(w, w - dx))
        out[ys, xs] |= mask[ys_src, xs_src]
    return out


# 分段进度/作业状态话题 —— 移植自 robot_actions/segment_planner.py 对 App 的接口面，
# 话题名与消息格式与之对齐，方便 App/桥接层复用旧协议解析逻辑。
# /segment_progress: std_msgs/String "{idx}/{total} 已完成{pct}%"（分母为作业段数-1，与参考项目
#                    segment_planner 的「末段号」口径一致，App 据此算总段数与剩余段数）
# /segment_total:    std_msgs/Int32 (TRANSIENT_LOCAL) 规划完成后的总段数（= 作业行数）。
#                    2026-12-15 App「开始作业」弹窗「总段数」显示 "--"：此前规划完成后
#                    没有任何话题把段数发给 App，进度话题又要等 start 才发，App 无从得知。
# /job_state:        std_msgs/String (TRANSIENT_LOCAL) idle/ready/running/paused —— 与 coverage/state
#                    的 IDLE/PLANNED/RUNNING/PAUSED/DONE/FAILED 不是同一套值域，这里做一次语义映射
# /job_seg_range:    std_msgs/String JSON {"from": N, "to": M}；to<0 = 到末尾（对齐 job_seg_range 协议）
TOPIC_SEGMENT_PROGRESS = '/segment_progress'
TOPIC_SEGMENT_TOTAL = '/segment_total'
TOPIC_JOB_STATE = '/job_state'
TOPIC_JOB_SEG_RANGE = '/job_seg_range'
# 段号标签（latched JSON [[段号,x,y],...]）：App 在路径上画「第 N 段开始」标记。
# 与 segment_total 一样规划完成时发一次，切方案重规划会覆盖，清区发 []。
TOPIC_SEGMENT_LABELS = '/segment_labels'
# App 框选的带朝向矩形（4 顶点 JSON）。必须用绝对路径：bridge 发布端也是
# /selected_region_points，若某一侧被 launch 放进命名空间，相对名会变成两个
# 不同话题，表现就是 App 报 "subscriber not available"。
TOPIC_SELECTED_REGION_POINTS = '/selected_region_points'
# 路径方案切换话题：App POST /path/set-variant 后由 bridge 发布这两个话题，
# 本节点收到后用当前选区重新规划。Int32/Bool，variant 取模 24；作业进行中拒绝切换。
TOPIC_PATH_VARIANT = '/path_variant'
TOPIC_EDGE_SWEEP = '/edge_sweep'
# 方案生效回执：本节点不回发 /path_variant（避免自环），而是把「已应用的方案」
# 发布到独立 latched 话题供 bridge/WS 读取真实值。
TOPIC_VARIANT_APPLIED = '/coverage/variant_applied'
# App 工作宽度（latched Float32）：App /working/params 的 working_width 覆盖 plan.clean_width。
TOPIC_WORKING_WIDTH = '/working_width'
_JOB_STATE_MAP = {IDLE: 'idle', PLANNED: 'ready', RUNNING: 'running', PAUSED: 'paused',
                  DONE_S: 'idle', FAILED: 'idle'}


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
                         pose_timeout=0.3, imu_timeout=0.3,
                         # 2026-12-07：scheduled 配准间隔常常 >0.3s，超时就发零速会把 turn 段
                         # 打断成"转一下→停→转过头→反向"的 ±25° 极限环（app.log 里 128 次
                         # pose unavailable + 178 次 oscillation-stuck 就是这么来的）。
                         # turn 段只需要 yaw（IMU 高频积分独立可用），位置用航位推算短期外推；
                         # 超过这个宽限期才真正停车，避免定位长时间丢失还盲目开。
                         pose_grace=1.5, box_size=6.0, require_region=True,
                         costmap_topic='global_costmap/costmap', lethal_cost=90, rejoin_clear=0.8,
                         path_min_segment=0.3, max_retries=2, max_skips=3, planner_id='GridBased',
                         preview_path='/tmp/coverage_preview.png',
                         # 2026-11-29 修复"只旋转不前进"：新 /global_pose 到达时融合进累积 yaw 的
                         # 权重，不再是 1.0（直接覆盖）。见 fusion.py add_global() 的说明。
                         fusion_global_weight=0.15,
                         # 断点续作落盘路径；与 segment_planner 的 job_checkpoint.json 同目录风格，
                         # 但各占自己的文件名，两边断点互不覆盖。
                         checkpoint_path=os.path.expanduser('~/map/coverage_checkpoint.json'),
                         checkpoint_min_interval_s=2.0).items():
            self.declare_parameter(k, v)
        # variant 规划参数（名字带点，单独声明）。use_variant_planner=False 时退回旧
        # CoveragePlanner 作对照/回滚；默认 True 走轻量几何规划解决「规划慢」。
        # avoid_obstacles=True（阶段2）：只对被挡的作业行做矩形侧边绕行；现场若绕行
        # 有问题可 ros2 param set 关闭，退回纯几何全覆盖（执行层 Nav2 仍会兜底）。
        for k, v in (('plan.variant', 0), ('plan.edge_sweep', True),
                     # 规划引擎：full=车机完整 24 方案（默认）；lite=旧轻量几何 8 方案。
                     # 切换只影响算法内核，srv/话题/App 字段完全不变。
                     ('plan.planner_engine', 'full'),
                     ('plan.use_variant_planner', True),
                     ('plan.avoid_obstacles', True), ('plan.lethal_cost', 90),
                     # unknown 默认自由：激光地图大片 -1 不当障碍，否则膨胀后糊死整框
                     # （2026-12-15 现场"不能识别障碍"）；avoid_dilate=膨胀半径占工作宽
                     # 比例（0.5=半个工作宽，0=不膨胀），可按现场调。
                     # 名字不能叫 plan.unknown_is_free——Params dataclass 已声明同名参数。
                     ('plan.avoid_unknown_obstacle', False), ('plan.avoid_dilate', 0.5),
                     # 预览 PNG：matplotlib 首次 import+渲染约 2.5s，曾把 cmd_plan 整体
                     # 拖到秒级（现场"规划慢"的真因之一）。默认关，App 有自己的路径显示。
                     ('plan.preview_render', False)):
            self.declare_parameter(k, v)
        self.add_on_set_parameters_callback(self._on_params)
        g = self._g
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)

        # 速度只由本控制模块决定（2026-12-14）：
        #   App 经 /working/params 发的 /work_speed、/work_turn_speed（Float32）> coverage.yaml 默认值。
        # 两个 App 话题各自独立覆盖：只发了线速度就只改 v_cmd，角速度仍走 yaml 默认值。
        # speed_manager / /speed/current 回退已删除，避免任何外部限速模块改写控制指令。
        self.app_v = None                     # App 直行速度 m/s（/work_speed）
        self.app_w = None                     # App 旋转角速度 rad/s（/work_turn_speed）
        self.app_clean_width = None           # App 工作宽度 m（/working_width）；None=用 yaml 默认
        self.fusion = PoseFusion(global_weight=self.get_parameter('fusion_global_weight').value)
        self.ctrl = SegmentController(self._motion_params())
        self.map = self.costmap = None
        self.plan = self.runner = None
        self.region = None
        # App 框选的带朝向矩形（4 个顶点，世界坐标）：非 None 时 cmd_plan 优先使用它，
        # 而不是 RegionBox 的轴对齐框——两条输入路径并存，互不影响，哪个最后设置以哪个为准。
        self.oriented_region_points = None
        # variant 规划：当前方案(0~23)与贴边补扫开关，由 /path_variant、/edge_sweep
        # 话题或 launch 参数设定，cmd_plan 时读取。
        self.variant = int(self._g('plan.variant')) % 24
        self.edge_sweep = bool(self._g('plan.edge_sweep'))
        # 规划引擎同步给元数据（/path/variants 的 implemented 字段随引擎变化）。
        self.engine = normalize_engine(self._g('plan.planner_engine'))
        set_active_engine(self.engine)
        self.get_logger().info(f'规划引擎: {self.engine}（full=24方案完整算法 / lite=轻量8方案）')
        self._plan_retry_at = 0.0        # 选区/方案变更但资源未就绪时的重规划节流
        self._applied_region_sig = None  # 最近一次成功规划对应的「选区+方案」签名
        self.state = None
        self.ready = False
        self.pose_wall = None
        self.imu_wall = None
        # 航位推算：global_pose 到达时锚定，超时期间用 IMU yaw + 已发 v 外推，
        # 让 50Hz 控制环在 scheduled 配准的空档里仍能连续控制（见 _control_pose）。
        # 只用于运行中的控制；规划/框选等仍走严格的 _pose()，不受外推污染。
        self._dr_anchor = None        # (x, y, yaw, monotonic_t) 最近一次真实/外推锚点
        self._dr_anchor_v = 0.0       # 外推用的线速度（每 tick 同步为实际发出的 v）
        self._log_throttle = {}       # 高频告警节流时间戳
        self._dr_stale_warned = False
        self.active_seg = None
        self.viz_dirty = True
        self.plan_pending = False
        # —— 分段执行协议移植（segment_planner 对齐）——
        self._job_state_sent = None          # 上次广播的 /job_state 值, 避免重复发布刷话题
        self._pending_seg_range = None        # (from, to) 暂存, 等 cmd_start 消费一次; None=无暂存
        self._region_params_sig = None        # 断点恢复校验: (region, plan参数签名) 不一致则放弃恢复
        self._resume_pending = False          # 断点已读到但等用户在 cmd_start 时确认续作
        self._restore_region = None           # 待确认续作的断点现场：区域
        self._restore_plan_sig = None         # 待确认续作的断点现场：规划参数签名（校验用）
        self._restore_idx = 0                 # 待确认续作的断点现场：起始 step
        self._restore_idx_to = -1             # 待确认续作的断点现场：区间上限（-1=到末尾）
        self.ckpt = CheckpointStore(self._g('checkpoint_path'),
                                    min_interval_s=self._g('checkpoint_min_interval_s'))

        self.create_subscription(OccupancyGrid, 'map', self._on_map, latched)
        self.create_subscription(OccupancyGrid, g('costmap_topic'), lambda m: setattr(self, 'costmap', m), 1)
        self.create_subscription(PoseStamped, 'global_pose', self._on_global, 10)
        # 2026-11-29：不再用 /wheel/odom 做高频位姿外推（电机控制协议优先保证 cmd_vel
        # 执行，轮速反馈这条支路让不出更多串口带宽）；改用 IMU 角速度高频积分航向。
        self.create_subscription(Imu, g('imu_topic'), self._on_imu, 50)
        self.create_subscription(Bool, 'localization/ready', lambda m: setattr(self, 'ready', m.data), latched)
        # App 作业速度：权威来源，两个话题独立生效。
        # 必须 latched：节点晚启动时也要拿到 App 已下发的速度，而不是回退到 yaml 默认值。
        self.create_subscription(Float32, '/work_speed', self._on_app_speed, latched)
        self.create_subscription(Float32, '/work_turn_speed', self._on_app_turn_speed, latched)
        self.create_subscription(Float32, TOPIC_WORKING_WIDTH, self._on_app_width, latched)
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
        self.create_service(Trigger, 'coverage/resume', self._srv(self.cmd_resume))
        self.cmd_pub = self.create_publisher(Twist, g('cmd_topic'), 10)
        self.path_pub = self.create_publisher(Path, 'coverage/path', latched)
        self.marker_pub = self.create_publisher(MarkerArray, 'coverage/markers', latched)
        self.state_pub = self.create_publisher(String, 'coverage/state', latched)
        self.active_pub = self.create_publisher(Bool, 'coverage/active', latched)
        # —— segment_planner 对齐的三个话题：进度(非 latched，频率低、不需要新订阅者补读历史)、
        # 作业状态(latched，语义与行为同 coverage/state)、段范围订阅(App“确定开始”对话框指定起止段)
        self.segment_progress_pub = self.create_publisher(String, TOPIC_SEGMENT_PROGRESS, 10)
        # 总段数必须 latched：规划只在 confirm/plan 时发一次，App 的「开始作业」
        # 对话框可能在几秒后才打开，非 latched 会错过唯一一帧、永远显示 "--"。
        self.segment_total_pub = self.create_publisher(Int32, TOPIC_SEGMENT_TOTAL, latched)
        self.job_state_pub = self.create_publisher(String, TOPIC_JOB_STATE, latched)
        self.segment_labels_pub = self.create_publisher(String, TOPIC_SEGMENT_LABELS, latched)
        # 方案生效回执（独立话题，不回发 /path_variant 以免自环）
        self.variant_applied_pub = self.create_publisher(String, TOPIC_VARIANT_APPLIED, latched)
        self.create_subscription(String, TOPIC_JOB_SEG_RANGE, self._on_seg_range, 10)
        # App 框选的带朝向矩形区域（4 顶点，JSON：{"points": [[x,y],[x,y],[x,y],[x,y]]}）——
        # 不用 geometry_msgs/PolygonStamped，避免给这条小改动引入新的消息依赖；JSON String
        # 足够表达 4 个点，和 TOPIC_JOB_SEG_RANGE 等已有的 JSON over String 风格一致。
        self.create_subscription(String, TOPIC_SELECTED_REGION_POINTS, self._on_region_points, 10)
        # 路径方案切换（/path_variant Int32 + /edge_sweep Bool 协议）
        self.create_subscription(Int32, TOPIC_PATH_VARIANT, self._on_variant, 10)
        self.create_subscription(Bool, TOPIC_EDGE_SWEEP, self._on_edge_sweep, 10)
        self.planner = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.box = RegionBox(self, self._header, self._on_box)

        self._set_state(IDLE)
        self.path_pub.publish(Path(header=self._header()))
        self.segment_labels_pub.publish(String(data='[]'))
        self.create_timer(1.0 / g('rate'), self._control_tick)
        self.create_timer(0.5, self._slow_tick)
        self._try_restore_checkpoint()
        # 启动即发布一次生效方案回执（latched）：bridge/App 的 path_variant 权威来源就是
        # 这个话题，此前只在 /path_variant 话题切换时才发。节点重启或 bridge 后于 coverage
        # 启动时读不到回执，applied_variant() 回退硬编码 0 → WS 与 /region/current 永远报 0，
        # App 的当前方案高亮/下次下发都锁死在 0（2026-12-15 实车日志：所有 variant=0）。
        # 这里补一次初始值（取自 plan.variant/plan.edge_sweep），让权威值从启动起就可读。
        self._publish_variant_applied()
        self.get_logger().info('coverage ready')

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
        # 速度优先级：App 话题 > yaml 默认。不再接受 /speed/current 等外部限速镜像。
        if self.app_v is not None:                                # App /work_speed
            mp.v_cmd = self.app_v
        if self.app_w is not None:                                # App /work_turn_speed
            mp.w_cmd = self.app_w
        lat.v_ref = abs(mp.v_cmd) or lat.v_ref
        return mp

    def _on_params(self, params):
        if any(p.name.startswith('motion.') for p in params):
            self.get_logger().info('motion params changed: applied from next segment')
        return SetParametersResult(successful=True)

    def _set_state(self, s):
        if s == self.state:
            return
        prev = self.state
        self.state = s
        self.state_pub.publish(String(data=s))
        self.active_pub.publish(Bool(data=s == RUNNING))
        self._publish_job_state(_JOB_STATE_MAP.get(s, 'idle'))
        self.box.locked = s == RUNNING
        self.get_logger().info(f'coverage: state {prev} -> {s}')
        self.viz_dirty = True

    def _publish_job_state(self, v):
        """广播 /job_state（值不变不重发，避免刷话题，对齐 segment_planner._publish_job_state）"""
        if v == self._job_state_sent:
            return
        self._job_state_sent = v
        self.job_state_pub.publish(String(data=v))

    def _publish_segment_labels(self):
        """广播段首坐标（latched JSON），供 /region/current 与 WS 画「段开始」。"""
        labels = segment_start_labels(self.plan)
        self.segment_labels_pub.publish(String(data=json.dumps(labels)))

    def _pose(self):
        p = self.fusion.pose()
        if p is None or self.pose_wall is None or time.monotonic() - self.pose_wall > self._g('pose_timeout'):
            return None
        return p[:3]

    def _control_pose(self, kind):
        """控制环专用位姿：/global_pose 短暂超时不停控制，用航位推算补上空档。

        2026-12-07 app 摇摆根因（app.log）：relocalization 是 scheduled 配准，间隔常常
        > pose_timeout=0.3s。旧 _control_tick 一超时就 `publish(Twist()) + return`，把
        50Hz 控制环打断成"发指令→失明→零速→再发指令"：转向有 0.3~0.5s 执行延迟，
        失明期间车还在按旧指令转，恢复时误差已翻号又反向转，形成 ±25° 极限环；
        同时 update() 不被调用，frozen 永远攒不满 stall_time，摇到天荒地老也不 BLOCKED。

        这里按段类型分级处理：
          - turn：只需 yaw，而 fusion 的 yaw 来自 IMU 高频积分，与 global_pose 刷新率
                  无关，所以只要 IMU 新鲜就继续用（位置用上次锚点，turn 根本不读 x/y）。
          - line：需要 x/y 算贴线误差，用上次锚点 + 已发 v·dt 沿 IMU yaw 外推，
                  误差与"按时间判定行程"的设计假设一致；超过 pose_grace 才判失明。
        IMU 本身超时则退化：fusion 的 yaw 不再增长，继续转只会开环乱转，此时返回 None。
        """
        p = self.fusion.pose()
        if p is None or self.imu_wall is None:
            return None
        now = time.monotonic()
        imu_ok = now - self.imu_wall < self._g('imu_timeout')
        fresh = self.pose_wall is not None and now - self.pose_wall <= self._g('pose_timeout')
        if fresh:
            # 锚到真实位姿；turn 段的 x/y 也顺带刷新，避免切到 line 时位置突变
            self._dr_anchor = (p[0], p[1], p[2], now)
            return p[:3]
        if not imu_ok:
            return None
        age = now - self.pose_wall if self.pose_wall is not None else float('inf')
        if kind == 'turn':
            # turn 只看 yaw：IMU 积分的 yaw 是新鲜的，不受配准间隔影响。
            # 宽限只用来防止定位真丢了还盲目转（turn 无位置可校，完全靠 IMU）。
            if age > self._g('pose_grace'):
                return None
            return (p[0], p[1], p[2])
        # line：沿上次锚点用"已发速度 × 经过时间"外推位置，yaw 仍取 IMU 积分值
        if self._dr_anchor is None or age > self._g('pose_grace'):
            return None
        ax, ay, ayaw, at = self._dr_anchor
        dt = max(0.0, now - at)
        v = self._dr_anchor_v
        return (ax + v * dt * math.cos(ayaw), ay + v * dt * math.sin(ayaw), p[2])

    # ================================================================== inputs
    def _on_map(self, m):
        self.map = m

    def _on_global(self, m):
        self.fusion.add_global(stamp_sec(m.header), m.pose.position.x, m.pose.position.y, yaw_of(m.pose.orientation))
        self.pose_wall = time.monotonic()
        # 段末停稳门控只认真实 global_pose：控制环 pose 在定位空档期是已发 v 外推的，
        # 断令后外推值恒等于锚点，会误判成"车已停"（默认关闭，无额外开销）。
        self.ctrl.observe_pose(m.pose.position.x, m.pose.position.y)

    def _on_imu(self, m):
        self.fusion.add_imu(stamp_sec(m.header), m.angular_velocity.z)
        self.imu_wall = time.monotonic()

    def _on_app_speed(self, m):
        """App 直行速度 /work_speed（m/s）。非法值忽略，保留上次有效值。

        立刻生效：同时改写当前活动段的 p.v_cmd（否则要等下一段派发才生效）。"""
        v = float(m.data)
        if math.isfinite(v) and 0.0 < v <= 0.5:
            self.app_v = v
            self.ctrl.p.v_cmd = v
            self.ctrl.p.lateral.v_ref = abs(v) or self.ctrl.p.lateral.v_ref
            self.get_logger().info(f'app work speed -> {v:.3f} m/s (active segment applied)')
        else:
            self.get_logger().warn(f'ignore invalid /work_speed={m.data} (expect 0<v<=0.5 m/s)')

    def _on_app_turn_speed(self, m):
        """App 旋转角速度 /work_turn_speed（rad/s）。非法值忽略。"""
        w = float(m.data)
        if math.isfinite(w) and 0.0 < w <= 1.0:
            self.app_w = w
            self.ctrl.p.w_cmd = w
            self.get_logger().info(f'app turn speed -> {w:.3f} rad/s (active segment applied)')
        else:
            self.get_logger().warn(f'ignore invalid /work_turn_speed={m.data} (expect 0<w<=1.0 rad/s)')

    def _on_app_width(self, m):
        """App 工作宽度 /working_width（m）。非法值忽略；改变后若有选区则触发重规划。

        此前宽度只记在 bridge 状态里、不发布话题，规划始终用 yaml 的 1.55，
        App 设 0.50 无效（2026-12-15 现场反馈）。现在 latched 话题下发真值，
        用 plan.clean_width 的合法量程 [0.02, 2.2] 校验（与 /working/params 一致）。
        """
        w = float(m.data)
        if not (math.isfinite(w) and 0.02 <= w <= 2.2):
            self.get_logger().warn(f'ignore invalid /working_width={m.data} (expect 0.02..2.2 m)')
            return
        if abs(w - (self.app_clean_width or 0.0)) < 1e-6:
            return
        self.app_clean_width = w
        self.get_logger().info(f'app working width -> {w:.3f} m')
        if self.state not in (RUNNING, PAUSED) and \
           (self.region is not None or self.oriented_region_points is not None):
            ok, message = self.cmd_plan()
            if not ok:
                self.get_logger().warning(f'宽度切换后重规划暂未成功，保留宽度等待重试: {message}')

    def _clean_width(self) -> float:
        """规划有效工作宽度：App 下发值优先，否则 yaml plan.clean_width。"""
        return float(self.app_clean_width) if self.app_clean_width is not None \
            else float(self._g('plan.clean_width'))

    def _on_box(self, final):
        if final and self.state in (PLANNED, DONE_S, FAILED):
            self.plan = self.runner = self.region = None
            self.path_pub.publish(Path(header=self._header()))
            self._set_state(IDLE)
        self.viz_dirty = True

    # ================================================================== commands
    def _oriented_region_and_start(self, points, robot_xy):
        """App 传的 4 顶点 → (region, start_xy) 或 (None, 错误信息)。

        校验：点数必须是 4、必须能在地图边界内落地、矩形边长不能太小（与 RViz 拖框路径的
        0.5m 最小边长要求保持一致，避免规划出退化的空区域）。起点取离机器人最近的矩形角点
        （与 RegionBox.start_index 的语义对齐）。
        """
        if len(points) != 4:
            return None, f'region 需要正好 4 个顶点，收到 {len(points)} 个'
        try:
            rect = as_oriented_rect(points)
        except ValueError as e:
            return None, str(e)
        au, av = rect.size
        if au < 0.5 or av < 0.5:
            return None, f'region too small (< 0.5 m)：边长 {au:.2f}m x {av:.2f}m'
        if self.map is not None:
            i = self.map.info
            bx0, by0 = i.origin.position.x, i.origin.position.y
            bx1, by1 = bx0 + i.width * i.resolution, by0 + i.height * i.resolution
            for x, y in rect.corners():
                if not (bx0 <= x <= bx1 and by0 <= y <= by1):
                    return None, f'顶点 ({x:.2f}, {y:.2f}) 超出地图边界 {(bx0, by0, bx1, by1)}'
        corners = rect.corners()
        start = min(corners, key=lambda c: math.hypot(c[0] - robot_xy[0], c[1] - robot_xy[1]))
        return tuple(points), start

    def _clear_pending_job_state(self):
        """清掉"下一次 start 才消费"的暂态意图，避免跨作业残留。

        断点 step/_resume_pending 和 /job_seg_range 都是暂存后由 cmd_start 一次性消费的；
        换区域或 clear_region 时必须一起清掉，否则会出现"已经重新规划了，start 却仍从
        上一次的 step/区间起步"。断点文件本身由 ckpt.clear() 单独负责。
        """
        self._pending_seg_range = None
        self._resume_pending = False
        self._restore_region = None
        self._restore_plan_sig = None
        self._restore_idx = 0
        self._restore_idx_to = -1
        self._region_params_sig = None

    def cmd_set_region_points(self, points):
        """接收 App 框选的带朝向矩形（4 个顶点，世界坐标，米）并立即规划。

        这是 oriented_region_points 这条输入路径的唯一写入点——RViz 拖框（self.box）完全
        不受影响，两条路径的区域各自独立，哪个最后被设置（这个方法 / RViz 拖拽触发的
        region_callback）就用哪个，互不覆盖对方的状态。
        """
        if self.state in (RUNNING, PAUSED):
            return False, f'busy ({self.state}), stop first'
        self.oriented_region_points = [tuple(float(v) for v in p) for p in points]
        ok, msg = self.cmd_plan()
        if not ok:
            self.oriented_region_points = None   # 规划失败：不留着一个没生效的区域误导下一次 plan
        return ok, msg

    def cmd_plan(self):
        if self.state in (RUNNING, PAUSED):
            return False, f'busy ({self.state}), stop first'
        if self.map is None or self._pose() is None:
            return False, 'waiting for /map and /global_pose'
        robot = self._pose()[:2]
        if self.oriented_region_points is not None:
            region, start = self._oriented_region_and_start(self.oriented_region_points, robot)
            if region is None:
                return False, start   # start 这里借用来传错误信息（见 _oriented_region_and_start）
        else:
            if self.box.box is None:
                return False, 'no region box yet'
            x0, y0, x1, y1 = self.box.box
            if x1 - x0 < 0.5 or y1 - y0 < 0.5:
                return False, 'region too small (< 0.5 m)'
            region = tuple(self.box.box)
            start = RegionBox.corners(self.box.box)[self.box.start_index(robot)]
        t0 = time.time()
        try:
            if self._g('plan.use_variant_planner'):
                # variant 规划（默认）：以框选边框起线，variant 指定起点角/方案。
                # 按 plan.planner_engine 分发：
                #   full（默认）= 车机完整 24 方案（弓字/螺旋/错位光栅 + A* 避障 + 进段）；
                #   lite         = 旧轻量几何（仅 0~7 弓字，8~23 降级），回退对照。
                # 两者入参/返回（Plan/Step）一致，srv/话题/App 字段完全不变。
                # region_points 用 App 传的 4 顶点；RViz 轴对齐框转成 4 顶点后同样适用。
                # 顶点先环绕序归一，避免对角乱序把区域包围盒放大（路径越界）。
                self.engine = normalize_engine(self._g('plan.planner_engine'))
                set_active_engine(self.engine)
                region_points = self.oriented_region_points if self.oriented_region_points is not None \
                    else list(RegionBox.corners(self.box.box))
                # 阶段2避障：从 /map 提取障碍掩码。row 沿世界 +y（mask[row,col]，与
                # variant_planner 口径一致）。occupied(>=lethal) 是真障碍；unknown(<0)
                # 默认视为自由——现场反馈"不能识别障碍"的根因之一：激光地图大片
                # unknown 曾被一律当障碍，膨胀后把整个框糊死、真障碍反而绕不出来。
                # 需要保守时 ros2 param set plan.unknown_is_free false。
                block_mask = None
                m = self.map
                if self._g('plan.avoid_obstacles') and m is not None:
                    occ = np.asarray(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
                    lethal = int(self._g('plan.lethal_cost'))
                    block_mask = (occ >= lethal)
                    if self._g('plan.avoid_unknown_obstacle'):
                        block_mask = block_mask | (occ < 0)
                    cell = 0
                    if bool(block_mask.any()):
                        # 膨胀半径按工作宽的一半；too-big 会把窄通道糊死，可用
                        # plan.avoid_dilate 比例在线调（0=不膨胀）。
                        dilate_m = self._clean_width() * 0.5 * float(self._g('plan.avoid_dilate'))
                        cell = int(round(dilate_m / max(m.info.resolution, 1e-6)))
                        block_mask = _dilate_mask(block_mask, cell)
                    # 框内障碍格数：直接回答现场"障碍到底识别到没有"。只看全图
                    # occupied 总数会误导——真障碍常常在框外，框内为 0 时规划当然
                    # 一条直线扫过去（2026-12-15 用户 PGM 复现的核心疑问）。
                    res_m = float(m.info.resolution)
                    ox_m, oy_m = m.info.origin.position.x, m.info.origin.position.y
                    xs_r = [float(p[0]) for p in region_points]
                    ys_r = [float(p[1]) for p in region_points]
                    c0 = max(0, int(math.floor((min(xs_r) - ox_m) / res_m)))
                    c1 = min(m.info.width - 1, int(math.ceil((max(xs_r) - ox_m) / res_m)))
                    r0 = max(0, int(math.floor((min(ys_r) - oy_m) / res_m)))
                    r1 = min(m.info.height - 1, int(math.ceil((max(ys_r) - oy_m) / res_m)))
                    in_region = int(block_mask[r0:r1 + 1, c0:c1 + 1].sum()) \
                        if c1 >= c0 and r1 >= r0 else 0
                    self.get_logger().info(
                        f'避障掩码: occupied={int((occ >= lethal).sum())} cells, '
                        f'框内障碍={in_region} cells, '
                        f'unknown_as_obstacle={self._g("plan.avoid_unknown_obstacle")}, '
                        f'膨胀={cell} cells')
                # 车宽用于完整内核的进段吸附/膨胀口径，取 footprint 的横向半宽×2。
                fp = np.asarray(self._g('plan.footprint'), float).reshape(-1, 2)
                robot_width = max(0.05, 2.0 * float(np.abs(fp[:, 1]).max()))
                plan = plan_by_engine(
                    self.engine,
                    order_region_points(region_points), variant=self.variant,
                    working_width=self._clean_width(),
                    overlap=float(self._g('plan.overlap')),
                    edge_sweep=self.edge_sweep, robot_xy=robot,
                    block_mask=block_mask,
                    map_origin=(m.info.origin.position.x, m.info.origin.position.y) if block_mask is not None else (0.0, 0.0),
                    map_resolution=float(m.info.resolution) if block_mask is not None else 0.05,
                    avoid_obstacles=block_mask is not None,
                    robot_width=robot_width)
            else:
                m = self.map
                plan = CoveragePlanner(self._plan_params()).plan(
                    m.data, m.info.width, m.info.height, m.info.resolution,
                    (m.info.origin.position.x, m.info.origin.position.y), robot,
                    region=region, start_xy=start)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'cmd_plan: planning raised exception: {e!r}')
            return False, f'planning failed: {e}'
        plan_dt = time.time() - t0
        self.plan, self.region, self.runner = plan, region, None
        self._applied_region_sig = self._region_sig()
        pts = [s.points for s in plan.steps if s.kind != 'turn']
        self.path_pub.publish(path_msg(self._header(), np.vstack(pts)) if pts else Path(header=self._header()))
        self._set_state(PLANNED)
        # 规划完成立刻上报总段数 + 0/N 进度（都 latched/发一次）：App 是在点
        # 「开始作业」时才读这两个值，等到 cmd_start 才发就永远差一拍（弹窗
        # 「总段数」显示 "--"）。段数口径 = 弓字作业行数，与 seg_from/seg_to 一致。
        n_seg = self._segment_count()
        self.segment_total_pub.publish(Int32(data=int(n_seg)))
        self._publish_progress(force=True)
        self._publish_segment_labels()   # 切方案重规划后同步刷新段首标记
        # 预览 PNG 默认关：matplotlib 首次 import+渲染约 2.5s，不该算进规划耗时。
        # 需要调试图时 ros2 param set coverage plan.preview_render true。
        preview_dt = 0.0
        if self._g('plan.preview_render'):
            pt0 = time.time()
            self._render_preview()
            preview_dt = time.time() - pt0
        total_dt = time.time() - t0
        self.get_logger().info(
            f'cmd_plan: planned {len(plan.steps)} steps in {plan_dt:.3f}s '
            f'(preview {preview_dt:.3f}s, total {total_dt:.3f}s): {plan.stats}')
        return True, f'planned in {plan_dt:.3f}s: {plan.stats}'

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
        # 明确切换到"以当前位姿画的新框"：清掉 App 框选遗留的带朝向区域，否则 cmd_plan()
        # 会优先用旧的 oriented_region_points，CLI 的 plan-pose 实际仍按 App 老区域规划。
        # 断点/段范围意图也一并清掉，避免下一次 start 偷偷套用上一作业的 step/区间。
        self.oriented_region_points = None
        self._clear_pending_job_state()
        self.box.box = box
        self.box.start_corner = 0           # corners(box)[0] == (x0, y0) == 机器人起点
        self.box.draw((rx, ry))
        self.viz_dirty = True
        return self.cmd_plan()

    def cmd_resume(self):
        """确认续作上次断点：按断点里的 region 重新规划，plan 参数签名须与落盘时一致，
        否则说明地图/参数已经变了，拒绝假装"续"下去（对齐 segment_planner 的保守策略）。
        规划成功后不自动 start——停在 PLANNED，_resume_pending=True，由用户/App 再点一次
        `cov start` 才真正带着 idx/idx_to 起步（见 cmd_start 的消费逻辑）。

        _restore_region 统一是 4 顶点列表（见 _save_checkpoint），走 oriented_region_points
        这条路径重新规划，不碰 self.box（RViz 拖框框和断点续作的区域来源分开，互不干扰）。"""
        if self.state in (RUNNING, PAUSED):
            return False, f'busy ({self.state}), stop first'
        if self._restore_region is None:
            return False, 'no checkpoint to resume'
        if self.map is None or self._pose() is None:
            return False, 'waiting for /map and /global_pose'
        sig = self._plan_signature_for(self._restore_region)
        if self._restore_plan_sig is not None and sig != self._restore_plan_sig:
            self.get_logger().warning('断点现场与当前规划参数不一致，放弃续作，请重新框选区域')
            self._restore_region = None
            return False, 'checkpoint stale (region/params changed), please re-select region'
        self.oriented_region_points = [tuple(p) for p in self._restore_region]
        ok, msg = self.cmd_plan()
        if not ok:
            return False, f'resume planning failed: {msg}'
        self._resume_pending = True
        self.get_logger().info(f'续作已就绪：再次 `cov start` 将从 step {self._restore_idx} 继续')
        return True, f'resumed plan ready from step {self._restore_idx}; call start to continue'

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
            # region 可能是旧式轴对齐四元组，也可能是 App 传的带朝向矩形（4 顶点）——
            # 统一转成 OrientedRect 再取角点，两种输入画出来的框线逻辑一致。
            rc = as_oriented_rect(self.region).corners()
            rc_closed = rc + [rc[0]]
            ax.plot([p[0] for p in rc_closed], [p[1] for p in rc_closed], color='lime', ls=':', lw=1.2, label='region')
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
            self.get_logger().info('cmd_start: resumed from PAUSED')
            return True, 'resumed'
        if self.state == RUNNING:
            return False, 'already running'
        if not self.ready:
            self.get_logger().warning('cmd_start rejected: localization not ready')
            return False, 'localization not ready'
        if self.plan is None:
            self.get_logger().warning('cmd_start rejected: no plan')
            return False, 'no plan: drag the box, then `cov plan`'
        # 断点续作：plan 由 _try_restore_checkpoint 恢复时带着 idx/idx_to，首次 start 消费掉；
        # 之后一律从头跑（_resume_pending 只在恢复后、第一次 start 前为真）。
        idx, idx_to = (0, -1)
        approach = None                              # (goal_xy, heading)；从中间作业行起步时先走过去
        if self._resume_pending:
            idx, idx_to = self._restore_idx, self._restore_idx_to
            self._resume_pending = False
            self.get_logger().info(f'续作：从断点 step {idx} 继续（范围至 {idx_to if idx_to >= 0 else "末尾"}）')
        # /job_seg_range 的暂存值优先于断点（App 在确定开始对话框里重新指定了区间）。
        # 段号绝对 0-based、与 /segment_labels 同口径（对齐 segment_planner）：段号 g
        # 直接映射到 step = 进段数 + g，避障拆步也算独立段。选定段的起点即 steps[idx]
        # 的起点；若不是首段，补一条「当前位置→该段起点」进段，避免车斜插上线横穿未磨
        # 区（对齐 segment_planner._apply_seg_range → _plan_approach_to）。
        if self._pending_seg_range is not None:
            seg_from, seg_to = self._pending_seg_range
            self._pending_seg_range = None
            idx, idx_to = seg_range_to_steps(self.plan, seg_from, seg_to)
            if 0 < idx < len(self.plan.steps):
                chosen = self.plan.steps[idx]
                pts = getattr(chosen, 'points', None)
                if pts is not None and len(pts) > 0:
                    approach = (tuple(float(v) for v in pts[0]),
                                float(getattr(chosen, 'heading', 0.0)))
            n_seg = self._segment_count()
            self.get_logger().info(
                f'段范围生效: 第{seg_from}段 ~ '
                f'{"末尾" if seg_to < 0 else f"第{seg_to}段"}'
                f'（共{n_seg}段 → step {idx}~{idx_to if idx_to >= 0 else "末尾"}'
                f'{"，先进段" if approach else ""}）')
        self.runner = CoverageRunner(self.plan.steps, self._rejoin, self._g('max_retries'), self._g('max_skips'),
                                     idx=idx, idx_to=idx_to, approach=approach)
        self._set_state(RUNNING)
        self._publish_progress(force=True)
        self.get_logger().info(f'cmd_start: started at step {idx} (range to '
                               f'{idx_to if idx_to >= 0 else "end"})')
        return True, 'started'

    def cmd_pause(self):
        if self.state != RUNNING:
            return False, 'not running'
        self._abort_motion(requeue=True)
        self._set_state(PAUSED)
        self._save_checkpoint(force=True)
        self.get_logger().info(f'cmd_pause: paused at step {self.runner.idx if self.runner else "?"}')
        return True, 'paused'

    def cmd_stop(self):
        self._abort_motion(requeue=False)
        self.runner = None
        self._set_state(PLANNED if self.plan is not None else IDLE)
        self.ckpt.clear()               # 彻底停止=放弃现场，与 segment_planner._reset_job 语义一致
        self._clear_pending_job_state() # 现场都放弃了，对应的续作/段范围意图也要一起失效
        self.get_logger().info('cmd_stop: stopped, checkpoint cleared')
        return True, 'stopped'

    def cmd_clear(self):
        if self.state in (RUNNING, PAUSED):
            return False, 'busy'
        self.plan = self.runner = self.region = None
        # App 框选的带朝向区域是 cmd_plan() 的第一优先级来源，不清的话下一次
        # confirm_region/plan 又会拿旧区域重新规划，"清除区域"名不副实。
        self.oriented_region_points = None
        self._clear_pending_job_state()
        # 控制环外推锚点与告警节流也属于上一次作业的现场，一并归零。
        self._dr_anchor = None
        self._dr_anchor_v = 0.0
        self._dr_stale_warned = False
        self._log_throttle.clear()
        self.path_pub.publish(Path(header=self._header()))
        # 清区后同步清零总段数（latched 会覆盖规划时的旧值），否则 App 仍以为有待执行段。
        self.segment_total_pub.publish(Int32(data=0))
        self.segment_progress_pub.publish(String(data='0/0 已完成0%'))
        self.segment_labels_pub.publish(String(data='[]'))
        self._set_state(IDLE)
        self.ckpt.clear()
        self.get_logger().info('cmd_clear: region and plan cleared')
        return True, 'region cleared'

    def _on_seg_range(self, msg):
        """收到 /job_seg_range（App「确定开始」对话框框选的 第N段~第M段）。

        对齐 segment_planner._seg_range_cb 的协议，但简化了时序处理：这里不做"运行中收到范围"
        的宽限窗口合并——运行中收到直接忽略（用 pause→重设范围→start 的顺序更清晰），只在
        IDLE/PLANNED/PAUSED 时暂存，由下一次 cmd_start 消费。
        """
        try:
            req = json.loads(msg.data)
            seg_from, seg_to = int(req.get('from', 0)), int(req.get('to', -1))
        except (ValueError, TypeError, KeyError):
            self.get_logger().warning(f'/job_seg_range 报文无法解析，已忽略: {msg.data!r}')
            return
        if self.state == RUNNING:
            self.get_logger().warning('作业进行中收到段范围，已忽略（先 pause 再重设）')
            return
        self._pending_seg_range = (seg_from, seg_to)
        self.get_logger().info(f'收到段范围: 第{seg_from}段 ~ '
                               f'{"末尾" if seg_to < 0 else f"第{seg_to}段"}（等待开始时生效）')

    def _on_region_points(self, msg):
        """收到 /selected_region_points（App 框选的带朝向矩形，4 顶点 JSON）→ 立即规划。

        与 robot_actions/region_server.py 的 0x1501（/selected_region, PolygonStamped）同一个
        定位：App 是区域的权威来源。这里走话题而不是 Trigger 服务，因为需要带参数；失败只记日志，
        不像 cmd_* 那样有调用方等返回值——App 侧想知道结果，应改走 rs_app_bridge 封装的 HTTP
        接口（由它在发布话题后轮询 coverage/state 或等 /job_state 变化）。
        """
        try:
            req = json.loads(msg.data)
            points = req.get('points')
            if not isinstance(points, list):
                raise ValueError('points 字段缺失或不是列表')
        except (ValueError, TypeError) as e:
            self.get_logger().warning(f'/selected_region_points 报文无法解析，已忽略: {msg.data!r} ({e})')
            return
        ok, msg_text = self.cmd_set_region_points(points)
        self._log(ok, msg_text)

    # ================================================================== variant 方案切换
    def _region_sig(self):
        """当前选区+方案的签名：用于 _slow_tick 判断选区是否已成功规划生效。"""
        return (tuple(tuple(float(v) for v in p) for p in (self.oriented_region_points or []))
                if self.oriented_region_points is not None else None,
                int(self.variant), bool(self.edge_sweep))

    def _publish_variant_applied(self):
        """广播已生效的方案（latched JSON），供 bridge/WS 读取真实值而非硬编码。"""
        self.variant_applied_pub.publish(String(data=json.dumps({
            'variant': self.variant,
            'edge_sweep': self.edge_sweep,
        })))

    def _on_variant(self, msg):
        """收到 /path_variant（Int32）→ 切方案并用当前选区重新规划。

        只订阅、不回发 /path_variant（回发会构成自环），生效回执走独立的
        /coverage/variant_applied；作业进行中拒绝切换；无选区时只记下方案值，
        等下次框选/规划时生效；重规划失败时保留新方案，由 _slow_tick 自动重试。
        """
        v = int(msg.data) % 24
        if v == self.variant:
            self._publish_variant_applied()   # 同值重发：补发回执，供 bridge 重启后读当前值
            return
        if self.state in (RUNNING, PAUSED):
            self.get_logger().warning(
                f'coverage: 作业进行中({self.state})，拒绝切换路径方案到 {v}；请先停止作业')
            self._publish_variant_applied()
            return
        self.variant = v
        if self.region is not None or self.oriented_region_points is not None:
            ok, message = self.cmd_plan()
            if not ok:
                self.get_logger().warning(f'coverage: 方案 {v} 重新规划暂未成功，保留方案等待重试: {message}')
        self._publish_variant_applied()

    def _on_edge_sweep(self, msg):
        """收到 /edge_sweep（Bool）→ 切贴边补扫并用当前选区重新规划。"""
        es = bool(msg.data)
        if es == self.edge_sweep:
            self._publish_variant_applied()
            return
        if self.state in (RUNNING, PAUSED):
            self.get_logger().warning(
                f'coverage: 作业进行中({self.state})，拒绝切换贴边补扫；请先停止作业')
            self._publish_variant_applied()
            return
        self.edge_sweep = es
        if self.region is not None or self.oriented_region_points is not None:
            ok, message = self.cmd_plan()
            if not ok:
                self.get_logger().warning(f'coverage: 贴边补扫切换后重新规划暂未成功，保留设置等待重试: {message}')
        self._publish_variant_applied()

    def _abort_motion(self, requeue):
        if self.ctrl.kind is not None:
            self.get_logger().info(f'_abort_motion: aborting active {self.ctrl.kind} segment (requeue={requeue})')
        if self.ctrl.kind is not None and requeue and self.runner is not None and self.runner.current is not None:
            self.runner.queue.insert(0, self.runner.current)      # 暂停：当前动作恢复后重做
            self.runner.current = None
        self.ctrl.stop()
        self.plan_pending = False
        self.active_seg = None
        self.cmd_pub.publish(Twist())

    # ================================================================== execution
    def _warn_throttled(self, key, msg, interval=2.0):
        now = time.monotonic()
        if now - self._log_throttle.get(key, -interval) < interval:
            return
        self._log_throttle[key] = now
        self.get_logger().warning(msg)

    def _control_tick(self):
        if self.state != RUNNING or self.runner is None:
            return
        pose = self._control_pose(self.ctrl.kind)
        if pose is None:
            if self.ctrl.kind is not None:
                self._warn_throttled('pose_lost',
                                     'control_tick: pose unavailable (IMU/global_pose stale) while segment active, '
                                     'holding still')
            self.cmd_pub.publish(Twist())                        # 定位真丢了：原地等
            self._dr_anchor_v = 0.0
            return
        if self.plan_pending:
            return
        if self.ctrl.kind is None:
            self._next_action(pose)
            return
        v_meas, w_meas = self.fusion.velocity
        meas_ok = self.imu_wall is not None and time.monotonic() - self.imu_wall < self._g('imu_timeout')
        if not meas_ok:
            self.get_logger().debug('control_tick: IMU measurement stale/unavailable, meas_ok=False')
        v, w, st = self.ctrl.update(pose, v_meas, w_meas, 1.0 / self._g('rate'), meas_ok)
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = float(v), float(w)
        self.cmd_pub.publish(cmd)
        # 供下次 global_pose 空档做航位推算：记下实际发出的速度；anchor 只由真实位姿刷新
        self._dr_anchor_v = float(v)
        self.get_logger().debug(f'control_tick: pose={tuple(round(p, 3) for p in pose)} '
                                f'v_meas={v_meas:.3f} w_meas={w_meas:.3f} meas_ok={meas_ok} '
                                f'-> v={v:.3f} w={w:.3f} status={st}')
        if st in (DONE, BLOCKED):
            self.get_logger().info(f'control_tick: segment finished with status={st} (step {self.runner.idx})')
            self.ctrl.stop()
            self.active_seg = None
            prev_idx = self.runner.idx
            self.runner.on_result(st == DONE)
            self.viz_dirty = True
            if self.runner.idx != prev_idx:        # 完成了一个 step → 对齐 segment_planner 的逐段进度播报
                self.get_logger().info(f'control_tick: step advanced {prev_idx} -> {self.runner.idx}')
                self._publish_progress()
                self._save_checkpoint()

    def _next_action(self, pose):
        act = self.runner.next_action(yaw_now=pose[2])
        if act is None:
            self.get_logger().info(f'_next_action: runner exhausted, status={self.runner.status}')
            self._set_state(DONE_S if self.runner.status == 'DONE' else FAILED)
            for line in self.runner.log:
                self.get_logger().warning(line)
            self.cmd_pub.publish(Twist())
            if self.runner.status == 'DONE':
                self._publish_progress(force=True, done=True)
            self.ckpt.clear()                       # 跑完/失败都不再是"可续作的现场"
            return
        self.ctrl.p = self._motion_params()
        if act[0] == 'turn':
            self.get_logger().info(f'_next_action: dispatch turn -> target={math.degrees(act[1]):.1f}deg '
                                   f'(step {self.runner.idx})')
            self.ctrl.start_turn(pose[2], act[1])
        elif act[0] == 'line':
            a = np.array(pose[:2]) if act[3] == 'transit' else np.asarray(act[1], float)
            self.get_logger().info(f'_next_action: dispatch line[{act[3]}] -> a={tuple(round(float(v), 3) for v in a)} '
                                   f'b={tuple(round(float(v), 3) for v in act[2])} (step {self.runner.idx})')
            self.ctrl.start_line(a, act[2])
            self.active_seg = np.array([a, act[2]])
        else:
            self.get_logger().info(f'_next_action: dispatch plan[{act[3] if len(act) > 3 else "?"}] '
                                   f'-> goal={tuple(round(float(v), 3) for v in act[1])} (step {self.runner.idx})')
            self._request_path(act[1], act[2])
        self.viz_dirty = True

    def _request_path(self, goal_xy, heading):
        if not self.planner.wait_for_server(timeout_sec=0.5):
            self.get_logger().warning('_request_path: compute_path_to_pose server unavailable')
            self.runner.on_result(False)
            return
        goal = ComputePathToPose.Goal()
        goal.goal = PoseStamped(header=self._header())
        goal.goal.pose.position.x, goal.goal.pose.position.y = float(goal_xy[0]), float(goal_xy[1])
        goal.goal.pose.orientation.z, goal.goal.pose.orientation.w = math.sin(heading / 2), math.cos(heading / 2)
        goal.use_start = False
        goal.planner_id = self._g('planner_id')
        self.plan_pending = True
        self.get_logger().info(f'_request_path: requesting global plan to ({goal_xy[0]:.3f}, {goal_xy[1]:.3f}) '
                               f'heading={math.degrees(heading):.1f}deg')
        self.planner.send_goal_async(goal).add_done_callback(self._on_plan_goal)

    def _on_plan_goal(self, fut):
        gh = fut.result()
        if not gh.accepted:
            self.get_logger().warning('_on_plan_goal: global planner goal rejected')
            self._on_path(None)
            return

        def _done(f):
            res = f.result()
            if res.status != GoalStatus.STATUS_SUCCEEDED:
                self.get_logger().warning(f'_on_plan_goal: global planner goal finished with status={res.status}')
            self._on_path(res.result.path if res.status == GoalStatus.STATUS_SUCCEEDED else None)

        gh.get_result_async().add_done_callback(_done)

    def _on_path(self, path):
        if not self.plan_pending:
            self.get_logger().debug('_on_path: late result ignored (paused/stopped meanwhile)')
            return                                               # 暂停/停止后迟到的结果
        self.plan_pending = False
        if path is None or not path.poses:
            self.get_logger().warning('global planner failed, retry')
            self.runner.on_result(False)
            return
        pts = np.array([[p.pose.position.x, p.pose.position.y] for p in path.poses])
        grid = GridView.from_msg(self.costmap, self._g('lethal_cost')) if self.costmap is not None else None
        pts = simplify_path(pts, grid, self._g('path_min_segment'))
        self.get_logger().info(f'_on_path: global plan received, {len(path.poses)} poses simplified to {len(pts)} points')
        self.runner.on_result(True, path=pts)
        self.viz_dirty = True

    def _rejoin(self, a, b):
        if self.costmap is None:
            return None
        pose = self._pose()
        grid = GridView.from_msg(self.costmap, self._g('lethal_cost'))
        return find_rejoin(a, b, pose[:2] if pose else None, grid, self._g('rejoin_clear'))

    # ================================================================== segment_planner 对齐：进度/断点
    def _segment_count(self) -> int:
        """本次规划的总段数：每段（sweep/transit）一段，开头进段不算（0-based 段号末值+1）。

        与 segment_start_labels / seg_range_to_steps 完全同口径（2026-12-19 与参考项目
        segment_planner 对齐）：段号 = step 索引 - 进段数。旧 CoveragePlanner 回退路径
        没有进出标记，退化为 step 数。
        """
        if self.plan is None:
            return 0
        steps = list(getattr(self.plan, 'steps', None) or [])
        if not steps:
            return int(self.plan.stats.get('segment_count', 0))
        # 段0 映射到的 step 索引 = 进段数（见 seg_range_to_steps(plan, 0)）。
        lead = seg_range_to_steps(self.plan, 0)[0]
        return max(0, len(steps) - lead)

    def _publish_progress(self, force=False, done=False):
        """广播 /segment_progress（对齐 segment_planner 的 "N/M 已完成X%" 格式）。

        force: cmd_start 刚起步、或全部完成时，不受 runner 为 None 限制，立即发一次。
        done:  全部完成时报"满"（分子=分母），与 segment_planner._complete_job_if_done 的
               处理一致——即便区间执行时 idx 实际小于 total，也报 100%，避免 App 卡在未完成态。
        """
        if self.runner is None and not force:
            return
        # 分母口径对齐参考项目 segment_planner：是「末段号」= 总段数-1，不是 step 数。
        # App 的 GrinderUtils.parseSegmentProgress 读 N/M 后算「剩余 M-N 段」，
        # 用 step 数会把进度放大/错位（2026-12-15 弹窗总段数 "--" 的同源问题）。
        n_seg = self._segment_count()
        total = max(0, n_seg - 1)
        step_idx = 0 if self.runner is None else self.runner.idx
        cur = total if done else self._step_to_segment(step_idx)
        cur = min(cur, total)
        pct = 100 if done else int(round(100 * cur / total)) if total > 0 else 0
        self.segment_progress_pub.publish(String(data=f'{cur}/{total} 已完成{pct}%'))

    def _step_to_segment(self, step_idx: int) -> int:
        """runner 的 step 索引 → App 段号（step 级，进段不算，0-based）。

        与 seg_range_to_steps 互逆：段号 = step 索引 - 进段数。
        """
        if self.plan is None:
            return 0
        steps = list(getattr(self.plan, 'steps', None) or [])
        if not steps:
            return max(0, int(step_idx))
        lead = seg_range_to_steps(self.plan, 0)[0]
        return max(0, min(int(step_idx), len(steps) - 1) - lead)

    def _plan_signature_for(self, region):
        """region + 影响 steps 结果的规划参数做个轻量签名，用于断点恢复前校验现场是否还对得上。

        region 统一转成 OrientedRect 再取规整参数签名——轴对齐四元组和 App 传的带朝向
        矩形顶点都能算出一致、可比较的签名，不假设 region 是哪种具体形状。
        不保证完全防呆（地图热重载后 steps 仍可能变化），只挡最常见的误用：恢复时区域/参数
        与断点落盘时已经不同，那就不该假装"续作"，宁可放弃恢复、让用户重新框选确认。
        """
        if region is None:
            return None
        rect = as_oriented_rect(region)
        rect_sig = (round(rect.origin[0], 3), round(rect.origin[1], 3),
                   round(rect.u[0], 4), round(rect.u[1], 4),
                   round(rect.a_min, 3), round(rect.a_max, 3),
                   round(rect.b_min, 3), round(rect.b_max, 3))
        return (rect_sig,
                tuple(round(float(self._g('plan.' + k)), 4) if not isinstance(self._g('plan.' + k), (list, tuple))
                      else tuple(self._g('plan.' + k)) for k in PLAN_KEYS),
                # 方案/贴边补扫/规划引擎变了 → steps 全变，断点不可续。
                int(self.variant), bool(self.edge_sweep), bool(self._g('plan.use_variant_planner')),
                normalize_engine(self._g('plan.planner_engine')))


    def _save_checkpoint(self, force=False):
        """落盘当前作业现场（对齐 segment_planner._save_checkpoint），只在真的有计划/区域时存。

        不存 steps 本身：CoveragePlanner.plan() 是确定性的，重启后用同一 region + plan 参数
        重算即可还原出一致的 steps，断点只需要 region + idx + idx_to。
        """
        if self.plan is None or self.region is None:
            return
        if self.state not in (RUNNING, PAUSED):
            return
        idx = self.runner.idx if self.runner is not None else 0
        idx_to = self.runner.idx_to if self.runner is not None else -1
        # region 落盘成统一的"顶点列表"（JSON 可序列化），不保留原始形状（四元组还是顶点列表）——
        # 恢复时一律按 4 顶点处理，OrientedRect 对轴对齐矩形同样能正确还原，不丢信息。
        region_points = [list(p) for p in as_oriented_rect(self.region).corners()]
        self.ckpt.save({
            'region': region_points,
            'plan_sig': self._plan_signature_for(self.region),
            'idx': int(idx),
            'idx_to': int(idx_to),
        }, force=force)

    def _try_restore_checkpoint(self):
        """节点启动时读断点：只恢复到 PAUSED 等用户确认，不自动 cov start（与
        segment_planner._restore_checkpoint 的"断电恢复不自动起步"原则一致）。

        重算 steps 需要 /map 和（框选用的）region——这两者在构造函数阶段还没来得及订阅到，
        这里只是把断点数据暂存在 self._restore_*，真正重新 cmd_plan 延后到地图到达后、
        由用户在 App 侧触发"继续上次作业"时完成（即 cmd_resume，见下）。
        """
        ck = self.ckpt.load()
        if not isinstance(ck, dict) or not ck.get('region'):
            return
        self._restore_region = tuple(ck['region'])
        self._restore_plan_sig = ck.get('plan_sig')
        self._restore_idx = int(ck.get('idx', 0) or 0)
        self._restore_idx_to = int(ck.get('idx_to', -1) or -1)
        self.get_logger().info(
            f'检测到未完成的作业断点（区域 {self._restore_region}，step {self._restore_idx}），'
            f'等待 `cov resume` 确认续作或 `cov clear_region` 放弃')

    # ================================================================== slow tick
    def _slow_tick(self):
        # 选区/方案已变更但当时 /map 或 /global_pose 未就绪 → 资源到位后自动补规划。
        # App 常先框选/切方案、后等定位，避免表现为「选了区域和方案却没自动规划」。
        if (self.oriented_region_points is not None                 # 仅 App 选区路径，clear 后不自动重规划
                and self._region_sig() != self._applied_region_sig
                and self.state not in (RUNNING, PAUSED)
                and self.map is not None and self._pose() is not None
                and time.monotonic() >= self._plan_retry_at):
            self._plan_retry_at = time.monotonic() + 1.0     # 失败也最多 1Hz 重试
            ok, message = self.cmd_plan()
            if ok:
                self.get_logger().info(f'延迟自动规划完成（选区/方案已生效）: {message}')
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
