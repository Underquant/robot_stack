#!/usr/bin/env python3
"""
分段路径发布节点 — 覆盖路径逐段发布。
收到区域 → 生成牛耕路径 → 拆成相邻点对 → 插值 → 逐段发布。
段推进由执行端 path_follower 的 /segment_done 驱动; /odom_base 用于校验到位精度。

移植自车机 hl_ws/src/boustrophedon_navigation/boustrophedon_navigation/segment_planner.py
(2026-09-06)。依赖改为包内相对导入(robot_actions.path_planner)。
注: odom 话题由原版的 '/Odometry' 修正为 '/odom_base'(见 protocol.TOPIC_ODOM) —
对接手册明确"后端只认 /odom_base", 原话题名在车机上无人发布, 该订阅此前从未收到数据。
"""

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped, PolygonStamped, Point
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import Bool
import numpy as np
# cv2 与 map_store / plan_grid 保持同一约定: 可选依赖, 缺失时相关步骤降级而不是整包起不来
# (唯一用途是 _region_block_mask 的连通分量与腐蚀, 见那里的降级分支)
try:
    import cv2
except ImportError:
    cv2 = None
import math
import os
import sys
import threading
import time
from nav_msgs.msg import Odometry
from std_msgs.msg import String, Int32
from .path_planner import (Coordinateself, DetourTrimmer,
                           compact_collinear_points,
                           compact_obstacle_detours, densify_segment,
                           inflate_mask, path_crossing_pairs, plan_axial_route,
                           plan_free_route, repair_self_crossings, world_to_px)
from .plan_detour import _line_is_clear
# 统一前后端 PGM → 占据栅格的转换逻辑（trinary 严格三值化: v==0→障碍, v>=250→空闲, 其他→未知）
# 与 App 端 /map/nav 接口同口径, 且与 nav_server 点选导航共用同一份实现
from .map_store import (load_forbidden_mask, load_occupancy, map_mtime)
# 地图状态(字段/订阅/热重载/规划掩码重建)与 nav_server 共用, 见 map_state.MapStateMixin
from .map_state import MapStateMixin
from . import paths
from .atomic_io import atomic_write_json
from .json_codec import loads_object, read_json_file
from .protocol import (LATCHED_QOS, TOPIC_JOB_SEG_RANGE, TOPIC_JOB_STATE,
                       TOPIC_SELECTED_REGION, TOPIC_GLOBAL_PATH, TOPIC_FULL_PATH,
                       TOPIC_SEGMENT_LABELS, TOPIC_SEGMENT_PROGRESS, TOPIC_SEGMENT_DONE,
                       TOPIC_ODOM, TOPIC_MASTER_CMD,
                       TOPIC_PATH_VARIANT, TOPIC_EDGE_SWEEP)
# 覆盖路径几何辅助（2026-09-13 从本文件拆出，见 coverage_geom.py）
from .coverage_geom import (_gen_edge_sweep, _pad_quad, _polygon_mask,
                            _quad_axes, _quad_for_s_rote, _region_corners,
                            _s_rote_world, collapse_short_connector_chains)
# warn/error 必须走 sb_ros_log 固定调用点: 本包部署时经 Cython 编译为 .so,
# 同一 Cython 函数内 info() 之后再 warn() 会被 rclpy 判为"调用点严重度变化"抛
# ValueError 并打断回调 (2026-09-11 实测, 详见 sb_ros_log/log.py 说明)
from sb_ros_log.log import log_warn, log_error


# ─────────────────────────── 路径方案几何辅助 ───────────────────────────
# variant 0~23（与 sbRos/utils/grinder_utils.py、前端 RobotVariantPreviewView 一致）:
#   0~7   弓字形        v%4=起点角(0左下 1右下 2右上 3左上), v<4 横向 / v>=4 纵向
#   8~15  螺旋          v%4=起点角, v<12 外圈→内圈 / v>=12 内圈→外圈(该角收尾)
#   16~23 错位交错光栅   v%4=起点角, v<20 横向 / v>=20 纵向, 行距减半(50% 重叠)
# 另: /edge_sweep(贴边补扫开关, Bool) 开启时, 主路径末尾追加一圈沿边界内缩 w/2 的
#     闭合补扫, 补掉圆形磨盘盖不到的方形角与弓字端边缺口。与 app/services/sim_data.py
#     同名开关行为一致。

# 作业断点文件: 整机断电/重启后据此恢复现场("开机接着走")。
# 本节点的段/进度/选区全是内存值, 断电即丢, 而 path_follower 重启后也回到初始态 ——
# 没有这份断点, "继续作业"就无从谈起。与续打进度(progress.json, region_server 的另一条
# 协议)**同目录**: 落数据面 dir_data(默认 ~/sb/v2.0/data) —— 改前散在 ~/map/(用户家目录
# 根下, 不在部署布局表 / 持久化名单 / 卸载清单里, 无归属易被清掉)。见 paths.state_path()。
_CHECKPOINT_FILE = (os.environ.get('JOB_CHECKPOINT_FILE')
                    or paths.state_path('job_checkpoint.json'))
_CHECKPOINT_MIN_INTERVAL = 2.0   # 断点落盘节流(秒)


class SegmentPlanner(Node, MapStateMixin):
    """分段路径发布器 — 去掉 A*，逐段插值发布"""

    def __init__(self):
        super().__init__('segment_planner')

        # 不再强制 use_sim_time=True: 车机上没有任何 /clock 发布者, 强制仿真时间会把
        # 本节点时钟冻在 0, 导致 Path/Marker 的 stamp 恒为 0。改为沿用外部传入值
        # (launch/--ros-args), 缺省即 rclpy 内建的 False(系统时间)。

        # 地图路径(由 loc_server 切换地图 0x1407 时下发) + 车宽/工作宽(0x1507):
        # 字段、订阅与掩码重建都在 map_state.MapStateMixin —— 与 nav_server 点选导航
        # 是同一份口径(工作宽同时决定行距, 行距在下次生成路径时被读取)
        self._init_map_state()
        self._init_map_subscriptions()
        self.create_subscription(Int32, TOPIC_PATH_VARIANT, self._variant_cb, 10)
        self.create_subscription(Bool, TOPIC_EDGE_SWEEP, self._edge_sweep_cb, 10)

        self.declare_parameter('path_point_density', 0.1)
        self.PATH_POINT_DENSITY = float(self.get_parameter('path_point_density').value)

        self.declare_parameter('segment_reach_threshold', 0.10)
        self.SEGMENT_REACH_THRESHOLD = float(
            self.get_parameter('segment_reach_threshold').value)

        # 进段（机器人当前位置 → 作业起点）规划阈值: 距离不超过它就认为"已在起点"
        # 不再规划进段。须与执行端 path_follower 的 go_to_start_dist_m 保持一致 ——
        # 比它小则执行端会为一段几厘米的"进段"进入 GO_TURN/GO_DRIVE 状态机(先原地
        # 慢转再直线走), 比它大则会漏掉一小段本该规划的接近路径。
        self.declare_parameter('approach_min_dist_m', 0.30)
        self.APPROACH_MIN_DIST = float(self.get_parameter('approach_min_dist_m').value)

        # 碎片段门槛 = 行距 × 该倍数 (见 _coverage_geometry)。每次生成路径时实时读取,
        # 现场可 `ros2 param set /segment_planner short_run_ratio <倍数>` 调完再框选
        # 区域/切方案即生效 —— 不必重启节点, 更不必重新部署(部署要走 Cython 编译)。
        #   1.0 (默认) = 只要空隙够磨一道就接进去: 绕行被拆碎、总里程略长, 空隙不漏磨
        #   2.0        = 窄空隙并进相邻障碍带, 合成一次大绕行: 里程略短, 但空隙漏磨
        #   0          = 门槛压到 0.2m 下限, 基本不过滤 (1~2 格宽的封闭碎片仍会滤掉)
        self.declare_parameter('short_run_ratio', 1.0)

        # 绕行碎段合并容差(米), 见 plan_detour._flush / _merge_one: 定稿前把"偏离原
        # 折线不超过该值、且直线过去不穿障"的浅折点删掉, 减少凹角/窄通道里成串的
        # 微台阶(每个折点都是一个独立段 + 执行端一次"到点转向")。
        #   0.10 (默认) = 约 2 格, 远小于磨盘半径, 覆盖无损失
        #   0           = 关闭, 退回旧行为(只折叠严格共线的点)
        # 每次生成路径时实时读取, 现场可 ros2 param set 后重新框选/切方案即生效。
        self.declare_parameter('detour_merge_tol_m', 0.10)

        # 选区边界内缩量 = 覆盖路径(车体中心轨迹)离框选区域 4 边的最小距离, 见
        # _region_block_mask。自动档取 **半个作业宽**(磨盘半径), 让末行的磨盘边缘
        # 正好扫到选区边界, 覆盖不漏。
        #   -1 (默认) = 自动: 半个作业宽 (工作宽 2.0 → 1.0m)
        #    0        = 不内缩(旧行为): 路径可一路贴到选区边上(实测最近 1.9cm)
        #   >0        = 显式指定内缩量(m)
        # ⚠ 自动档**刻意不复用安全半径 clearance_r**(= max(车宽, 工作宽)×0.8 = 2.0m)。
        # 2026-09-29 现场: 9.91m × 4.86m 的窄选区四面各缩 2.0m 后只剩 0.86m 宽的带,
        # 排不出 2.0m 行距的任何一行 → "避障裁剪后路径为空" → 方案生成失败、App 不显示
        # 路径。真实障碍由 obstacle_mask 的膨胀兜住, 选区边界只是用户框选(未必是墙),
        # 车体略探出无碰撞风险。现场嫌短就调小, 每次生成路径时实时读取。
        self.declare_parameter('region_edge_margin', -1.0)

        self.selected_region_polygon = None
        self.selected_region_polygon_point = None
        # True = 当前是"不框选区域, 整张地图"模式 (收到空多边形进入),
        # 路径区域取已探明空闲栅格的包围盒; 改图热重载后需重算该包围盒
        self.region_is_whole_map = False
        self.whole_map_polygon_point = None
        # 框选区域栅格掩码缓存: (多边形+地图参数) 未变时复用, 避免切方案反复光栅化大图
        self._region_mask_key = None
        self._region_mask_val = None
        # 连接判据用的"软"掩码(选区外最外一圈算可通行), 见 _region_block_mask
        self._region_connect_val = None
        # 浅折点合并用的"软"掩码(障碍不按安全半径膨胀), 见 _region_chord_mask
        self._region_chord_val = None

        # 分段状态
        self.segments = []          # 所有段：[段号][插值后的世界坐标点列表]
        self.last_path_px = []      # 最近一次生成的完整路径(世界坐标, 米), 供同值重发
        self.current_seg_idx = 0    # 当前段索引
        self.publishing = False     # 作业是否在跑(由 /master_panel/cmd 的 start/stop 控制)
        self.variant = 0            # 路径方案 0~23（见文件头方案表）
        self.edge_sweep = False     # 贴边补扫开关（/edge_sweep）

        # ── 增量滚动规划 ────────────────────────────────────────────────
        # 覆盖路径的避障绕行对每一段是局部的(段与段之间没有依赖), 没有理由算完整条才
        # 下发: 框选/切方案时同步只算"够机器人起步"的一个窗口就发第 0 段, 其余在后台
        # 线程继续补齐 —— 全图模式下整条要二十几秒, 一次性算完机器人只能干等。
        # 内核是 path_planner.DetourTrimmer(可续算 + 定稿点单调增长)。
        self.PLAN_FIRST_WINDOW_S = 4.0      # 首个窗口的软上限(有段可发就到点收手)
        self.PLAN_FIRST_WINDOW_MAX_S = 10.0  # 首个窗口硬上限(还凑不出路径就拒绝下发)
        self.PLAN_FIRST_SLICE_S = 0.2       # 首窗按小时间片推进, 好"够起步就停"
        self.PLAN_FIRST_MIN_LEN_M = 6.0     # 首窗先攒够的起步余量(米): 约一行, 免得机器人
                                            # 走完首段就停下来等后台(后台算得快, 6m 足够)
        self.PLAN_TICK_S = 0.2             # 后台每次推进的时间片
        self.PLAN_TICK_SLEEP_S = 0.02      # 片间让出 GIL, 别把 ROS 回调饿死
        self.PLAN_PUBLISH_S = 1.0          # /full_path + 段标签的重发节流
        self._plan_lock = threading.Lock()
        self._plan_gen = 0            # 规划代次: 新规划让旧后台线程自行退出(停止只暂停, 不换代次)
        self._trimmer = None          # 当前增量裁剪器(后台线程只写它, 主线程只读计数)
        self._plan_done = True        # True = 当前没有在跑的规划
        self._plan_paused = False     # 停止作业(0x1504)后暂停而非丢弃: 再次开始接着补齐剩余段
        self._plan_error = None       # 后台线程异常, 由 _plan_tick 在主线程记录
        self._plan_tail = []          # 算完后补发的收尾点(通常 0~1 个)
        self._pending_pts = []        # 后台算出、待主线程接进路径的点
        self._planned_px = []         # 已接进路径的避障后拐点(单调增长); 即 /full_path 的全部内容
        self._seg_src = None          # 增量拆段时"下一段的起点"
        self._seg_awaiting = False    # 段已走完但规划没补齐下一段 → 挂在 _plan_tick
        self._plan_start_t = 0.0
        self._first_window_t = 0.0    # 首个窗口实测耗时(仅日志用, 便于排查同步卡顿)
        self._last_publish_t = 0.0    # /full_path + 段标签的上次重发时刻(节流)
        self._progress_hi = -1        # 已报出的最高百分比(增量下 total 会变, 保证不倒退)
        self._ckpt_t = 0.0            # 作业断点上次落盘时刻(节流)

        # ── 段范围（App「确定开始」对话框选的 第 N 段 ~ 第 M 段）────────────
        # 作业的"起始段"就是 current_seg_idx(改它即可), 这里只需额外记住"结束段";
        # _seg_to < 0 = 不限制, 一路走到全部段结束(与加本功能之前的行为完全一致)。
        self._seg_to = -1
        # region_server 在发 /master_panel/cmd=start 之前先发 /job_seg_range,
        # 本节点先暂存、由 start 那一拍消费 —— 范围是"本次作业"的属性, 必须与使能同拍落定
        self._pending_seg_range = None
        self._seg_range_t = 0.0
        # 本次作业被 start 受理的时刻: 段范围晚于 start 到达时靠它判断"是不是这一拍的"
        # (两个话题 = 两个 DDS writer, 跨话题不保证顺序, 见 _seg_range_cb)
        self._job_start_t = 0.0
        # 进段(机器人当前位置 → 本次起始段起点): 段范围把起点跳到第 N 段时, 执行端手上
        # 只有第 N 段这一条直线, 会从当前位置直接"斜插上线" —— 中间横穿未磨区。这里用手上
        # 的 obstacle_mask 先规划一条进段路线(plan_axial_route, **直线优先、有障碍才绕**),
        # 拆成相邻点对暂存, 由 start 那一拍起逐段发布: 与覆盖段同一条 /global_path、
        # 同一条 /segment_done 推进链路, 执行端零改动。
        self._approach_segs = []      # 待发的进段点对(点列), 空 = 无进段
        self._approach_active = False  # 本次作业是否正处于"走去起点"阶段
        # 断电恢复: 断点是在进段途中落的(尚未开始走当前作业段)。起点重建要等 start 那一拍
        # 才有地图/位姿, 故恢复时只记标志, 由 _master_cmd_cb 按当前位姿重规划进段。
        self._resume_approach_pending = False

        # 磨盘(VFD)开关不归本节点: 开/关都在 region_server —— 受理"开始作业"那一拍就开
        # (不等车走到作业段起点), 收尾时关(见 protocol.TOPIC_VFD_STATUS / _set_vfd)。
        # 本节点只管路径与进段, 不再碰 /vfd/status。

        self.path_pub = self.create_publisher(Path, TOPIC_GLOBAL_PATH, 10)
        self.full_path_pub = self.create_publisher(Marker, TOPIC_FULL_PATH, 10)
        self.segment_labels_pub = self.create_publisher(MarkerArray, TOPIC_SEGMENT_LABELS, 10)
        self.progress_pub = self.create_publisher(String, TOPIC_SEGMENT_PROGRESS, 10)
        # 作业状态广播 (idle/ready/running/paused): 后端/App 据此区分"停止后可续"与
        # "从未开始/已作废"。TRANSIENT_LOCAL 让后加入的订阅者(后端重启/部署)也能拿到
        # 当前值, 否则后端只能靠猜, 暂停态会长时间显示错误。
        self.job_state_pub = self.create_publisher(
            String, TOPIC_JOB_STATE, LATCHED_QOS)
        self._job_state = ""

        # 所有 ROS 发布都在主线程(执行器)做, 后台线程只算: 见 _plan_tick。
        # 定时器在所有发布者建好之后再起, 避免回调先于 __init__ 末尾跑到。
        self.create_timer(0.1, self._plan_tick)

        self.create_subscription(PolygonStamped, TOPIC_SELECTED_REGION,
                                 self.region_callback, 10)
        self.robot_x = None; self.robot_y = None; self.robot_yaw = None
        self.create_subscription(Odometry, TOPIC_ODOM, self.odom_callback, 10)
        self.create_subscription(String, TOPIC_SEGMENT_DONE, self.segment_done_callback, 10)
        # 作业停止信号 (region_server 0x1504 停止作业 → TOPIC_MASTER_CMD="stop")。
        # 收到后复位逐段发布状态, 否则作业中断后 publishing 永久为 True,
        # 无法再切换路径方案 / 重新框选区域。
        self.create_subscription(String, TOPIC_MASTER_CMD, self._master_cmd_cb, 10)
        # 段范围（App「确定开始」对话框）: region_server 在 start 之前发, 见 TOPIC_JOB_SEG_RANGE
        self.create_subscription(String, TOPIC_JOB_SEG_RANGE, self._seg_range_cb, 10)

        # 发布者/订阅者/定时器都建好之后再读断点: 恢复现场要发 /full_path、/segment_progress
        # 与 /job_state, 早于发布者创建会丢消息
        self._restore_checkpoint()

        self.get_logger().info("分段路径发布器准备就绪，等待地图路径...")

    # ============================================================
    # 地图加载
    # ============================================================
    def _reload_map(self):
        """载图动作(MapStateMixin 的 _reload_map 钩子): PGM/YAML → 障碍栅格 → 规划掩码

        与 nav_server 的差别: 这里加载失败要向上抛(作业路径规划拿不到地图必须显式失败,
        不能像点选导航那样退回直连), 且载图后要重算全图模式的包围盒。
        热重载判据/掩码重建/订阅等公共部分见 map_state.MapStateMixin。
        """
        was_loaded = self.map_loaded
        try:
            self.get_logger().info(f"加载地图: {self.MAP_FILE}")
            # ── PGM → 占据栅格（与 App /map/nav 接口统一走 pgm_to_occupancy） ──
            # 避免手写 img<50 阈值与 App 端 trinary 三值化不一致，
            # 造成 Android 显示层看到障碍的位置、segment_planner 却判为空闲。
            # 加载器已抽到 map_store（nav_server 点选导航接规划后要同一份地图）
            occ_map, self.map_origin, self.map_resolution = load_occupancy(
                self.MAP_FILE, self.YAML_FILE)
            self.get_logger().info(
                f"分辨率: {self.map_resolution}, 原点: {self.map_origin}")

            obstacle_mask = (occ_map == 100)           # 与 App pgm_to_occupancy 完全对齐
            # 分区障碍区(「禁区」, type=FORBIDDEN)并入障碍掩码: 覆盖路径裁剪、A* 绕行、
            # 进段规划都用 self.obstacle_mask 这一份, 合并后障碍区与地图障碍一样被绕开。
            # 分区其余类型(工作区/充电区/停车区/自定义)只是业务标注, 不挡路。
            # 数据源是 map.pgm 同目录的 map_areas.json(App 分区接口写盘)。
            forbidden_mask, forbidden_n = load_forbidden_mask(
                self.MAP_FILE, self.map_origin, self.map_resolution, occ_map.shape)
            if forbidden_mask is not None:
                obstacle_mask = obstacle_mask | forbidden_mask
            self.base_obstacle_mask = obstacle_mask
            # 规划用掩码 = 上面的原始掩码按车宽/工作宽膨胀(见 _update_plan_mask)
            self._update_plan_mask()
            self.map_loaded = True
            self._map_reloaded = bool(
                was_loaded and self.selected_region_polygon_point is not None)
            self._map_mtime = map_mtime(self.MAP_FILE, self.YAML_FILE)
            self.whole_map_polygon_point = self._compute_whole_map_polygon(occ_map)
            forbidden_cells = 0 if forbidden_mask is None else int(forbidden_mask.sum())
            self.get_logger().info(
                f"地图加载完成 (统一阈值: obstacle={int(obstacle_mask.sum())}, "
                f"其中分区障碍区 {forbidden_n} 个/{forbidden_cells} 格, "
                # 未知在 int8 里是 -1 (栅格由 0/100/255 的 uint8 视图而来, 见 map_store)
                f"free={int((occ_map == 0).sum())}, unknown={int((occ_map == -1).sum())})")
            self.get_logger().info(
                f"避障安全半径 {self.clearance_r:.3f}m "
                f"(车宽 {self.ROBOT_WIDTH:.2f} / 工作宽 {self.WORKING_WIDTH:.2f} 取大半), "
                f"膨胀后不可通行 {int(self.obstacle_mask.sum())} 格")
        except Exception as e:
            log_error(self, f"加载地图时出错: {str(e)}")
            raise

    def _invalidate_mask_caches(self):
        """规划掩码重建后作废本节点的区域裁剪掩码缓存(MapStateMixin 的钩子)

        其 key 只含多边形与地图尺寸, 不随车宽/工作宽变; 不作废则新掩码要等下次重新
        框选才生效。
        """
        self._region_mask_key = None
        self._region_mask_val = None
        self._region_connect_val = None
        self._region_chord_val = None
        self._map_reloaded = False

    def _on_plan_geometry_changed(self):
        """车宽/工作宽变更 → 已生成的路径几何作废, 按新值重算(MapStateMixin 的钩子)

        宽度不只影响掩码: WORKING_WIDTH 同时是牛耕行距(_coverage_geometry 的 width)、
        选区边界内缩量(宽度/2)与短段吸并阈值; 它与车宽一起决定避障安全半径。0x1507
        原先只重建掩码, 行距要等下次框选/切方案才生效 —— App 上的表现就是"改了工作
        宽度, 地图上的路径一点没变"。这里直接重算, 让"选路径前调宽度"立刻看到新路径。

        作业进行中不重算(与 _variant_cb 同一理由): 新路径与已完成进度没有对应关系。
        """
        if self.publishing or not self.map_loaded:
            return
        if self._job_state == "paused":
            # 暂停中(含断电恢复待确认)不改路径: 续作依赖原路径与原段号, 重算会把
            # current_seg_idx 归零并删断点。App 每次开始/继续都会补推宽度, 节点重启后
            # 内存值回到默认(2.0/2.5), 与 App 配置值不同必然触发 —— 不拦就会"继续作业"
            # 却从第 0 段重跑。宽度变更待作业结束(结束作业/自然跑完)后再生效。
            log_warn(self, "作业暂停中, 车宽/工作宽变更暂不重算路径(继续作业仍按断点原路径)")
            return
        if self.selected_region_polygon_point is None:
            return
        self.get_logger().info(
            f"车宽/工作宽变更(车宽 {self.ROBOT_WIDTH:.2f} / 工作宽 {self.WORKING_WIDTH:.2f})"
            f", 按新值重算路径")
        if not self._regenerate_path():
            log_error(self, "车宽/工作宽变更后重生成路径失败, 保留原路径")

    def _compute_whole_map_polygon(self, occ_map):
        """全图模式的作业区域 = 已探明空闲栅格(occ==0)包围盒的世界坐标四角。

        牛耕路径只认区域包围盒 (_coverage_geometry 内 _region_corners),
        盒内落墙/障碍的行由 DetourTrimmer 增量裁掉, 故无需精确
        轮廓; 用空闲栅格极值即可, 且天然不扫未探明(unknown)区域。
        返回 [(wx, wy) × 4] (米); 无空闲栅格时返回 None。
        """
        try:
            free = (occ_map == 0)
            if not free.any():
                return None
            rows = np.where(free.any(axis=1))[0]
            cols = np.where(free.any(axis=0))[0]
            r_min, r_max = int(rows[0]), int(rows[-1])
            c_min, c_max = int(cols[0]), int(cols[-1])
            ox, oy = self.map_origin[0], self.map_origin[1]
            res = self.map_resolution
            h = occ_map.shape[0]

            def wxy(col, row):
                return (ox + col * res, oy + (h - 1 - row) * res)

            # 左下, 右下, 右上, 左上 (顺序无关, _region_corners 会归一化)
            return [wxy(c_min, r_max), wxy(c_max, r_max),
                    wxy(c_max, r_min), wxy(c_min, r_min)]
        except Exception:
            return None

    # ============================================================
    # 里程计 + 段完成
    # ============================================================
    def odom_callback(self, msg):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.robot_yaw = math.atan2(2*(q.w*q.z + q.x*q.y),
                                    1 - 2*(q.y*q.y + q.z*q.z))

    def segment_done_callback(self, msg):
        """收到 /segment_done 话题 → 发布下一段

        增量规划下"下一段"可能还没算出来: 这时只能挂起(_seg_awaiting), 等 _plan_tick
        在后台补齐后自动续发 —— 绝不能在没段可发时判"全部段发布完成", 否则机器人刚
        走完已规划的部分就会被当成作业完成(进度直接跳 100%, region_server 据此结束作业)。

        段范围(第 N 段 ~ 第 M 段)下的"还有没有下一段"改看 _seg_end(): 走到第 M 段即本次
        作业结束, 不再等后台补齐剩余段(用户就是要求只跑这一段区间)。
        """
        if not self.publishing:
            return
        # 进段阶段: 执行端每走完一条进段也会回一次 /segment_done —— 那不是"作业段走完",
        # 不能推进段号(否则进段会把本该作业的段白白消费掉), 只接力发下一条进段,
        # 最后一条走完时由 _publish_approach_segment 发布第 current_seg_idx 段本身。
        if self._approach_active:
            self._publish_approach_segment()
            return
        # 本次作业要发布的段是 0.._seg_end()(= 段范围上限, 无范围时就是最后一段)
        limit = self._seg_end() + 1
        if self.current_seg_idx >= limit:
            # 已下发的段全走完了(重复的完成信号也会走到这): 未限范围时规划还在补就挂起,
            # 否则判定作业完成
            if self._plan_active() and self._seg_to < 0:
                self._seg_awaiting = True
            else:
                self._complete_job_if_done()
            return
        self._check_segment_reach()
        self.current_seg_idx += 1
        if self.current_seg_idx < limit:
            self.get_logger().info(
                f"收到完成信号，发布段 {self.current_seg_idx}/{len(self.segments)-1}")
            self._publish_segment(self.current_seg_idx)
        elif self._plan_active() and self._seg_to < 0:
            self._seg_awaiting = True
            self.get_logger().info(
                f"段 {self.current_seg_idx - 1} 已走完, 等待后台规划补齐下一段...")
        else:
            self._complete_job_if_done()

    def _complete_job_if_done(self):
        """规划已收尾且所有段都走完 → 补发 100% 完成并复位 publishing

        region_server._watch_job 以 "N/M 已完成 100%" 判定作业完成并 succeed, 不发这
        一条作业就只能等超时(默认 7200s)。最后一拍的判定不能只在 /segment_done 里做:
        段走完时后台规划可能还没收尾(见 _seg_awaiting), 那时只能挂起, 收尾后由
        _plan_tick 再补一次判定。
        """
        if not self.publishing or self._seg_awaiting:
            return False
        if self.current_seg_idx < self._seg_end() + 1:
            return False
        if self._plan_active():
            # 段范围只到第 _seg_to 段: 到点即"本次作业完成", 与后台补没补完剩余段无关,
            # 后台还在算就停掉它(白算); 未限范围时仍必须等规划收尾, 否则会漏发末尾段
            if self._seg_to < 0:
                return False
            self._abort_plan()
        self.get_logger().info("全部段发布完成！")
        self.publishing = False
        total = len(self.segments) - 1
        # 这里报"满"(分子=分母)而不是实际段号: region_server._watch_job 与 App 的完成
        # 判定都以 100% + 分子≥分母为准(见 App AutoFragment.detectJobComplete), 段范围
        # 模式下实际段号可能小于 total(如只跑第 20~30 段), 报实际段号会让两端都不认账。
        self.progress_pub.publish(String(data=f"{total}/{total} 已完成 100%"))
        # 自然跑完 → 现场已消费掉, 不再可续
        self._publish_job_state("idle")
        self._clear_checkpoint()
        return True

    def _check_segment_reach(self):
        """用 /odom_base 校验机器人是否真的到达当前段终点 (只告警, 不阻断推进)

        段推进的判据在执行端 path_follower, 本节点不做拦截; 偏差过大说明定位
        漂移或执行端误报, 记录下来便于排查。odom 未就绪时跳过。
        """
        if (self.robot_x is None or self.robot_y is None
                or self.current_seg_idx >= len(self.segments)):
            return
        seg = self.segments[self.current_seg_idx]
        if len(seg) < 2:
            return
        ex, ey = seg[-1][0], seg[-1][1]
        d = math.hypot(self.robot_x - ex, self.robot_y - ey)
        if d > self.SEGMENT_REACH_THRESHOLD:
            log_warn(
                self,
                f"段 {self.current_seg_idx} 到位偏差 {d:.2f}m "
                f"(阈值 {self.SEGMENT_REACH_THRESHOLD:.2f}m): 机器人 "
                f"({self.robot_x:.2f}, {self.robot_y:.2f}) "
                f"vs 段终点 ({ex:.2f}, {ey:.2f})")

    def _publish_job_state(self, s: str):
        """广播作业状态 (值不变不重发, 避免 10Hz 节拍刷话题)"""
        if s == self._job_state:
            return
        self._job_state = s
        self.job_state_pub.publish(String(data=s))

    # ── 段范围（App「确定开始」对话框选的 第 N 段 ~ 第 M 段）────────────
    # 段号一律是**绝对 0-based**(与 /segment_labels 的段标签、/segment_progress 的分子
    # 同口径), 所以"从第 N 段开始"就是改 current_seg_idx, "到第 M 段结束"是 _seg_to。
    _SEG_RANGE_TTL_S = 5.0   # 暂存的范围多久没被 start 消费就作废(防误用到下一次作业)
    # 本次 start 受理后多久内到达的段范围仍算"这一拍的属性"(见 _seg_range_cb 的晚到分支)。
    # 只需覆盖 DDS 投递抖动(实测几十 ms), 不必再大 —— 窗口越宽, "作业中收到范围"这条
    # 防误触安全网被绕过的机会越多。
    _SEG_RANGE_GRACE_S = 3.0

    def _seg_range_cb(self, msg):
        """收到段范围(region_server 在 0x1503 的 start 之前发) → 暂存, 等 start 那一拍消费

        不在回调里直接生效: 范围是"本次作业"的属性, 提前改 current_seg_idx 会打乱正在
        跑的作业(如用户在跑作业时点了另一条下发路径)。

        例外是"晚到的本次范围"(见 _in_seg_range_grace): /job_seg_range 与 /master_panel/cmd
        是**两个话题 = 两个 DDS writer**, 跨话题不保证到达顺序 —— region_server 发完范围
        让位 _SEG_RANGE_LEAD_SEC(50ms) 再发 start, 这个让位在 UDPv4 下仍会不够, 范围晚于
        start 到达(2026-09-24 现场: "收到开始指令"紧跟"作业进行中收到段范围, 已忽略:
        '{"from": 2, "to": -1}"')。此时 start 那一拍已按旧的 current_seg_idx 补发过路径,
        若照旧丢弃, 起始段永远改不了、车照旧往第 0 段走 —— 故本次 start 之后的宽限窗口内
        仍把范围当成同一拍的属性就地受理, 并重发路径。窗口之外的(作业真在跑)仍一律丢弃。
        """
        try:
            req = loads_object(msg.data)
            seg_from = int(req.get("from", 0))
            seg_to = int(req.get("to", -1))
        except Exception:
            log_warn(self, f"段范围报文无法解析, 已忽略: {msg.data!r}")
            return
        if self.publishing:
            if not self._in_seg_range_grace():
                log_warn(self, f"作业进行中收到段范围, 已忽略: {msg.data!r}")
                return
            self.get_logger().info(
                f"段范围晚于开始指令 "
                f"{time.monotonic() - self._job_start_t:.2f}s 到达, 按本次作业受理")
            before = self.current_seg_idx
            self._apply_seg_range(seg_from, seg_to)
            if self.current_seg_idx == before:
                # 起点没变(与"继续"同值): 不重发 —— 否则会把正在走的进段跳掉一条
                return
            if self._approach_active:
                # 与 start 那一拍的补发同口径: 先发"当前位置 → 新起点"的进段, 走完由
                # segment_done_callback 接力发该段本身(见 __init__ 的 _approach_segs 说明)
                self._publish_approach_segment()
            else:
                self._publish_segment(self.current_seg_idx)
            return
        self._pending_seg_range = (seg_from, seg_to)
        self._seg_range_t = time.monotonic()
        self.get_logger().info(
            f"收到段范围: 第 {seg_from} 段 ~ "
            f"{'末尾' if seg_to < 0 else f'第 {seg_to} 段'}(待开始作业时生效)")

    def _take_pending_seg_range(self):
        """取走暂存的段范围(仅 start 时调用), 取过即清 —— 只在"本次开始"生效一次"""
        rng = self._pending_seg_range
        self._pending_seg_range = None
        if rng is None:
            return None
        if time.monotonic() - self._seg_range_t > self._SEG_RANGE_TTL_S:
            log_warn(self, f"段范围 {rng} 已过期(超过 "
                           f"{self._SEG_RANGE_TTL_S:.0f}s 未开始作业), 已丢弃")
            return None
        return rng

    def _in_seg_range_grace(self) -> bool:
        """本次 start 是否仍在"等段范围"的宽限窗口内(见 _seg_range_cb 的晚到分支)"""
        if self._job_start_t <= 0.0:
            return False        # 本次作业不是由 start 指令起的: 没有可比对的时刻
        return time.monotonic() - self._job_start_t <= self._SEG_RANGE_GRACE_S

    def _apply_seg_range(self, seg_from: int, seg_to: int):
        """把段范围落到本次作业: 起始段直接改当前段, 结束段存起来供完成判定用

        起始段**等于当前段时不动任何状态** —— "继续作业"的默认范围就是这个值, 不能让
        用户点一次继续就把已走进度重置掉(见 _take_pending_seg_range 的调用点)。

        起始段变了还要同时规划"进段"(当前位置 → 新起点): 执行端手上只有第 N 段那条
        直线, 不先走过去就会斜插上线横穿未磨区(见 _plan_approach_to)。
        """
        n = len(self.segments)
        if n <= 0:
            log_warn(self, "收到段范围但当前无路径, 已忽略")
            return
        f = min(max(int(seg_from), 0), n - 1)
        self._seg_to = -1 if int(seg_to) < 0 else min(max(int(seg_to), f), n - 1)
        if f != self.current_seg_idx:
            self.get_logger().info(
                f"段范围生效: 起始段 {self.current_seg_idx} → {f}")
            self.current_seg_idx = f
            self._progress_hi = -1      # 换起点 = 新一轮, 进度按新起点重算
            # 换起点就得先"走过去": 规划 机器人当前位置 → 第 f 段起点 的避障进段。
            # 不规划的话执行端手上只有第 f 段这条直线, 会从当前位置直接斜插上线 ——
            # 中间横穿未磨区(详见 _plan_approach_to)。
            self._plan_approach_to(f)
        else:
            # 起点没变(点「继续」的默认范围就是这个值): 车就在断点附近, 不需要重新进段。
            # 但"进段还没走完就停了、再点继续"必须保留剩余进段 —— 清掉的话车会从当前位置
            # 直接切到第 N 段(斜插上线), 正是本功能要避免的。进段真正走完时
            # _publish_approach_segment 已把 _approach_active 置回 False, 这里只清残留。
            if not self._approach_active:
                self._approach_segs = []
        self.get_logger().info(
            f"段范围生效: 第 {f} 段 ~ "
            f"{'末尾' if self._seg_to < 0 else f'第 {self._seg_to} 段'}(路径共 {n} 段)")

    def _seg_end(self) -> int:
        """本次作业要跑到的最后一段(绝对索引, 闭区间); 无范围限制时=最后一段"""
        last = len(self.segments) - 1
        if self._seg_to < 0 or self._seg_to > last:
            return last
        return self._seg_to

    # ── 作业断点（断电/重启后续跑）───────────────────────────────
    def _save_checkpoint(self, force=False):
        """把当前作业现场落到 ~/map/job_checkpoint.json

        只在"真的开始过作业"时落盘: 仅框选/切方案生成的路径(ready)不算断点 ——
        那种情况重启后重选区域即可, 不该弹"是否继续作业"。
        全部段都走完则删掉断点(没有可续的现场)。
        """
        if not self.publishing and self._job_state != "paused":
            return
        if not self.segments:
            return
        if self.current_seg_idx >= len(self.segments):
            self._clear_checkpoint()
            return
        now = time.monotonic()
        if not force and now - self._ckpt_t < _CHECKPOINT_MIN_INTERVAL:
            return
        self._ckpt_t = now
        data = {
            'ts': time.time(),
            'whole_map': bool(self.region_is_whole_map),
            # 存 selected_region_polygon_point(2 元组): region_callback 的"选区未变→跳过
            # 重算"判据用的就是它, 重启后后端补推选区才能对上、不把断点路径重算掉
            'region': [[float(p[0]), float(p[1])]
                       for p in (self.selected_region_polygon_point or [])],
            'variant': int(self.variant),
            'edge_sweep': bool(self.edge_sweep),
            'seg_idx': int(self.current_seg_idx),
            # 段范围(第 N 段~第 M 段): 起始段就是 seg_idx, 只需存结束段 —— 不然断电后
            # "继续"会从"只跑 20~30 段"变成"从 20 段一路跑到尾", 与用户当时的选择不符
            'seg_to': int(self._seg_to),
            'hi': int(self._progress_hi),
            # 暂停/断电时是否还在进段途中(尚未开始走当前作业段)。恢复出来若为 True,
            # 续作前要按当前位姿重规划进段 —— 否则车会从停机点斜插/横穿到段起点。
            'approach': bool(self._approach_active),
            'path': [[float(p[0]), float(p[1])] for p in self.last_path_px],
        }
        try:
            # 数据面目录(config.yaml dir_data)在全新装机 / 被清理过时可能不存在,
            # 不补建则每次落盘都 FileNotFoundError 被下面 except 吞掉 —— 断点永不生效
            os.makedirs(os.path.dirname(_CHECKPOINT_FILE), exist_ok=True)
            atomic_write_json(_CHECKPOINT_FILE, data)
        except Exception as e:
            log_warn(self, f"作业断点落盘失败: {e}")

    def _clear_checkpoint(self):
        try:
            if os.path.exists(_CHECKPOINT_FILE):
                os.remove(_CHECKPOINT_FILE)
        except Exception as e:
            log_warn(self, f"清除作业断点失败: {e}")

    def _restore_checkpoint(self):
        """开机读回上次中断的作业现场（整机断电/重启后续跑）

        只恢复现场并把状态置 paused 待命, **不自动起步**: 是否继续由用户在 App 弹框里
        决定, 收到 /master_panel/cmd=start(0x1503) 才接着发布当前段。
        段路径按 last_path_px 用 _build_segments 重建 —— densify 是确定性的, 段索引与
        断电前一一对应, 故"从第 N 段接着走"是真的断点, 不是重头再来。
        """
        ck = read_json_file(_CHECKPOINT_FILE, None)
        if not isinstance(ck, dict):
            return
        try:
            path = [[float(p[0]), float(p[1])] for p in (ck.get('path') or [])]
            if len(path) < 2:
                self._clear_checkpoint()
                return
            poly = [[float(p[0]), float(p[1])] for p in (ck.get('region') or [])]
            self.region_is_whole_map = bool(ck.get('whole_map', False))
            self.selected_region_polygon_point = poly or None
            self.selected_region_polygon = poly or None
            self.variant = int(ck.get('variant', self.variant))
            self.edge_sweep = bool(ck.get('edge_sweep', self.edge_sweep))
            self._planned_px = [list(p) for p in path]
            self.last_path_px = [list(p) for p in path]
            self._build_segments(self.last_path_px)
            self._seg_src = list(self.last_path_px[-1])
            if not self.segments:
                self._clear_checkpoint()
                return
            idx = int(ck.get('seg_idx', 0) or 0)
            self.current_seg_idx = min(max(idx, 0), len(self.segments) - 1)
            seg_to = int(ck.get('seg_to', -1) or -1)
            self._seg_to = (-1 if seg_to < 0
                            else min(max(seg_to, self.current_seg_idx),
                                     len(self.segments) - 1))
            self._progress_hi = int(ck.get('hi', -1))
            # 进段不落点列(落盘时可能只有半条), 只恢复"是否需要重规划"的标志:
            # 续作那一拍地图/位姿才齐, 由 _master_cmd_cb 调 _plan_approach_to 重建
            self._resume_approach_pending = bool(ck.get('approach', False))
            self._approach_segs = []
            self._approach_active = False
            self.publishing = False
            self._seg_awaiting = False
        except Exception as e:
            log_warn(self, f"作业断点恢复失败, 已忽略: {e}")
            self._clear_checkpoint()
            return

        self.get_logger().info(
            f"检测到未完成的作业断点, 已恢复现场: 段 {self.current_seg_idx}"
            f"/{len(self.segments) - 1}, 等待用户确认继续或放弃")
        self._publish_full_path(self.last_path_px)
        self._publish_segment_labels()
        self._publish_progress(self.current_seg_idx, len(self.segments) - 1)
        self._publish_job_state("paused")

    def _reset_job(self):
        """结束作业: 丢弃段/进度/选区 —— 之后必须重新框选才能作业

        与"停止"的区别就在这: 停止只暂停(publishing=False + _plan_paused=True),
        本函数把 segment_planner 的作业现场整个清空。
        """
        self.publishing = False
        self._abort_plan()
        self.segments = []
        self.current_seg_idx = 0
        self.last_path_px = []
        self._planned_px = []
        self._seg_src = None
        self._seg_awaiting = False
        self._progress_hi = -1
        # 作业作废 → 段范围(第 N 段~第 M 段)一并作废, 下次必须由弹框重新指定
        self._seg_to = -1
        self._pending_seg_range = None
        # 现场都作废了, 进段重规划的待办也一并清掉
        self._resume_approach_pending = False
        self._approach_segs = []
        self._approach_active = False
        self.selected_region_polygon_point = None
        self.selected_region_polygon = None
        self.region_is_whole_map = False
        self._region_mask_key = None
        self._region_mask_val = None
        self._region_connect_val = None
        self._region_chord_val = None
        # 清 App/RViz 上的路径与进度: 空 Marker / 空标签 / 空进度文本
        self._publish_full_path([])
        self.segment_labels_pub.publish(MarkerArray())
        self.progress_pub.publish(String(data=""))
        self._publish_job_state("idle")
        # 现场已作废 → 断点一并删掉, 否则下次开机还会弹"是否继续作业"
        self._clear_checkpoint()

    def _master_cmd_cb(self, msg):
        """主控指令 start/stop/abort → 使能/暂停/作废作业

        publishing 的语义是"作业真在跑", 只由本回调置位: region_server 的
        0x1503 START / 续打会发 /master_panel/cmd="start"; 0x1504 STOP 发 "stop"
        (暂停, 可续); 0x1509 ABORT 发 "abort" (结束, 丢弃现场)。
        生成路径(框选/切方案/贴边)不置位 —— 否则第一次框选之后 publishing 恒为 True,
        之后的方案切换全被 _variant_cb 当成"作业进行中"拒绝(2026-09-11 实测: 车机上
        连续 4 次切方案全部被拒, 车机不重算, App 显示后端兜底路径 → 对不上号)。
        """
        cmd = str(msg.data).strip().lower()
        if cmd == 'start':
            # 续作(暂停后再点开始/断电恢复后点继续): 断点现场是"接着走", 不是新作业
            resuming = self._job_state == "paused"
            # 段范围(App「确定开始」对话框)必须先于本拍使能落定: 它决定"从第几段开始"
            # 与"到第几段结束", 而下面紧接着就要按 current_seg_idx 补发当前段
            rng = self._take_pending_seg_range()
            if rng is not None:
                self._apply_seg_range(*rng)
            enabled = False
            if not self.publishing:
                self.publishing = True
                enabled = True
                # 记下受理时刻: 段范围可能晚于本拍到达(跨话题不保证顺序), 靠它开宽限窗口
                # 让晚到的范围仍能生效(见 _seg_range_cb / _in_seg_range_grace)
                self._job_start_t = time.monotonic()
                self.get_logger().info("收到开始指令, 逐段发布使能")
            if self._plan_paused:
                # 停止时只是暂停: 再次开始接着把剩余段算完, 覆盖才不会缺
                with self._plan_lock:
                    self._plan_paused = False
                self.get_logger().info("收到开始指令, 恢复后台增量规划(接着补齐剩余段)")
            # 有路径才算"执行中": 没路径时若也报 running, App 主按钮会切到「暂停」而实际不动,
            # 再点暂停又因无现场退不回来 → 按钮卡死在「暂停」。无路径就维持原状态(ready/idle)。
            if self.segments or self.last_path_px:
                self._publish_job_state("running")
            # 使能的同时补发当前段: "停止/结束后再开始"和"选区·方案未变→跳过重算"
            # 这两条路径都不会重发第 0 段(_publish_segment(0) 只在首个规划窗口里调用),
            # 而 path_follower 只有收到 /global_path 才会起步 —— 2026-09-12 实测:
            # 收到开始指令后一个段都没下发, 机器人一直停在 IDLE, App 上"开始了但不动"
            # (作业记录里只有 plan/start/track, 没有 seg)。重发当前段与 path_follower
            # "按最后收到的段继续"的口径一致, 段序号不变, 不会打乱进度。
            if enabled and self.segments and self.current_seg_idx < len(self.segments):
                if resuming and (self._approach_active or self._resume_approach_pending):
                    # 续作时进段队列不可信: 暂停那一刻正在走的进段已被 pop(0) 消费掉,
                    # 断电恢复则根本没恢复(见 _restore_checkpoint)。直接发下一条会让车
                    # 从停机点切角/斜插到段起点。这里按**当前位姿**重规划一次;
                    # 已在段起点附近则 _plan_approach_to 不会生成进段, 退回直接发段。
                    self._resume_approach_pending = False
                    self._plan_approach_to(self.current_seg_idx)
                if self._approach_active:
                    # 段范围把起点跳到了别的段(见 _apply_seg_range): 先把"当前位置 →
                    # 该段起点"的进段发出去。它是一条 /global_path, 执行端走完会回
                    # /segment_done, 由 segment_done_callback 接力发下一条(最后一条走完
                    # 才发该段本身)—— 这样车是沿避障路线开过去, 而不是斜插上线。
                    self._publish_approach_segment()
                else:
                    self._publish_segment(self.current_seg_idx)
        elif cmd == 'stop':
            was_running = self.publishing
            if self.publishing:
                self.publishing = False
                self.get_logger().info("收到停止指令, 逐段发布已复位")
            if self._plan_active() and not self._plan_paused:
                # 暂停而非终止: 已算出的段与进度都保留, 再次"开始作业"接着补齐
                # (终止会让剩余路径永久丢失 —— 停止后再开始只能走已下发部分, 覆盖不全)
                with self._plan_lock:
                    self._plan_paused = True
                self.get_logger().info("停止指令: 已暂停后台增量规划(再次开始会接着补齐剩余段)")
            # "已暂停"只对"本来在跑"的作业成立:
            #   * 作业自然跑完时本节点已置 idle(见 _complete_job_if_done), 随后
            #     region_server 收尾补发的 stop 若把它改写成 paused, App 主按钮会显示
            #     「继续」, 而现场已消费完 —— 点了只会照最后一段原地抖一下(2026-09-14);
            #   * 有路径但没在跑(导航借道发的 stop, 或刚框选还没开始)同样不是"暂停"。
            # 所以只有真跑过的停止才回 paused/idle, 没在跑一律维持原状态(idle/ready/paused)。
            # 有现场才叫"已暂停"; 本来就没路径(或已作废)则回到 idle —
            # 否则 running 会一直挂着, App 主按钮卡在「暂停」退不回「开始」/「继续」
            if was_running:
                if self.segments or self.last_path_px:
                    self._publish_job_state("paused")
                else:
                    self._publish_job_state("idle")
            # 暂停也落一次断点(强制, 不受节流影响): 现场还在, 断电/重启后仍可续
            self._save_checkpoint(force=True)
        elif cmd == 'abort':
            self._reset_job()
            self.get_logger().info("结束指令: 已清空路径/进度/选区(需重新框选才能作业)")

    def _variant_cb(self, msg: Int32):
        """收到 /path_variant → 用已有多边形重新生成路径

        本节点只订阅、**不发布** /path_variant: 该话题是 v2.0 → 车机的单向指令
        (见 protocol.TOPIC_PATH_VARIANT), 车机上没有第二个消费者。此前把"生效方案"
        回发到同一话题会与本订阅构成自环 —— 消息队列里只要同时存在两个不同值
        (如 4 与 7), 每次回调都因"与 self.variant 不同"而重算并回发, 回发的消息
        又喂给下一次回调 → 4↔7 无限互相触发, 每 ~20ms 全量重算并重发
        /full_path + /segment_labels, 后端 WS 跟着反复推路径
        (2026-09-11 实测: segment_planner.log 里 5161 次切到 7 + 5161 次切到 4,
        SIGSTOP 本进程后抖动立即停止)。方案是否生效由后端按 /full_path 判断,
        不需要回执。
        """
        self._refresh_map_if_changed()
        map_reloaded = self._map_reloaded
        self._map_reloaded = False
        v = msg.data % 24
        if v == self.variant:
            # 同值也回执: 后端已不再本地兜底生成路径, App 只认本节点回传的 /full_path。
            # 这里直接 return 的话, 后端等待 /full_path 超时 → App 停在旧路径上,
            # 表现为「重选同一方案不生效 / 路径与所选方案对不上号」。
            if map_reloaded and not self.publishing and self._job_state != "paused":
                self.get_logger().info("地图/禁区已变更, 按当前方案重算路径")
                if not self._regenerate_path():
                    log_error(self, "地图/禁区变更后重生成路径失败, 保留原路径")
            elif not self.publishing:
                if (not self.last_path_px
                        and self.selected_region_polygon_point is not None
                        and not self._plan_active()):
                    self.get_logger().info(
                        f"方案未变({v})但内存路径为空, 用当前选区重新生成")
                    if not self._regenerate_path():
                        log_error(self, f"方案{v}补生成路径失败")
                else:
                    self._republish_current_path()
            return
        if self.selected_region_polygon_point is None:
            log_warn(self, f"收到方案切换({v})但无选中区域，忽略")
            return
        if self.publishing:
            # 新方案的路径几何与已完成进度没有对应关系, 无法"续算"; 当前实现会
            # 立即发第 0 段, 机器人会掉头奔向新路径起点。作业中一律拒绝。
            log_warn(
                self,
                f"作业进行中(段 {self.current_seg_idx}/{len(self.segments)-1})，"
                f"拒绝切换到方案 {v}: 会改变整条路径几何, 机器人将掉头回到新路径"
                f"起点。请先停止作业。")
            return
        old = self.variant
        self.variant = v
        if v < 8:
            kind = f"弓字·{'横向' if v < 4 else '纵向'}"
        elif v < 16:
            kind = f"螺旋·{'外圈→内圈' if v < 12 else '内圈→外圈'}"
        else:
            kind = f"错位光栅·{'横向' if v < 20 else '纵向'}"
        self.get_logger().info(f"切换路径方案 → {v} ({kind}, 起点角={v%4})")
        if not self._regenerate_path():
            # 生成失败, 回退到旧方案 (只记本地状态; 不回发 /path_variant, 见函数头说明)
            self.variant = old
            log_error(self, f"方案{v}生成失败, 已回退到方案{old}")

    def _edge_sweep_cb(self, msg: Bool):
        """收到 /edge_sweep → 切换贴边补扫并用已有多边形重新生成路径

        模拟模式由 App 的 sim_data 直接生成含补扫段的路径; 真机走这里, 两端行为对齐。
        """
        es = bool(msg.data)
        if es == self.edge_sweep:
            return
        if self.publishing:
            log_warn(
                self,
                f"作业进行中(段 {self.current_seg_idx}/{len(self.segments)-1})，"
                f"拒绝切换贴边补扫: 会改变整条路径几何。请先停止作业。")
            return
        old = self.edge_sweep
        self.edge_sweep = es
        self.get_logger().info(f"贴边补扫 → {'开启' if es else '关闭'}")
        if self.selected_region_polygon_point is None:
            return
        if not self._regenerate_path():
            self.edge_sweep = old
            log_error(self, "贴边补扫切换后重生成路径失败, 已回退")

    # ============================================================
    # 增量滚动规划（后台线程只算，ROS 发布统一在主线程）
    # ============================================================
    def _plan_active(self):
        """是否还有后台增量规划在跑(含"算完了但点还没接进路径")"""
        with self._plan_lock:
            if self._trimmer is None:
                return False
            if not self._plan_done:
                return True
            # 算完了但待接点/收尾点还没被 _plan_tick 取走: 仍算"在规划", 否则
            # 最后一段走完时会误判作业完成(少发一段)
            return bool(self._pending_pts) or bool(self._plan_tail)

    def _abort_plan(self):
        """让后台规划线程退出(其输出不再被采纳), 并清掉增量发布状态"""
        with self._plan_lock:
            self._plan_gen += 1
            self._trimmer = None
            self._plan_done = True
            self._plan_paused = False
            self._plan_error = None
            self._pending_pts = []
            self._plan_tail = []
        self._seg_awaiting = False
        self._planned_px = []
        self._seg_src = None
        # 规划现场作废 → 上一轮的进段也作废: 重新框选/切方案后段索引会重排, 旧进段
        # 指向的"第 N 段起点"已不是同一处, 留着会开错方向(新进段由 _apply_seg_range
        # 在下次开始作业时按新段表重新规划)
        self._approach_segs = []
        self._approach_active = False

    def _start_coverage_plan(self, geom, block_mask, min_run_m):
        """启动增量避障规划: 同步算完首个窗口并下发第 0 段, 其余交给后台线程。

        Returns:
            True = 已下发第 0 段(后续段由后台补齐);
            False = 首个窗口内就凑不出可走路径 → 调用方必须拒绝下发
        """
        self._abort_plan()
        with self._plan_lock:
            self._plan_gen += 1
            gen = self._plan_gen
            try:
                merge_tol = float(self.get_parameter('detour_merge_tol_m').value)
            except Exception:
                merge_tol = 0.10
            try:
                trimmer = DetourTrimmer(geom, block_mask, self.map_origin,
                                        self.map_resolution, min_run_m=min_run_m,
                                        connect_mask=self._region_connect_mask(),
                                        merge_tol_m=merge_tol,
                                        chord_mask=self._region_chord_mask())
            except Exception as e:
                log_error(self, f"避障裁剪器初始化失败: {type(e).__name__}: {e}")
                return False
            self._trimmer = trimmer
            self._plan_done = False
        self._plan_start_t = time.monotonic()

        # 弓字方案依赖分段回转，交叉会直接让执行端走出错误顺序。先完整
        # 计算一次，再用 2-opt 保持覆盖段不变地消除自交叉；这一步只对
        # 0~7 弓字启用，螺旋/错位方案仍保留各自的圈层或栅格语义。
        if 0 <= self.variant < 8:
            return self._finish_crossing_free_plan(trimmer, block_mask)

        # 首个窗口(同步): 小片小片地推, **够机器人起步就立刻收手**(攒够
        # PLAN_FIRST_MIN_LEN_M 米), 不等满预算 —— 预算是上限不是目标。整条要几秒到
        # 几十秒, 但第一行往往几十毫秒就出来了, 机器人不必干等。
        # 到硬上限还凑不出 2 个点 = 整条都不可达 → 拒绝下发("全丢才拒绝"的增量口径)。
        soft = time.monotonic() + self.PLAN_FIRST_WINDOW_S
        hard = time.monotonic() + self.PLAN_FIRST_WINDOW_MAX_S
        while not trimmer.done:
            now = time.monotonic()
            if now >= hard:
                break
            early = trimmer.finalized_from(0)
            if len(early) >= 2 and (now >= soft or
                                    self.calculate_path_length(early)
                                    >= self.PLAN_FIRST_MIN_LEN_M):
                break
            trimmer.advance(min(now + self.PLAN_FIRST_SLICE_S, hard))
        first_pts = trimmer.finalized_from(0)
        self._first_window_t = time.monotonic() - self._plan_start_t
        if trimmer.done:
            # 已经算完: 收尾点(折叠流里那个"暂定"的末点)此刻也是定稿的, 一并取走。
            # 不取的话, 全共线的短路径(单行区域)只有 1 个定稿点, 会被下面误判为路径为空。
            first_pts = first_pts + trimmer.final_tail()
        if len(first_pts) < 2:
            if trimmer.done:
                log_error(self, "避障裁剪后路径为空 (区域全被障碍覆盖?)")
            else:
                log_error(self, f"首个规划窗口({self.PLAN_FIRST_WINDOW_MAX_S:.0f}s)"
                                f"内未能算出可走路径")
            self._abort_plan()
            return False
        if not self._apply_planned_points(first_pts):
            return False
        self.get_logger().info("开始后台增量规划剩余段...")
        threading.Thread(target=self._plan_worker, args=(gen, trimmer),
                         name="seg_plan", daemon=True).start()
        return True

    def _finish_crossing_free_plan(self, trimmer, block_mask):
        """完整规划弓字路径，修复自交叉并通过硬门禁后再下发。"""
        try:
            trimmer.advance_all()
            raw = trimmer.result()
        except Exception as e:
            log_error(self, f"弓字完整规划失败: {type(e).__name__}: {e}")
            self._abort_plan()
            return False
        if trimmer.dropped_everything() or len(raw) < 2:
            log_error(self, "弓字完整规划没有可执行覆盖路径")
            self._abort_plan()
            return False
        repair_mask = self._region_connect_mask()
        if repair_mask is None:
            repair_mask = self.obstacle_mask
        repaired = repair_self_crossings(
            raw, repair_mask, self.map_origin, self.map_resolution,
            max_rounds=40, search_span=8,
            axis_tol_m=0.12, axis_min_len_m=3.0)
        before_compact = repaired
        compact_stats = {
            "detours": [],
            "removed_points": 0,
            "added_length_m": 0.0,
        }
        # 一次局部替换可能移除挡住另一根柱子的后续连线；再做一轮即可让先前
        # 因交叉校验未通过的四点方案重新参与。每轮都只能减少拐点，轮数有界。
        for _ in range(3):
            candidate, step_stats = compact_obstacle_detours(
                repaired, block_mask, self.map_origin, self.map_resolution,
                row_tol_m=0.60, max_shift_m=5.0,
                max_window_points=18, max_window_span_m=12.0,
                max_extra_m=2.0)
            if not step_stats["detours"]:
                break
            repaired = candidate
            compact_stats["detours"].extend(step_stats["detours"])
            compact_stats["removed_points"] += step_stats["removed_points"]
            compact_stats["added_length_m"] += step_stats["added_length_m"]

        # DetourTrimmer 会按连通区域重新展开牛耕拐点，可能把前面的
        # 短换行链折叠重新拆开。最终下发前再折叠一次，但必须逐段确认
        # 新直线连接在膨胀后的障碍掩码上可通行，避免把绕障折回障碍物。
        if 0 <= self.variant < 8:
            before_final = len(repaired)
            collapsed = collapse_short_connector_chains(
                repaired,
                long_run_min_m=max(3.0, self.WORKING_WIDTH * 2.0),
                max_chain_m=max(2.0, self.WORKING_WIDTH * 2.0),
            )
            clear = all(
                _line_is_clear(a, b, repair_mask,
                               self.map_origin, self.map_resolution)
                for a, b in zip(collapsed, collapsed[1:])
            ) if repair_mask is not None else True
            if len(collapsed) < before_final and clear:
                repaired = collapsed
                self.get_logger().info(
                    f"最终换行折叠: {before_final} → {len(repaired)} 点")

        crossings = path_crossing_pairs(repaired)
        if crossings:
            log_error(
                self,
                f"弓字路径仍有 {len(crossings)} 处自交叉，拒绝下发；"
                f"原始长度 {self.calculate_path_length(raw):.2f}m")
            self._abort_plan()
            return False
        # 修复只能改善原路径，不能引入新的软掩码违例。
        raw_bad = sum(
            not _line_is_clear(a, b, repair_mask,
                               self.map_origin, self.map_resolution)
            for a, b in zip(raw, raw[1:]))
        fixed_bad = sum(
            not _line_is_clear(a, b, repair_mask,
                               self.map_origin, self.map_resolution)
            for a, b in zip(repaired, repaired[1:]))
        if fixed_bad > raw_bad:
            log_error(
                self,
                f"弓字自交叉修复引入新障碍连接 ({raw_bad} → {fixed_bad})，拒绝下发")
            self._abort_plan()
            return False
        with self._plan_lock:
            self._trimmer = None
            self._plan_done = True
            self._pending_pts = []
            self._plan_tail = []
        self._log_trim_report(trimmer)
        raw_len = self.calculate_path_length(raw)
        fixed_len = self.calculate_path_length(repaired)
        if compact_stats["detours"]:
            self.get_logger().info(
                f"柱子局部绕障四点化: {len(compact_stats['detours'])} 处, "
                f"拐点 {len(before_compact)} → {len(repaired)} "
                f"(减少 {compact_stats['removed_points']}), "
                f"局部净增里程 {compact_stats['added_length_m']:.2f}m")
        self.get_logger().info(
            f"弓字路径交叉修复: 自交叉 0，长度 {raw_len:.2f}m → "
            f"{fixed_len:.2f}m")
        return self._apply_planned_points(repaired)

    def _plan_worker(self, gen, trimmer):
        """后台增量规划线程: 只推进裁剪器并攒点, 不碰任何 ROS 发布

        时间片(PLAN_TICK_S)切得短 + 片间 sleep 让出 GIL, 是为了不让这个纯 Python
        循环把执行器线程(订阅回调/定时器)挤到卡顿。
        """
        taken = trimmer.finalized_count()      # 首个窗口的点已由主线程直接下发
        try:
            while True:
                with self._plan_lock:
                    if gen != self._plan_gen:
                        return                  # 已被新规划取代
                    paused = self._plan_paused
                if paused:
                    # 停止作业后的暂停: 不丢弃已算进度, 原地等"再次开始"接着算
                    time.sleep(self.PLAN_TICK_SLEEP_S)
                    continue
                if trimmer.advance(time.monotonic() + self.PLAN_TICK_S):
                    break
                with self._plan_lock:
                    if gen != self._plan_gen:
                        return
                    self._pending_pts.extend(trimmer.finalized_from(taken))
                taken = trimmer.finalized_count()
                time.sleep(self.PLAN_TICK_SLEEP_S)
            with self._plan_lock:
                if gen != self._plan_gen:
                    return
                self._pending_pts.extend(trimmer.finalized_from(taken))
                # 收尾点必须在取完 finalized 之后再定稿(final_tail 会把暂定末点写进定稿表)
                self._plan_tail = trimmer.final_tail()
                self._plan_done = True
        except Exception as e:
            # 后台线程不直接写 ROS 日志(Cython 下日志调用点敏感), 只存字符串交主线程记录
            with self._plan_lock:
                if gen == self._plan_gen:
                    self._plan_error = f"{type(e).__name__}: {e}"
                    self._plan_done = True

    def _plan_tick(self):
        """主线程节拍(10Hz): 把后台算好的点接进路径并下发 —— 所有 ROS 发布都在这里"""
        with self._plan_lock:
            trimmer = self._trimmer
            if trimmer is None:
                return
            new_pts = self._pending_pts
            self._pending_pts = []
            done = self._plan_done
            tail = self._plan_tail
            self._plan_tail = []
            err = self._plan_error
            self._plan_error = None
        if err is not None:
            log_error(self,
                      f"后台避障规划异常, 已停止续算(已下发的段仍可执行): {err}")
            self._abort_plan()
            return
        if done and tail:
            new_pts = new_pts + tail
        if new_pts and not self._apply_planned_points(new_pts):
            return
        if done:
            # 收尾只做一次: 清掉 trimmer, 否则 10Hz 定时器会反复重发 /full_path 与统计
            with self._plan_lock:
                self._trimmer = None
            self._log_trim_report(trimmer)
            self._finish_plan_state()
            # 规划已彻底收尾 → 不会再有下一段: 清掉"等下一段"的挂起, 并补判一次作业完成
            # (段走完的那一拍可能落在收尾之前, 那时只能挂起)
            self._seg_awaiting = False
            self._complete_job_if_done()

    def _apply_planned_points(self, new_pts):
        """把新算出的覆盖点接进路径并下发: 首批要拼进段 + 发第 0 段, 之后只追加段

        增量拆段只追加、不改动已发布的段 —— DetourTrimmer 的定稿点单调增长, 已下发的
        段索引不会在机器人走到一半时被追溯改写(见 path_planner.DetourTrimmer 说明)。
        """
        if not new_pts:
            return False
        if not self._planned_px:
            # 进段只用于执行, 不并入覆盖路径: /full_path、段表、段进度都只含覆盖段,
            # 地图上不会再出现「当前位置 → 起点」那一段(由 start 时单独逐条下发)。
            route = self._plan_initial_approach(list(new_pts))
            if route is None:
                self._abort_plan()          # 进段不可达 → 拒绝下发(同一次性实现口径)
                return False
            self._approach_segs = [
                densify_segment(route[i], route[i + 1], self.PATH_POINT_DENSITY)
                for i in range(len(route) - 1)] if route else []
            self._approach_active = bool(self._approach_segs)
            self._planned_px = [list(p) for p in new_pts]
            self.last_path_px = [list(p) for p in self._planned_px]
            self._build_segments(self.last_path_px)
            self._seg_src = list(self.last_path_px[-1])
            self._publish_full_path(self.last_path_px)
            self._publish_segment_labels()
            self._last_publish_t = time.monotonic()
            self.get_logger().info(
                f"首个规划窗口: 覆盖 {len(self._planned_px)} 拐点 / 进段 "
                f"{len(route) if route else 0} 拐点(不画进 /full_path) → "
                f"{len(self.segments)} 段, "
                f"总长 {self.calculate_path_length(self.last_path_px):.2f}m")
            # 与一次性实现一致: 这里不置 publishing —— "路径就绪"≠"作业开始"。
            # 作业是否在跑只由 /master_panel/cmd 的 start/stop 控制。
            self.current_seg_idx = 0
            self._progress_hi = -1        # 新路径 → 进度重新从 0 起算
            # 新路径(重新框选/切方案) → 上一轮的段范围作废, 否则新作业会莫名其妙只跑到
            # 上一轮选的结束段就停(重新框选是"从头规划", 范围应由 App 弹框重新指定)
            self._seg_to = -1
            # 新现场取代了旧断点: 断电恢复留下的"进段待重规划"也一并作废
            self._resume_approach_pending = False
            # 新规划的路径取代了旧现场(重新框选/切方案) → 旧断点已失效, 删掉免误导
            self._clear_checkpoint()
            if self._approach_active:
                # 有进段时不在这里发作业首段: 否则执行端会先按"起点那条线"起步, 与随后
                # 下发的进段抢控制。进段与首段都由 _master_cmd_cb 的 start 那一拍按序发布
                # (见 _publish_approach_segment); 这里只把段数/进度报给 App。
                self._publish_progress(self.current_seg_idx, len(self.segments) - 1)
            else:
                self._publish_segment(0)
            # 路径就绪 ≠ 作业开始: 未在跑时对外报 ready, App 才分得清"可续(暂停)"
            # 与"有路径没开始"
            if not self.publishing:
                self._publish_job_state("ready")
            return True
        self._planned_px.extend(new_pts)
        for p in new_pts:                    # 增量拆段: 只追加, 已下发的段不动
            self._append_segment(self._seg_src, p)
            self._seg_src = [float(p[0]), float(p[1])]
        self.last_path_px = [list(p) for p in self._planned_px]
        now = time.monotonic()
        if now - self._last_publish_t >= self.PLAN_PUBLISH_S:
            self._publish_full_path(self.last_path_px)
            self._publish_segment_labels()
            self._last_publish_t = now
        # 段已走完但当时规划还没补齐 → 现在补发, 别让机器人停在原地等
        if (self._seg_awaiting and self.publishing
                and self.current_seg_idx < len(self.segments)):
            self._seg_awaiting = False
            self.get_logger().info(
                f"后台规划已补齐, 续发段 {self.current_seg_idx}")
            self._publish_segment(self.current_seg_idx)
        return True

    def _finish_plan_state(self):
        """规划收尾: 无条件重发一次完整路径与段标签(节流窗口内可能还没发到最新)"""
        if self.last_path_px:
            self._publish_full_path(self.last_path_px)
            self._publish_segment_labels()
            self._last_publish_t = time.monotonic()
            # 顺带把进度重发一遍: 分母(total)在增量规划期间会一路变大, 不重发则 App 里
            # 最后一次收到的还是"第一个窗口"的小分母 —— 而 App 的「确定开始」对话框
            # 用它展示"共几段"并据此划段范围, 必须等规划收尾拿到真实段数
            self._publish_progress(self.current_seg_idx, len(self.segments) - 1)

    def _log_trim_report(self, trimmer):
        """规划收尾: 打一次避障裁剪统计(与一次性实现同一口径)"""
        rep = trimmer.report()
        if not rep:
            self.get_logger().info(
                f"避障/区域裁剪(增量滚动): 全程无障碍, "
                f"规划耗时 {time.monotonic() - self._plan_start_t:.2f}s")
            return
        self.get_logger().info(
            f"避障/区域裁剪(增量滚动): 越界采样点 {rep['blocked_samples']}, "
            f"跨障连接 {rep['detours_ok']} 次"
            f"(其中斜移绕行 {rep.get('detours_slant', 0)} 次, "
            f"直角绕行 {rep.get('detours_rect', 0)} 次, "
            f"深度重试 {rep.get('detours_deep', 0)} 次), "
            f"跳过碎片段 {rep.get('skipped_short', 0)} 段, "
            f"自身交叉兜底 {rep.get('crossed_own', 0)} 次"
            f"(所有通道都被自己堵死时接受交叉, 见 plan_detour._detour_to 三级降级), "
            f"丢弃不可达段 {rep['dropped_runs']} 段/"
            f"{rep['dropped_points']} 点(闭合墙/区域外/障碍圈另一侧不作业), "
            f"拐点 {rep.get('points_raw', 0)}→"
            f"{rep.get('points_after_collapse', 0)}(共线折叠/碎段合并, "
            f"合并 {rep.get('points_merged', 0)} 点), "
            f"规划耗时 {time.monotonic() - self._plan_start_t:.2f}s"
            f"(首个窗口 {self._first_window_t:.2f}s 同步, 其余后台)")
        if rep['dropped_runs']:
            log_warn(
                self,
                "存在不可达孤岛区域被跳过: 若机器人本身被障碍圈围住, "
                "请把起点角选在机器人所在的连通区域内, 或清除/打开缺口")

    # ============================================================
    # 区域回调
    # ============================================================
    def region_callback(self, msg):
        if not self.map_loaded:
            log_warn(self, "地图未加载，等待主控面板下发...")
            return

        # /map/erase 原地改图后按 mtime 热重载, 否则新加的障碍不参与避障
        self._refresh_map_if_changed()
        map_reloaded = self._map_reloaded
        self._map_reloaded = False

        n_pts = len(msg.polygon.points)
        if n_pts == 0:
            # ── 全图模式: 空多边形 = 不框选, 对整张已探明地图生成覆盖路径 ──
            whole = self.whole_map_polygon_point
            if whole is None:
                log_error(self, "全图模式失败: 地图上没有已探明的空闲区域")
                return
            new_whole, new_poly, desc = True, list(whole), "空多边形 → 全图覆盖模式（空闲栅格包围盒）"
        elif n_pts < 3:
            log_warn(self, "多边形至少需要3个点（清空选区请发空多边形=全图模式）")
            return
        else:
            # ── 框选模式: 顶点为世界坐标(米) ──
            new_whole = False
            new_poly = [(round(p.x, 2), round(p.y, 2)) for p in msg.polygon.points]
            desc = f"多边形区域，顶点数: {n_pts}"

        # 选区未变 → 跳过重算。后端在每次下发方案/开始作业前都会补推一次当前选区
        # (兜"车机重启丢选区", 见 sbRos/utils/robot_ops.sync_region_to_robot);
        # 若无条件重算, "停止作业 → 再次开始接着走"的进度会被清成 0。
        # 比较取两位小数(与后端 set_region_polygon 同一精度), 避免浮点末位差异误判。
        if (new_whole == self.region_is_whole_map
                and self.selected_region_polygon_point is not None
                and [(round(float(p[0]), 2), round(float(p[1]), 2))
                     for p in self.selected_region_polygon_point] == new_poly):
            if map_reloaded and not self.publishing and self._job_state != "paused":
                self.get_logger().info("作业选区未变, 但地图/禁区已变更, 重算路径")
                if not self._regenerate_path():
                    log_error(self, "地图/禁区变更后重生成路径失败, 保留原路径")
            elif (not self.publishing and not self.last_path_px
                  and self._job_state != "paused" and not self._plan_active()):
                # 选区相同不代表路径还在: 节点重启、后端补推或上一轮规划失败时，
                # 内存里可能只剩多边形。若仍直接跳过，App 会永久只有区域没有线。
                self.get_logger().info("作业选区未变但内存路径为空, 重新生成路径")
                if not self._regenerate_path():
                    log_error(self, "补生成路径失败")
            else:
                # 已有路径时不必重算，但要重发一次。后端补推同一选区通常正是因为
                # 它的路径快照刚被清空；只跳过会让缺失状态一直持续到用户再切方案。
                if not self.publishing:
                    self._republish_current_path()
                self.get_logger().info("作业选区未变, 跳过重算")
            return

        self.region_is_whole_map = new_whole
        self.selected_region_polygon_point = list(new_poly)
        self.selected_region_polygon = list(new_poly)
        self.get_logger().info(f"收到{desc}")

        # 生成覆盖几何（世界坐标, 米）: 只算几何, 避障裁剪交给增量滚动规划
        geom, block_mask, min_run_m = self._coverage_geometry()
        if not geom:
            log_error(self, "区域覆盖路径生成失败！")
            return

        # 增量滚动规划: 同步只算"够机器人起步"的一个窗口就下发第 0 段(含进段规划),
        # 其余在后台补齐。首段都凑不出来 → _start_coverage_plan 已报错并拒绝下发。
        # 注意: 这里不置 publishing —— "路径就绪"≠"作业开始"。作业是否在跑由
        # /master_panel/cmd 的 start/stop 控制(见 _master_cmd_cb); 若在此置位,
        # 第一次框选之后 publishing 恒为 True, 之后每次切方案都会被 _variant_cb 当成
        # "作业进行中"拒绝, 车机不重算也不发 /full_path, App 只能显示后端兜底路径。
        self._start_coverage_plan(geom, block_mask, min_run_m)

    @staticmethod
    def _row_axis_of(p0, p1) -> str:
        """作业线走向: 'x' = 横向弓字(行沿 x) / 'y' = 纵向弓字(行沿 y)

        直线被挡时进段退化为"先沿行方向移动、再垂直跨行"的轴向台阶
        (见 plan_detour.plan_axial_route), 所以得先判出行方向。取的是**目标作业段
        本身**的方向: 弓字形的作业段必是行, 长短轴一分即可。
        """
        return ('y' if abs(float(p1[1]) - float(p0[1])) > abs(float(p1[0]) - float(p0[0]))
                else 'x')

    def _plan_approach_route(self, src, dst, axis):
        """"机器人当前位置 → 作业起点"的路线: 直线优先, 有遮挡才绕

        直线可走就直接一条直线过去(2026-10-13 用户要求"作业开始去作业起点走直线");
        直线被挡才退 plan_axial_route 的轴向台阶(横平竖直、不斜穿未磨区 —— 磨盘在受理
        开始作业那一拍就转着, 见 region_server._set_vfd, 一条斜线会在地面留下斜痕);
        直线与两个轴向候选都被挡住时才回退 plan_free_route 的 A*: 那种地形下"不斜穿"
        已不可能, 有绕行总比停在原地强。

        Returns:
            (route, reason): route 为 None 表示无解 —— 调用方按各自口径处理(切段时只告警,
            首次下发进段时拒绝下发)。
        """
        route, reason = plan_axial_route(src, dst, self.obstacle_mask,
                                         self.map_origin, self.map_resolution,
                                         along_axis=axis)
        if route is not None:
            return route, reason
        return plan_free_route(src, dst, self.obstacle_mask,
                               self.map_origin, self.map_resolution,
                               snap_rings=self._snap_rings())

    def _plan_approach_to(self, idx):
        """规划「机器人当前位置 → 第 idx 段起点」的避障进段, 拆成相邻点对存 _approach_segs

        为什么需要: 段范围把起点跳到第 idx 段时, 执行端手上只有第 idx 段这一条直线
        (FOLLOW 用首末点做投影), 车会从当前位置朝那条线"斜插上线" —— 中间横穿未磨区,
        遇障只能停在原地等。这里用手上的 obstacle_mask 先规划一条可行路线
        (见 _plan_approach_route: 直线优先、有障碍才绕), 与覆盖段一样逐段下发,
        执行端零改动(见 __init__ 的 _approach_segs 说明)。

        距离 <= APPROACH_MIN_DIST 视为"已在起点": 不规划(与 _plan_initial_approach 同阈值,
        也与执行端 go_to_start_dist_m 对齐, 免得为几厘米再起一次 TURN/GO 状态机)。

        规划不可达时只告警、不阻断开始作业 —— 此时执行端会退回"斜插上线"(加本功能
        之前的行为), 比拒绝开始更不容易把用户卡在现场。
        """
        self._approach_segs = []
        self._approach_active = False
        if idx >= len(self.segments):
            return
        seg = self.segments[idx]
        if not seg:
            return
        if self.robot_x is None or self.obstacle_mask is None or self.map_origin is None:
            # 无位姿/无地图: 无从规划, 交给执行端兜底(与 _plan_initial_approach 同口径)
            return
        src = (float(self.robot_x), float(self.robot_y))
        dst = (float(seg[0][0]), float(seg[0][1]))
        straight = math.hypot(src[0] - dst[0], src[1] - dst[1])
        if straight <= self.APPROACH_MIN_DIST:
            return
        route, reason = self._plan_approach_route(
            src, dst, self._row_axis_of(seg[0], seg[-1]))
        if route is None:
            log_error(
                self,
                f"进段规划失败({reason}): 机器人 ({src[0]:.2f}, {src[1]:.2f}) → 第 {idx} 段"
                f"起点 ({dst[0]:.2f}, {dst[1]:.2f}) 无可行路线(直线 {straight:.2f}m), "
                f"本次将直接从当前位置切到该段(有横穿风险), 请清除夹在中间的障碍")
            return
        self._approach_segs = [densify_segment(route[i], route[i + 1],
                                               self.PATH_POINT_DENSITY)
                               for i in range(len(route) - 1)]
        self._approach_active = True
        length = self.calculate_path_length(route)
        self.get_logger().info(
            f"进段已规划({reason}): {len(route)} 拐点 {length:.2f}m → 第 {idx} 段起点 "
            f"(直线 {straight:.2f}m, 绕行 {length - straight:+.2f}m)")

    def _publish_approach_segment(self):
        """发布下一条进段路径; 进段走完则接力发布本次起始段

        进段只是"车走过去"的过程, 不报进度、不落断点 —— 进度与断点的段号口径始终是
        作业段号, 不能被进段搅乱(否则 App 的"剩余 N 段"与地图双色都会错位)。
        注意接力时发布的是 current_seg_idx **本身**(不 +1): 进段是第 current_seg_idx 段的
        前置, 不是它的前一段。
        """
        if not self._approach_segs:
            self._approach_active = False
            self.get_logger().info(
                f"进段结束, 开始第 {self.current_seg_idx} 段的作业")
            self._publish_segment(self.current_seg_idx)
            return
        pts = self._approach_segs.pop(0)
        self._publish_path_points(pts)
        self.get_logger().info(
            f"进段: 已发布 1 条, 还剩 {len(self._approach_segs)} 条, "
            f"终点 ({pts[-1][0]:.2f}, {pts[-1][1]:.2f})")

    def _plan_initial_approach(self, path_px):
        """规划「机器人当前位置 → 覆盖路径起点」的进段路线(拐点列表)

        原来这段直接拼在 /full_path 最前面, 地图上会显示成「当前位置 → 起点」的一条线。
        现在只用于执行(由 _publish_approach_segment 逐条 /global_path 下发),
        不并入覆盖路径: /full_path、段表、段进度都只含覆盖段 —— 否则 App 地图会多画
        一条进段线, 段号与进度也会整体偏移。

        路线形状交给 _plan_approach_route: 直线优先, 直线被挡才退轴向台阶(横平竖直)、
        再退 A* 绕障。为什么直线优先 —— 开阔区里直线最短(2026-10-13 用户要求"作业开始去
        作业起点走直线"); 而在有遮挡、必须绕行时仍尽量横平竖直, 因为磨盘在受理「开始作业」
        那一拍就转着(见 region_server._set_vfd), 斜线会在未磨过的地面留下斜痕。

        Returns:
            []   已在起点附近 / 无位姿 / 无地图: 不需要进段, 交给执行端兜底;
            None 规划失败(调用方必须拒绝下发);
            list 可行路线拐点, 首点 = 机器人当前位置, 末点 = 覆盖起点。
        """
        if self.robot_x is None or not path_px:
            return []               # 还没收到位姿: 由执行端兜底
        if self.obstacle_mask is None or self.map_origin is None:
            return []               # 无地图: 无从规划
        src = (float(self.robot_x), float(self.robot_y))
        dst = (float(path_px[0][0]), float(path_px[0][1]))
        straight = math.hypot(src[0] - dst[0], src[1] - dst[1])
        if straight <= self.APPROACH_MIN_DIST:
            # 已在起点附近: 不规划进段。阈值与 path_follower.go_to_start_dist_m 对齐,
            # 否则执行端会为一段几厘米的进段进入 GO_TURN/GO_DRIVE 状态机
            return []

        axis = (self._row_axis_of(path_px[0], path_px[1])
                if len(path_px) > 1 else 'x')
        route, reason = self._plan_approach_route(src, dst, axis)
        if route is None:
            log_error(
                self,
                f"进段规划失败({reason}): 机器人 ({src[0]:.2f}, {src[1]:.2f}) → 路径起点 "
                f"({dst[0]:.2f}, {dst[1]:.2f}) 无可行路线(直线距离 {straight:.2f}m), "
                f"已拒绝下发路径。请把起点角选在机器人所在的连通区域, "
                f"或清除夹在中间的障碍")
            return None

        length = self.calculate_path_length(route)
        self.get_logger().info(
            f"进段已规划({reason}): {len(route)} 拐点 {length:.2f}m "
            f"(机器人→起点直线 {straight:.2f}m, 绕行 {length - straight:+.2f}m)")
        return route

    def _build_segments(self, path_px):
        """将覆盖路径拆成段，每段 = 相邻两点，插值密化。

        path_px 已经是世界坐标 (米), 直接使用
        """
        self.segments = []
        density = self.PATH_POINT_DENSITY  # 米步长 (世界坐标)

        for i in range(len(path_px) - 1):
            self.segments.append(densify_segment(path_px[i], path_px[i+1], density))

        self.get_logger().info(f"已拆分为 {len(self.segments)} 段（第0~{len(self.segments)-1}段）")

    def _append_segment(self, parent_pt, p):
        """增量追加一段(相邻两点)到 self.segments, 插值密化口径与 _build_segments 一致

        增量规划每来一个新拐点就补一段。只 append, 绝不改动已发布的段 —— 机器人可能
        正走在段 N 上, 追溯改写会让它半路掉头。零长度段(重复拐点)直接跳过。
        """
        if parent_pt is None:
            return
        p0 = np.array(parent_pt, dtype=float)
        p1 = np.array(p, dtype=float)
        if float(np.linalg.norm(p1 - p0)) <= 1e-9:
            return
        self.segments.append(densify_segment(parent_pt, p, self.PATH_POINT_DENSITY))

    def _publish_path_points(self, pts):
        """把一条点列(一段的密化点)发到 /global_path

        抽出来给"进段"复用: 进段与覆盖段必须走同一条 /global_path, 执行端才不需要为
        进段加任何分支 —— 它只认"收到路径就走, 到点回 /segment_done"(见 path_follower
        的 _path_cb / FOLLOW 到达分支)。这里只发路径, 不报进度、不落断点: 段号口径
        始终是作业段号, 不能被进段搅乱。
        """
        path_msg = Path()
        path_msg.header.frame_id = 'map'
        path_msg.header.stamp = self.get_clock().now().to_msg()

        # 每个执行段本来就是一条相邻拐点之间的直线。历史密化点只保留
        # 兼容性；当前 path_follower 只读首末点。压掉共线中间点，可将
        # 单段消息从数百个 PoseStamped 降到 2 个。
        compact = compact_collinear_points(pts)
        for i, (wx, wy) in enumerate(compact):
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.pose.position.x = wx
            pose.pose.position.y = wy
            # 单位四元数兜底: 末点没有"下一点"可算朝向, 若不给 w 就留下 (0,0,0,0) ——
            # 非单位/零四元数不合法, 未来若有消费方解 yaw 会得到无意义值。
            # 执行端 _path_cb 只读 position, 朝向目前无人用 (nav_server 那版干脆全填 w=1.0)。
            pose.pose.orientation.w = 1.0
            if i < len(compact) - 1:
                nx, ny = compact[i+1]
                dx, dy = nx - wx, ny - wy
                yaw = math.atan2(dy, dx)
                pose.pose.orientation.z = math.sin(yaw/2)
                pose.pose.orientation.w = math.cos(yaw/2)
            path_msg.poses.append(pose)

        self.path_pub.publish(path_msg)

    def _publish_segment(self, idx):
        """发布单段到 /global_path, 同时发布进度标签"""
        seg = self.segments[idx]
        total = len(self.segments) - 1
        self._publish_path_points(seg)
        self._publish_progress(idx, total)
        # 每推进一段把现场落一次盘(节流): 断电时最多丢最后 2s 的进度
        self._save_checkpoint()
        self.get_logger().info(f"段 {idx}/{total} 已发布，"
                               f"共 {len(seg)} 个点，"
                               f"终点: ({seg[-1][0]:.2f}, {seg[-1][1]:.2f})")

    def _publish_progress(self, idx: int, total: int):
        """发布当前段进度: '3/15 已完成 20%'

        文本格式是跨模块契约, 有两处消费方, 改动需同步:
          - region_server._parse_segment_progress (正则 "N/M 已完成 P%", 见 protocol.py
            TOPIC_SEGMENT_PROGRESS 注释) —— 它据此判定作业是否完成;
          - App 侧 GrinderUtils.parseSegmentProgress (AutoFragment 显示"剩余 N 段")。
        百分比按"已下发的段"折算且封顶 99%: 最后一段只是下发、机器人还没走完, 真正的
        100% 由 segment_done_callback 在全部段执行完后补发。

        增量规划下 total 会随后台补齐而变大(如 1/4 → 1/20), 直接折算会让进度条倒退;
        取历史最大值保证只增不减(仍封顶 99%)。App 的"剩余 N 段"仍按当前 total 显示,
        会随规划补齐而波动, 属预期。
        """
        raw = min(99, int(idx * 100 / total)) if total > 0 else 0
        pct = max(raw, self._progress_hi)
        self._progress_hi = pct
        self.progress_pub.publish(String(data=f"{idx}/{total} 已完成 {pct}%"))

    # 段标签只用于 RViz/主控总览显示, 超过该数量就等间隔抽样:
    # 全图模式下带避障绕行的路径可达数千段, 逐段发标签会让 /segment_labels 消息
    # 和主控状态快照(每帧 JSON 都带全部标签)体积失控。
    MAX_SEGMENT_LABELS = 800

    def _publish_segment_labels(self):
        """发布每段的标签 MarkerArray（TEXT_VIEW_FACING），标签是段号，居中显示"""
        if not self.segments:
            return

        step = max(1, math.ceil(len(self.segments) / self.MAX_SEGMENT_LABELS))
        marker_array = MarkerArray()
        for idx, seg_world in enumerate(self.segments):
            if idx % step:
                continue
            if len(seg_world) < 2:
                continue

            # 段中点世界坐标（首尾平均）
            wx0, wy0 = seg_world[0]
            wx1, wy1 = seg_world[-1]
            mid_x = (wx0 + wx1) / 2.0
            mid_y = (wy0 + wy1) / 2.0

            marker = Marker()
            marker.header.frame_id = 'map'
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = 'segment_labels'
            marker.id = idx
            marker.type = Marker.TEXT_VIEW_FACING
            marker.action = Marker.ADD
            marker.pose.position.x = mid_x
            marker.pose.position.y = mid_y
            marker.pose.position.z = 0.05
            marker.pose.orientation.w = 1.0
            marker.scale.z = 0.12        # 文字高度（地图坐标单位，约12cm）
            marker.color.a = 1.0
            marker.color.r = 1.0
            marker.color.g = 1.0
            marker.color.b = 0.0          # 黄色，与绿色路径线形成对比
            marker.text = str(idx)
            marker_array.markers.append(marker)

        self.segment_labels_pub.publish(marker_array)
        self.get_logger().info(
            f"已发布 {len(marker_array.markers)} 个段标签到 /segment_labels")

    def _publish_full_path(self, path_px):
        """发布完整覆盖路径为 Marker LINE_STRIP（RViz 总览）

        path_px 已经是世界坐标 (米), 直接使用
        """
        m = Marker()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'full_path'
        m.id = 0
        m.type = Marker.LINE_STRIP
        m.action = Marker.ADD
        m.scale.x = 0.02
        m.color.a = 1.0
        m.color.r = 0.0; m.color.g = 1.0; m.color.b = 0.0
        m.pose.orientation.w = 1.0

        # RViz LINE_STRIP 上限约 2000 点；末点必须保留，否则路径末端被截断
        step = max(1, math.ceil(len(path_px) / 2000))
        last = len(path_px) - 1
        for i, (x, y) in enumerate(path_px):
            if i % step != 0 and i != last:
                continue
            p = Point()
            p.x = float(x)
            p.y = float(y)
            p.z = 0.0
            m.points.append(p)

        self.full_path_pub.publish(m)
        self.get_logger().info(f"完整路径已发布到 /full_path（用于 RViz 总览）")

    # ============================================================
    # 覆盖路径生成（24 种方案 0~23）
    # ============================================================
    def _region_edge_margin(self):
        """选区边界内缩量(米) —— region_edge_margin 参数; <0 = 自动取半个作业宽

        让"车体中心轨迹"离框选区域 4 边不小于这个距离。自动档 = WORKING_WIDTH/2
        (磨盘半径), 末行的磨盘边缘正好扫到选区边界; **不复用安全半径 clearance_r**
        —— 那是障碍膨胀口径(2.0m), 窄选区会被整体缩没(见 __init__ 参数注释)。
        缩多少由参数给, 每次生成路径时实时读取。
        """
        m = float(self.get_parameter('region_edge_margin').value)
        return self.WORKING_WIDTH * 0.5 if m < 0.0 else m

    def _region_block_mask(self):
        """遮挡判定掩码 = 障碍掩码(含分区禁区) ∪ 区域边界外(含边界内缩带), 供覆盖路径裁剪与 A* 绕行共用

        几何覆盖路径按区域外接矩形生成(_region_corners), 斜带/L 形分区四角会伸到分区外,
        所以把"框选区域外"也当成障碍: 路径采样点与 A* 绕行都只在多边形内部活动,
        最终路径严格不越界。全图模式(不框选)区域本身就是空闲栅格包围盒,
        无需再裁, 返回 None 让调用方直接用障碍掩码。
        """
        if self.region_is_whole_map or self.obstacle_mask is None:
            self._region_connect_val = None
            self._region_chord_val = None
            return None
        poly = self.selected_region_polygon_point
        if not poly or len(poly) < 3:
            self._region_connect_val = None
            self._region_chord_val = None
            return None
        margin = self._region_edge_margin()
        key = (tuple((round(float(p[0]), 6), round(float(p[1]), 6)) for p in poly),
               self.obstacle_mask.shape,
               (float(self.map_origin[0]), float(self.map_origin[1])),
               float(self.map_resolution),
               float(margin))
        if key != self._region_mask_key:
            self._region_mask_key = key
            region = _polygon_mask(
                poly, self.map_origin, self.map_resolution, self.obstacle_mask.shape)
            # 选区边界也要按 margin 内缩(自动档 = 半个作业宽, 见 _region_edge_margin):
            # 路径是"车体中心"的轨迹, 让它离选区 4 边不小于 margin, 磨盘边缘正好扫到
            # 边界、车体也不会大幅探出选区。**不再复用障碍膨胀的安全半径** —— 那个口径
            # (2.0m) 对窄选区过大, 会把选区整体缩没、排不出任何一行(2026-09-29 现场)。
            # 参数/工作宽一变本掩码自动重算(见 _region_mask_key 已含 margin)。
            if margin > 0.0:
                region = ~inflate_mask(~region, margin, self.map_resolution)
            block = self.obstacle_mask | ~region
            # 只保留最大连通自由区: 区域边界与地图障碍会夹出大量 1~2 格宽的封闭碎片
            # (远窄于磨盘, 扫也扫不到)。若把它们当可通行区, 覆盖路径可能先进碎片小岛,
            # tip 困在岛里 → 其后整片区域的自由段全部判为 A* 不可达而被丢弃
            # (实测某些起点角裁剪后只剩 2 个点)。把非最大连通域并入障碍后, 起点必然
            # 落在最大连通域内, 后续自由段都能接上, 路径也天然不会钻进碎片。
            # 无 cv2 时这两步(连通分量 + 腐蚀)整体跳过: 掩码仍是"障碍 ∪ 选区外",
            # 不越界/不穿障的性质不变, 只是少了孤立碎片过滤、且连接判据退回硬掩码
            # (退回后可能重现 2026-09-13 那类零星自相交, 见下方软掩码说明)。
            islands = None
            island_cells = 0
            if cv2 is not None:
                n_labels, labels = cv2.connectedComponents(
                    (~block).astype(np.uint8), connectivity=4)
                if n_labels > 2:
                    counts = np.bincount(labels.ravel())
                    counts[0] = 0                      # 0 号是障碍背景, 不参与比较
                    main_label = int(counts.argmax())
                    islands = labels != main_label
                    island_cells = int(islands.sum())
                    block = block | islands
            else:
                log_warn(self, "无 cv2: 区域裁剪掩码跳过孤立碎片过滤与连接软掩码"
                               "(路径仍不越界/不穿障, 可能多绕一小段)")
            self._region_mask_val = block
            # 浅折点合并用的"软"掩码: 选区边界与硬掩码同口径(仍按 margin 内缩),
            # 但障碍取**未按安全半径膨胀**的 base_obstacle_mask。合并容差只有
            # merge_tol_m(默认 0.10m) —— 弦线最多偏离原折线 0.10m, 而硬掩码圈出的
            # 安全半径有 clearance_r(2.0m), 离真障碍仍有余量。用硬掩码校验的话, 贴
            # 膨胀带的微台阶一个都删不掉, 一个绕行被拆成十几段(App 段号 25~36)。
            base = getattr(self, 'base_obstacle_mask', None)
            self._region_chord_val = None if base is None else (base | ~region)
            # 连接判据用的"软"掩码: 把"区域外"腐蚀一圈(即选区外紧贴边界的那一圈算
            # 可通行), 供 DetourTrimmer 判断跨段连接是否可直连。
            # 为什么需要: 多边形按"格中心在内"光栅化, 边界上有 1 格量化误差, 相邻两行
            # 行末的连线常常只擦过一个"区域外"格 → 被判穿障 → 只能退回最小(1 格=5cm)
            # 直角绕行, 而该绕行的平行段恰好横跨下一整行 → 路径自相交(2026-09-13 112
            # 现场两块选区各 1 处, 实测修好后交叉 1→0 处、里程还短了 0.1m)。
            # 放宽的只是这一圈(掩码已含车宽/工作宽安全半径, 该圈内本来就没有真障碍),
            # 且只作用于跨段连接; 自由段切分与 A* 回退仍用硬掩码, 覆盖范围/行切段不变。
            if cv2 is not None:
                soft_out = cv2.erode((~region).astype(np.uint8),
                                     np.ones((3, 3), np.uint8)).astype(bool)
                connect = self.obstacle_mask | soft_out
                if islands is not None:
                    # 与硬掩码同口径地屏蔽孤立碎片; 注意别把"硬掩码里本就不可通行"的格子
                    # (label 0, 含刚放宽的那一圈)算进来, 否则软掩码等于没放宽
                    connect = connect | ((labels != 0) & islands)
                self._region_connect_val = connect
            else:
                # None → DetourTrimmer 退回用硬掩码判连接(见其 connect_mask 入参)
                self._region_connect_val = None
            self.get_logger().info(
                f"区域裁剪掩码已生成: {len(poly)} 顶点多边形, "
                f"边界内缩 {margin:.3f}m, "
                f"区域外格子 {int(block.sum() - self.obstacle_mask.sum())} 个 "
                f"(含孤立碎片 {island_cells} 个已并入障碍)")
        return self._region_mask_val

    def _region_connect_mask(self):
        """跨段连接判据用的软掩码(选区外最外一圈算可通行); 无框选区域时为 None

        必须与 _region_block_mask() 配套使用 —— 由它一并算出并缓存。
        """
        return self._region_connect_val

    def _region_chord_mask(self):
        """浅折点合并用的软掩码(障碍不膨胀、选区边界仍严格); 无框选区域时为 None

        只给 DetourTrimmer 合并浅折点时校验"弦线"用(见 plan_detour._merge_one),
        其余判据(自由段切分、连通分量、A* 绕行)仍用硬掩码, 覆盖范围与绕行不变。
        无框选区域时返回 None → DetourTrimmer 退回与硬掩码同一份。
        """
        return self._region_chord_val

    def _score_geom_free_length(self, geom, block_mask, min_run_m, sample_step=0.1):
        """几何折线在裁剪掩码上密化采样, 返回"长度≥min_run_m 的连续自由段"总长(米)。

        仅用于行距相位择优(便宜的粗估, 不做绕行接续): 等行距扫描格网若与障碍带
        重合(如实测: 0.77m 行距时某一行恰好整行砸在横贯分区的黑墙上), 该行被整
        丢弃后, 它与上一行之间会空出近一整条行距的可作业带; 相位不同, 落在墙上
        的行位置也不同, 用本评分挑出吃掉空闲带最少的相位。
        """
        if not geom or len(geom) < 2:
            return 0.0
        total = 0.0
        cur = 0.0
        h, w = block_mask.shape
        prev_blocked = True
        for i in range(len(geom) - 1):
            ax, ay = geom[i]
            bx, by = geom[i + 1]
            seg_len = math.hypot(bx - ax, by - ay)
            n = max(2, int(seg_len / sample_step) + 1)
            for k in range(n):
                t = k / (n - 1)
                col, row = world_to_px(ax + (bx - ax) * t, ay + (by - ay) * t,
                                       self.map_origin, self.map_resolution, h)
                blocked = col < 0 or col >= w or row < 0 or row >= h or bool(block_mask[row, col])
                if blocked:
                    if not prev_blocked and cur >= min_run_m:
                        total += cur
                    cur = 0.0
                    prev_blocked = True
                else:
                    cur += sample_step if k > 0 else 0.0
                    prev_blocked = False
        if not prev_blocked and cur >= min_run_m:
            total += cur
        return total

    def _best_phased_s_rote(self, transformer, c4, corner, horizontal,
                            with_co, cover_width, block_mask, min_run_m):
        """弓字形/错位光栅的行距相位择优。

        把扫描格网沿"行推进方向"平移 φ ∈ {0, ¼, ½, ¾ 行距}, 生成 4 套候选
        几何路径, 用区域裁剪掩码评分, 取自由覆盖最长者。φ=0 即旧行为, 永远
        作为候选之一, 故无障碍时结果不会比原来差。

        平移方向只能是"区域内侧"(见下), 不能向外 —— 向外会把首行(起点行)推出
        区域, 首行被裁掉后路径改从下一行开始, 而牛耕相邻行方向相反, 起点就跑到
        对角去, 与所选方案(起点角)对不上号。
        """
        base_quad = _quad_for_s_rote(c4, corner, horizontal=horizontal)
        if block_mask is None:
            return _s_rote_world(transformer, base_quad, with_co, cover_width), 0.0
        # 行推进方向: 横向扫描时行沿 v 推进, 纵向扫描时沿 u 推进 (u/v 为区域自身坐标轴)
        u, v = _quad_axes(c4)
        # 起点角所在侧 = 首行所在侧, 相位只能朝区域内侧平移:
        #   横向: 角 2右上/3左上 → 首行在 b 正方向侧, 只向 v 负方向; 角 0左下/1右下 → 向 v 正方向
        #   纵向: 角 1右下/2右上 → 首列在 a 正方向侧, 只向 u 负方向; 角 0左下/3左上 → 向 u 正方向
        inward = -1.0 if (corner in (2, 3) if horizontal else corner in (1, 2)) else 1.0
        step = v if horizontal else u
        sx, sy = inward * step[0], inward * step[1]
        best_geom, best_score, best_phi = None, -1.0, 0.0
        for phi in (0.0, with_co * 0.25, with_co * 0.5, with_co * 0.75):
            quad = [(x + sx * phi, y + sy * phi) for x, y in base_quad]
            geom = _s_rote_world(transformer, quad, with_co, cover_width)
            score = self._score_geom_free_length(geom, block_mask, min_run_m)
            if score > best_score + 1e-6:
                best_geom, best_score, best_phi = geom, score, phi
        if best_phi > 1e-9:
            self.get_logger().info(
                f"行距相位择优: 平移 {best_phi:.2f}m (1/{with_co / best_phi:.0f} 行距), "
                f"预计区内覆盖 {best_score:.1f}m")
        return best_geom, best_phi

    def _coverage_geometry(self):
        """纯几何牛耕路径生成(世界坐标, 米) —— 不含避障裁剪。

        避障裁剪交给 DetourTrimmer 增量做(见 _start_coverage_plan): 这里只负责
        "所选方案 + 区域 → 几何折线", 与地图障碍无关。

        Returns:
            (geom, block_mask, min_run_m); geom 为 None 表示区域非法/过小, 调用方报错返回
        """
        if not self.selected_region_polygon:
            log_error(self, "未选择区域！")
            return None, None, None
        width = self.WORKING_WIDTH  # 世界坐标(米)，与 or_points 单位一致
        transformer = Coordinateself()

        # 归一化: 任意顶点数/顺序 → **区域自身坐标系**下的四角 [左下, 右下, 右上, 左上]
        # (u 沿区域首边、v 与之正交, 见 coverage_geom._region_corners): 牛耕路径的行因此
        # 与区域的边平行, 旋转过的矩形区域不会被世界轴方向的行走斜穿。
        # 轴对齐矩形(含全图模式的空闲栅格包围盒)与旧的轴对齐包围盒结果一致。
        c4 = _region_corners(self.selected_region_polygon_point)
        cl, cr, tr, _tl = c4
        span_u = math.hypot(cr[0] - cl[0], cr[1] - cl[1])
        span_v = math.hypot(tr[0] - cr[0], tr[1] - cr[1])
        if span_u < 0.05 or span_v < 0.05:
            log_error(self, "选中区域过小，无法生成路径")
            return None, None, None

        v = self.variant % 24
        corner = v % 4  # 0左下 1右下 2右上 3左上
        # 起点角严格取自所选的方案: 方案表就是「起点角 + 扫描方向」, App 的预览与文案
        # 也按同一张表展示 —— 任何"按机器人当前位置就近换角"都会让实际路径与所选方案
        # 对不上号。机器人离起点远时由执行端的"前往起点"过渡段自行走过去。

        # 框选模式下把"区域外"并入障碍掩码 → 路径与绕行都严格限制在多边形内。
        # 提前取出: 行距相位择优(_best_phased_s_rote)也要用它评分
        block_mask = self._region_block_mask()
        # 框选模式才启用碎片段过滤: 区域边界与地图障碍夹出的 1~2 格宽碎片(远窄于磨盘)
        # 本身是封闭小岛, 纳入路径会把 tip 困住 → 其后整片区域被判不可达而丢弃
        #
        # 门槛默认取"一个行距"而不是两个(2026-09-13 真实地图实测): 两个障碍之间只要
        # 留出能磨一道的空隙(≥1 行距), 就该把它当正常自由段接进去, 否则两个障碍带会
        # 在掩码里连成一条长坎 —— 车被迫一次大绕行, 那段空隙也漏磨。取 2 倍行距时实测
        # (112 现场): 柱子与东侧小障碍之间的 1.20m 空隙被丢弃, 横移 0.85m、平行段
        # 4.72m; 改成 1 倍后拆成两次小绕行(横移 0.55m、平行段 2.07m), 空隙正常磨到,
        # 代价是全程多走 ~1.5m。倍数由参数 short_run_ratio 给(见 __init__), 现场可调。
        min_run_m = 0.0
        if block_mask is not None:
            ratio = max(0.0, float(self.get_parameter('short_run_ratio').value))
            min_run_m = max(0.2, self.WORKING_WIDTH * ratio)
            self.get_logger().info(
                f"碎片段门槛 {min_run_m:.2f}m "
                f"(行距 {self.WORKING_WIDTH:.2f}m × short_run_ratio {ratio:.2f})")

        if v < 8:
            # 弓字形: v<4 横向扫描 / v>=4 纵向扫描
            # 区域模式做行距相位择优: 防止某一行恰好整行砸在横贯区域的障碍带上、
            # 墙根前空出近一行距的可作业带 (0.77m 大行距时肉眼明显)
            final_path, _phi = self._best_phased_s_rote(
                transformer, c4, corner, horizontal=(v < 4),
                with_co=width, cover_width=None,
                block_mask=block_mask, min_run_m=min_run_m)
        elif v < 16:
            # 螺旋: 区域先沿自身四边外扩 w/2, 最外圈才落在真实边界上
            # (否则沿边会留一整圈半磨盘宽的漏磨)
            padded = _pad_quad(c4, width / 2.0)
            # 起点角旋到 index 0 (o_rote 自 or_points[0] 起绕)
            quad = [padded[(corner + k) % 4] for k in range(4)]
            final_path = transformer.o_rote(quad, width)
            if v >= 12:
                # 12~15 内圈→外圈: 反向即由中心绕出、在该角收尾
                final_path = list(reversed(final_path))
        else:
            # 错位交错光栅: 行距减半 → 相邻行 50% 重叠 (收边余量仍按真实磨盘宽度 width)
            final_path, _phi = self._best_phased_s_rote(
                transformer, c4, corner, horizontal=(v < 20),
                with_co=width * 0.5, cover_width=width,
                block_mask=block_mask, min_run_m=min_run_m)

        # 行末三个短折线本意是近似圆弧，但执行端逐段发布，实际会变
        # 成多次“停稳 + 原地转向”。在障碍裁剪前先折叠为一条换行段；
        # 螺旋路径保持原几何。
        if v < 8 or v >= 16:
            before = len(final_path or [])
            final_path = collapse_short_connector_chains(
                final_path or [],
                long_run_min_m=max(3.0, width * 2.0),
                max_chain_m=max(2.0, width * 2.0),
            )
            if final_path and len(final_path) < before:
                self.get_logger().info(
                    f"换行短链折叠: {before} → {len(final_path)} 点")

        # 贴边补扫: 主路径走完后沿边界内缩 w/2 补扫一圈, 收掉方形角与端边漏磨
        #   (开关来自 /edge_sweep, 与 app/services/sim_data.py 行为一致)
        # 选区边界内缩后就别补了: 补扫圈走在内缩带里(离边界只有 w/2, 小于内缩量),
        # 会被掩码整圈裁掉 —— "把磨盘外缘压到真实边界上"与"车体不探出选区"本身冲突,
        # 二选一时以边界内缩为准(要恢复原行为把 region_edge_margin 设 0)。
        if self.edge_sweep and final_path:
            if block_mask is not None and self._region_edge_margin() > 0.0:
                self.get_logger().info(
                    f"选区边界已内缩 {self._region_edge_margin():.3f}m, "
                    f"贴边补扫圈落在禁行带内, 本次跳过")
            else:
                final_path = list(final_path) + _gen_edge_sweep(
                    self.selected_region_polygon_point, self.WORKING_WIDTH, corner)

        # 去掉相邻重合点: 螺旋最内圈尺寸恰为作业宽度时, "跨圈入点"与上一收边点重合,
        # 会在 _build_segments 里生成一个 0 长度的空段 (机器人原地"到达")。
        if final_path:
            dedup = [final_path[0]]
            for p in final_path[1:]:
                if abs(p[0] - dedup[-1][0]) > 1e-9 or abs(p[1] - dedup[-1][1]) > 1e-9:
                    dedup.append(p)
            final_path = dedup

        if len(final_path) < 2:
            log_error(self, f"路径生成失败 (variant={v})")
            return None, None, None

        # 框选模式下把"区域外"并入障碍掩码 → 路径与绕行都严格限制在多边形内;
        # 全图模式(mask 为 None)直接用障碍掩码。掩码已按车宽/工作宽膨胀(见
        # _update_plan_mask), 故绕行线离真实障碍面留出安全半径, 不会贴上去
        if block_mask is None:
            block_mask = self.obstacle_mask
        return [list(point) for point in final_path], block_mask, min_run_m

    def _regenerate_path(self) -> bool:
        """收到方案切换后重新生成并发布, 返回是否成功"""
        self._refresh_map_if_changed()
        geom, block_mask, min_run_m = self._coverage_geometry()
        if not geom:
            log_error(self, "重新生成路径失败！")
            return False
        # 同 region_callback: 只算几何, 避障交给增量滚动规划(首窗同步下发第 0 段)。
        # 切方案只重发待走段, 不置 publishing(作业是否在跑看 start/stop)
        if not self._start_coverage_plan(geom, block_mask, min_run_m):
            log_error(self, "重新生成路径失败: 首个窗口内未算出可走路径")
            return False
        return True

    def _republish_current_path(self):
        """重发当前完整路径 + 段标签(不改动逐段发布状态)

        同值重选方案(或后端补推设置)时本节点不必重算, 但 /full_path 是后端与 App
        获取路径的唯一来源(后端已不再本地兜底生成), 不发就会让 App 停在旧路径上。
        """
        if not self.last_path_px:
            return
        self._publish_full_path(self.last_path_px)
        self._publish_segment_labels()
        self.get_logger().info(
            f"方案未变({self.variant}), 重发当前路径 {len(self.last_path_px)} 拐点")

    def calculate_path_length(self, path_px):
        """path_px 已经是世界坐标 (米), 直接计算距离"""
        if len(path_px) < 2:
            return 0.0
        length = 0.0
        for i in range(1, len(path_px)):
            dx = path_px[i][0] - path_px[i-1][0]
            dy = path_px[i][1] - path_px[i-1][1]
            length += math.hypot(dx, dy)
        return length


# 规划参数文件(由后端参数设置页保存时渲染, 见 app/services/robot_param_apply.py)。
# 由节点自己定位并注入 --params-file, 而不是写进启动命令(start.sh / seg_planner_ctl.sh):
# 后者会把"参数来源"分散到多处, 漏改一处就会"部署启动"与"重启启动"读不同参数
# (同类漂移事故见 path_follower.py 里的说明)。落点**与写入侧同口径**(不再写死 ~/ros_ws),
# 见 paths.node_params_path()。
_PARAMS_FILE = paths.node_params_path('SEGMENT_PLANNER_PARAMS_FILE', 'segment_planner.yaml')


def _ros_args():
    """参数文件存在才注入; 缺失返回 None(退回下面 declare_parameter 的默认值)"""
    if not os.path.isfile(_PARAMS_FILE):
        return None
    return sys.argv[1:] + ['--ros-args', '--params-file', _PARAMS_FILE]


def main():
    rclpy.init(args=_ros_args())
    planner = SegmentPlanner()
    try:
        rclpy.spin(planner)
    except KeyboardInterrupt:
        planner.get_logger().info("关闭")
    finally:
        planner.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
