"""导航 Action Server — /nav_cmd_group (完整实现, 对齐 sbRos action_nav.py + master_panel)

协议 (对齐 Ros1 sbRos action_nav.py 客户端):
  Goal.req_msg JSON:
    {"cmd_id":"0x1401","is_forward":1,"target":{"x":..,"y":..,"theta":..}}  开始导航(点选)
    {"cmd_id":"0x1404"}                                                      停止导航
  Feedback JSON: {"progress":0~100,"stage":"..","obstacle_detected":false,"obstacle_distance":0.0}
  Result   JSON: {"status":"success","progress":100,"msg":"到达目标点"}  成功
                 {"status":"error","progress":N,"msg":"..","protocol_res":..}  失败

执行 (对齐 master_panel._on_start / _on_stop):
  start: 置信度≥80 门槛 → 避障规划(有地图时) → mode=auto → confirm_init
         → /global_path(路线第 0 段) → cmd=start
  stop : cmd=stop → mode=manual
  进度: 订阅 /odom_base 计算与目标距离 → progress; 进入到达圈(<0.15m)后需连续停稳≥1s
        才判定"到达"(成功/超时/取消一律下发 stop); 到达圈内 >30s 未停稳 → 兜底强停并报失败
  结束: 总时长按距离自适应(下限 60s, 上限 1h 兜底); 另有停滞看门狗 —— 连续 30s 距离
        无改善即判失败(停障等待与到达圈内不计), 避免"卡住也要空跑到总超时"

点对点路线避障 (2026-09-11):
  原实现把"机器人→目标"两点连直线插值成 /global_path, 全程无避障, 只能靠执行端停障
  在障碍前干等。现改为读栅格地图(与 segment_planner 同一套 map_store)做 A* 避障规划。
  注意执行端 FOLLOW 只把一条路径的**首末点**当直线跟踪(中间点全部忽略), 所以折线必须
  逐段下发 —— 段间靠执行端 /segment_done 推进, 与 segment_planner 逐段发布同一机制。
  规划不出通路时拒绝下发并报错(宁可不动也不硬穿); 车机还没拿到地图时退回两点直连。
  2026-09-13: 障碍掩码同时并入地图分区里的障碍区(App 显示名「禁区」, type=FORBIDDEN),
  与 segment_planner 同口径 —— 点选到障碍区里/穿过障碍区的路线一律绕开。

用法: ros2 run robot_actions nav_server
"""
import json
import math
import threading
import time

from std_msgs.msg import Empty, Float32, Int8, String
from nav_msgs.msg import Odometry, Path

from interface_package.action import CommonInterface

from .. import state
from ..base import ActionNodeBase, conf_to_percent
from ..loc_health import assess_localization
# error/warn 走 sb_ros_log 固定调用点 (Cython .so 下同函数内 info/error 混用会抛 ValueError)
from ..map_state import MapStateMixin
from ..map_store import load_forbidden_mask, load_occupancy, map_mtime
from ..path_planner import densify_segment, plan_free_route
from sb_ros_log.log import log_error, log_warn
from ..protocol import (
    CMD_NAV_GOTO, CMD_NAV_STOP, SERVER_NAV,
    TOPIC_CONFIDENCE, TOPIC_CONFIRM_INIT, TOPIC_GLOBAL_PATH,
    TOPIC_EXEC_STATE, TOPIC_MASTER_CMD, TOPIC_OBSTACLE_STATUS,
    TOPIC_LOC_STATUS, TOPIC_ODOM, TOPIC_SERVO_MODE, TOPIC_SEGMENT_DONE,
)

_ARRIVE_DIST = 0.15     # 到达判定距离 (m)
_NAV_ASSUMED_VX = 0.05  # 巡航前进速度 (m/s) —— 与 path_follower 的 vx 参数默认值一致;
                        # 现场调大/调小 path_follower.vx 时须同步改此值, 否则超时估算失真
_MIN_RUN_SEC = 60.0     # 导航最短执行时间 (近距离点选的下限)
_MAX_RUN_SEC = 3600.0   # 导航绝对上限 (兜底; 正常由停滞看门狗或到达判定提前结束)
_TIMEOUT_FACTOR = 1.5   # 自适应超时余量: 允许比"按巡航速度直航"慢 50%
_STALL_SEC = 30.0       # 连续 N 秒距离无改善判停滞 (停障等待/到达圈内不计)
_STALL_EPS = 0.05       # 距离改善判定阈值 (m)
_LOOP_SEC = 0.2         # 进度循环周期
_MIN_CONF_PERCENT = 80  # 开始导航置信度门槛
_LOC_SIGNAL_STALE_SEC = 3.0
_LOC_BAD_STOP_SEC = 3.0
_PATH_POINT_DENSITY = 0.05  # /global_path 段内插值步长 (m), 对齐执行端 _start_go_to
# 规划失败的用户可读文案 (App 直接把 msg 显示出来)
_PLAN_FAIL_MSG = {
    'dst_blocked': "目标点被障碍占据，附近没有可停靠的位置，无法规划路线",
    'src_blocked': "机器人当前位置被障碍围住，无法规划路线",
    'unreachable': "目标点与当前所在区域被障碍隔开，无法规划路线",
}
# 到达需"停稳确认"(2026-09-04 现场事故: 目标距0.14m, 判"到达"后执行端追航向自转~8min无兜底):
_SETTLE_LIN = 0.03      # 停稳线速度阈值 (m/s)
_SETTLE_ANG = 0.04      # 停稳角速度阈值 (rad/s, ~2.3°/s)
_SETTLE_CYCLES = 5      # 连续停稳周期数 (0.2s × 5 = 1s)
_ZONE_TIMEOUT = 30.0    # 进入到达圈后最长未停稳时间(s), 超时强制停止



class NavServer(ActionNodeBase, MapStateMixin):
    node_name = "nav_server"
    server_name = SERVER_NAV

    def __init__(self):
        super().__init__()
        state.bind(self)
        self._pub_mode = self.create_publisher(String, TOPIC_SERVO_MODE, 10)
        self._pub_cmd = self.create_publisher(String, TOPIC_MASTER_CMD, 10)
        self._pub_path = self.create_publisher(Path, TOPIC_GLOBAL_PATH, 10)
        self._pub_confirm = self.create_publisher(Empty, TOPIC_CONFIRM_INIT, 10)
        self._lock = threading.Lock()
        self._conf = 0.0
        self._conf_time = 0.0
        self._loc_status = None
        self._loc_status_time = 0.0
        self._robot = (0.0, 0.0)  # odom x, y
        self._motion = (0.0, 0.0)  # odom 线速度(m/s), 角速度(rad/s)
        self._obstacle = (False, 0.0)  # 执行端 /obstacle_status: (detected, distance)
        self.create_subscription(Float32, TOPIC_CONFIDENCE, self._conf_cb, 10)
        self.create_subscription(Int8, TOPIC_LOC_STATUS, self._loc_status_cb, 10)
        self.create_subscription(Odometry, TOPIC_ODOM, self._odom_cb, 10)
        # 执行端停障时只是零速、不发给任何人 → 上层无感。订阅 /obstacle_status 把它
        # 透传进 feedback, App 才能显示"遇到障碍已停车"。
        self.create_subscription(String, TOPIC_OBSTACLE_STATUS, self._obstacle_cb, 10)
        # 执行端作业态: 停止指令是单向话题, 丢包就停不下来 —— 靠它确认(见 base._send_stop_confirmed)
        self.create_subscription(String, TOPIC_EXEC_STATE, self._exec_state_cb, 10)

        # ---- 栅格地图 (点对点避障规划用) ----
        # 与 segment_planner 同源: 订阅 loc_server 在切换地图(0x1407)时下发的
        # /map_file + /map_yaml, 并按 mtime 热重载以跟上 /map/erase 改图;
        # 车宽/工作宽(0x1507)决定避障安全半径。字段/订阅/掩码重建都在
        # map_state.MapStateMixin(两边口径必须一致, 见该文件头)。
        # 拿不到地图时不拒绝导航, 退回两点直连(见 _plan_route)。
        self._init_map_state()
        self._init_map_subscriptions()

        # ---- 点对点路线 (折线逐段下发, 段间由执行端 /segment_done 推进) ----
        self._route = None    # 世界坐标折线 [(x, y), ...], None=当前没有导航路线
        self._seg_idx = 0     # 正在执行的段号 (route[_seg_idx] → route[_seg_idx+1])
        self.create_subscription(String, TOPIC_SEGMENT_DONE,
                                 self._segment_done_cb, 10)

    def _cancel_cb(self, goal_handle):
        # 停止指令是单向话题, 丢包时调用方完全无感 —— 公共骨架用确认版重发
        # (见 base._cancel_cleanup / _send_stop_confirmed)。取消接口给不出同步回执,
        # 未确认只记日志; App 侧的"停止导航"走的就是这条路径。
        self._cancel_cleanup("导航")
        return super()._cancel_cb(goal_handle)

    def _send_stop(self):
        """停止执行端, 并作废当前路线。

        作废是必须的: 导航结束后若还留着 _route, 一条迟到的 /segment_done(执行端刚
        走完上一段才发) 会把下一段重新发到 /global_path, 执行端 _path_cb 又会切进
        TURN 原地转向。导航的每条结束路径(到达/取消/停止/超时/停滞/异常)都走这里。
        """
        self._route = None
        super()._send_stop()

    # ---- 订阅/状态 (_conf_cb / _obstacle_cb / _obstacle_status / _send_stop
    #      与 region_server 逐字相同, 已提到 ActionNodeBase) ----
    def _odom_cb(self, msg):
        with self._lock:
            self._robot = (msg.pose.pose.position.x, msg.pose.pose.position.y)
            v = msg.twist.twist.linear
            self._motion = (math.hypot(v.x, v.y), abs(msg.twist.twist.angular.z))

    def _conf_cb(self, msg):
        with self._lock:
            self._conf = float(msg.data)
            self._conf_time = time.monotonic()

    def _loc_status_cb(self, msg):
        with self._lock:
            self._loc_status = int(msg.data)
            self._loc_status_time = time.monotonic()

    def _loc_health_now(self):
        with self._lock:
            conf = self._conf
            conf_t = self._conf_time
            status = self._loc_status
            status_t = self._loc_status_time
        return assess_localization(
            confidence_percent=conf_to_percent(conf),
            confidence_time=conf_t,
            loc_status=status,
            loc_status_time=status_t,
            now=time.monotonic(),
            min_confidence_percent=_MIN_CONF_PERCENT,
            signal_stale_s=_LOC_SIGNAL_STALE_SEC,
        )

    def _state(self):
        with self._lock:
            return self._conf, self._robot, self._motion

    # ---- 栅格地图 (与 segment_planner 共用 map_store; 订阅/热重载/掩码重建见 MapStateMixin) ----
    def _reload_map(self):
        """载图: PGM+YAML → 障碍栅格(并入分区禁区) → 规划掩码

        失败只记错误并置 map_loaded=False(不向上抛): 点选导航退回两点直连, 不因地图
        问题让整条链路不可用。热重载判据/掩码重建等公共部分见 map_state.MapStateMixin。
        """
        try:
            occ_map, self.map_origin, self.map_resolution = load_occupancy(
                self.MAP_FILE, self.YAML_FILE)
            # 分区障碍区(「禁区」, FORBIDDEN)并入障碍掩码: 点选导航同样要绕开它,
            # 与 segment_planner 的覆盖路径共用同一份 map_areas.json 口径
            forbidden_mask, forbidden_n = load_forbidden_mask(
                self.MAP_FILE, self.map_origin, self.map_resolution, occ_map.shape)
            self.base_obstacle_mask = (occ_map == 100)
            if forbidden_mask is not None:
                self.base_obstacle_mask = self.base_obstacle_mask | forbidden_mask
            self._update_plan_mask()
            self.map_loaded = True
            self._map_mtime = map_mtime(self.MAP_FILE, self.YAML_FILE)
            self.get_logger().info(
                f"导航地图加载完成: {self.MAP_FILE} "
                f"(obstacle={int(self.base_obstacle_mask.sum())}, "
                f"分区障碍区 {forbidden_n} 个, "
                f"分辨率={self.map_resolution}, 原点={self.map_origin})")
            self.get_logger().info(
                f"避障安全半径 {self.clearance_r:.3f}m "
                f"(车宽 {self.ROBOT_WIDTH:.2f} / 工作宽 {self.WORKING_WIDTH:.2f} 取大半), "
                f"膨胀后不可通行 {int(self.obstacle_mask.sum())} 格")
        except Exception as e:
            self.map_loaded = False
            log_error(self, f"加载地图时出错: {e}")

    # ---- 点对点路线规划 ----
    def _plan_route(self, tx, ty, rx, ry):
        """机器人当前位置 → 点选目标 的避障路线 → (route, reason)

        route 为世界坐标折线(首点=机器人位置, 末点=实际终点), 规划不出通路时为 None。
        终点会就近吸附: App 上手指点的坐标只有栅格精度(5cm), 点在墙边/贴墙家具上属
        正常操作, 吸附后取吸附点当实际终点(见 plan_free_route 的 snap_dst)。

        reason='no_map' 走的是退回分支: 车机还没拿到地图(地图只在切换地图 0x1407 时
        由 loc_server 下发, 本节点重启后可能还没收到) —— 退回两点直连保持原行为,
        否则一次丢包就会让"点选导航"整条链路不可用。
        """
        if self.map_loaded:
            self._refresh_map_if_changed()
        if not self.map_loaded or self.obstacle_mask is None:
            log_warn(self, "未加载地图, 点选导航退回两点直连(不避障)")
            return [[float(rx), float(ry)], [float(tx), float(ty)]], 'no_map'
        return plan_free_route((rx, ry), (tx, ty), self.obstacle_mask,
                               self.map_origin, self.map_resolution,
                               snap_rings=self._snap_rings(), snap_dst=True)

    @staticmethod
    def _route_length(route):
        """折线总长 (m)"""
        return sum(math.hypot(route[i + 1][0] - route[i][0],
                              route[i + 1][1] - route[i][1])
                   for i in range(len(route) - 1))

    def _route_remaining(self, x, y):
        """机器人到路线终点的剩余沿程距离 (m) —— 停滞看门狗的判据

        必须用沿程剩余而不是"到目标的直线距离": 绕障折线上机器人会先远离目标,
        按直线距离判会把正常绕行误判成"卡住"。执行端自转对准后位置不一定严格落在
        折线上, 故用"到本段终点的直线距离 + 后续各段长度"近似。
        """
        route = self._route
        i = self._seg_idx
        if route is None or i + 1 >= len(route):
            return 0.0
        rem = math.hypot(route[i + 1][0] - x, route[i + 1][1] - y)
        for k in range(i + 1, len(route) - 1):
            rem += math.hypot(route[k + 1][0] - route[k][0],
                              route[k + 1][1] - route[k][1])
        return rem

    # ---- 指令发布 ----
    def _publish_segment(self, idx):
        """下发路线第 idx 段 (route[idx] → route[idx+1]) 到 /global_path

        执行端 FOLLOW 只把一条路径的**首末点**当直线跟踪(中间点全部忽略), 所以避障
        折线必须逐段下发 —— 整条折线一次发过去会被"抄近路"直插终点, 等于没做规划。
        段内插值只是为了保持与原实现一致的路径密度(执行端只用首末点)。
        """
        from geometry_msgs.msg import PoseStamped
        p0, p1 = self._route[idx], self._route[idx + 1]
        dist = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        path = Path()
        path.header.frame_id = "map"
        path.header.stamp = self.get_clock().now().to_msg()
        for wx, wy in densify_segment(p0, p1, _PATH_POINT_DENSITY):
            pose = PoseStamped()
            pose.header.frame_id = "map"
            pose.pose.position.x = wx
            pose.pose.position.y = wy
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        self._pub_path.publish(path)
        self.get_logger().info(
            f"导航段 {idx}/{len(self._route) - 2} 已下发: "
            f"({p0[0]:.2f}, {p0[1]:.2f}) → ({p1[0]:.2f}, {p1[1]:.2f}), {dist:.2f}m")

    def _segment_done_cb(self, msg):
        """执行端走完一段 → 接着下发下一段 (与 segment_planner 逐段推进同一机制)

        最后一段不再推进: 到达判定交给 _execute 的进度循环(要连续停稳才认到达)。
        """
        if self._route is None or state.get_mode(self) != state.MODE_NAVIGATION:
            return
        nxt = self._seg_idx + 1
        if nxt >= len(self._route) - 1:
            return
        self._seg_idx = nxt
        self._publish_segment(nxt)

    def _start_nav(self, route):
        """复位执行端 → 下发路线第 0 段 → 令执行端开始"""
        # 先 stop 复位执行端: 框选区域后 path_follower 会因 /full_path 进入
        # GO_TURN/GO_DRIVE(走向清扫起点), 此时 _path_cb 见到这两个状态会直接丢弃
        # 新路径(只更新 path_pts 不重启状态机), 机器人停在原地 → 导航必然超时。
        # cmd=stop 把 state 拽回 IDLE, 使随后的 /global_path 生效。
        # 注意只能发 cmd(=path_follower 的开关), 不发 /mode=manual, 避免多余的模式抖动。
        self._pub_cmd.publish(String(data="stop"))
        self._pub_mode.publish(String(data="auto"))
        self._pub_confirm.publish(Empty())
        self._route = route
        self._seg_idx = 0
        self._publish_segment(0)
        self._pub_cmd.publish(String(data="start"))

    # ---- 导航进度 ----
    def _pub_fb(self, goal_handle, progress, stage="navigating",
                obstacle_detected=False, obstacle_distance=0.0):
        goal_handle.publish_feedback(CommonInterface.Feedback(feedback_msg=json.dumps(
            {"progress": progress, "stage": stage,
             "obstacle_detected": obstacle_detected, "obstacle_distance": obstacle_distance},
            ensure_ascii=False)))

    # ---- 执行 ----
    def _execute(self, goal_handle):
        req = self._parse_goal(goal_handle)
        cmd_id = str(req.get("cmd_id", ""))
        target = req.get("target", {}) or {}
        self.get_logger().info(f"收到导航指令: cmd_id={cmd_id}")

        try:
            if cmd_id == CMD_NAV_STOP:
                # 停止是安全动作: 一律执行, 不参与指令锁竞争(同 region_server 0x1504)。
                # 拿不到锁就拒 → 机器人在走却停不下来。
                # 发完要确认执行端真的退出作业态: 话题丢包时回执必须注明未生效,
                # 不能让上层(App)以为停好了 —— 2026-09-12 现场就是这么出的车
                # (停止确认 + 三种回执文案见 base._stop_confirmed_result)
                result = self._stop_confirmed_result("导航已停止")
                state.set_mode(self, state.MODE_IDLE)
                goal_handle.succeed()
                return result

            if cmd_id == CMD_NAV_GOTO:
                ok, reason = state.can_start(self, state.MODE_NAVIGATION)
                if not ok:
                    result = self._cmd_result(0, reason, success=False)
                    self.get_logger().info(f"导航中止: {reason}")
                    goal_handle.abort()
                    return result
                tx = float(target.get("x", 0)); ty = float(target.get("y", 0))
                raw_conf, (rx, ry), _ = self._state()
                conf_percent = conf_to_percent(raw_conf)
                loc_health = self._loc_health_now()
                if not loc_health.can_start:
                    reason = (
                        f"定位不可用({loc_health.state}/{loc_health.reason}, "
                        f"NDT {conf_percent}%)，无法开始导航"
                    )
                    result = self._cmd_result(0, reason, success=False)
                    self.get_logger().info(f"导航中止: {reason}")
                    goal_handle.abort()
                    return result
                # 规划到下发的全程持锁(防止规划期间被别的指令插进来); 之后的行驶循环不持锁。
                # 规划失败/未知 cmd 等提前返回都靠 command_lock 释放 —— 原先这里手工补了一次
                # state.unlock(), 再多一条提前返回就会漏写 → 永久持锁。
                with state.command_lock() as locked:
                    if not locked:
                        result = self._cmd_result(0, state.LOCK_BUSY_MSG, success=False)
                        self.get_logger().info(f"导航中止: {state.LOCK_BUSY_MSG}")
                        goal_handle.abort()
                        return result

                    # 点对点避障规划。规划不出通路 → 拒绝下发并报错: 宁可不动, 也不两点直连硬穿障碍。
                    route, plan_reason = self._plan_route(tx, ty, rx, ry)
                    if route is None:
                        reason = _PLAN_FAIL_MSG.get(
                            plan_reason, f"路线规划失败({plan_reason})")
                        log_error(self, f"导航中止: {reason} —— 机器人 ({rx:.2f}, {ry:.2f}) "
                                        f"→ 目标 ({tx:.2f}, {ty:.2f}) 无可行路线")
                        result = self._cmd_result(0, reason, success=False)
                        goal_handle.abort()
                        return result
                    # 终点可能被吸附到障碍旁的可站立格(点选只有栅格精度): 到达判定要用实际终点,
                    # 否则机器人停在吸附点、到原目标的距离永远进不了到达圈 → 空跑到超时
                    tx, ty = float(route[-1][0]), float(route[-1][1])
                    d0 = max(math.hypot(tx - rx, ty - ry), 0.01)
                    route_len = self._route_length(route)

                    state.set_mode(self, state.MODE_NAVIGATION)
                    self._start_nav(route)
                obs_det, obs_dist = self._obstacle_status()
                self._pub_fb(goal_handle, 0, obstacle_detected=obs_det,
                             obstacle_distance=obs_dist)
                self.get_logger().info(
                    f"导航开始: target=({tx:.2f}, {ty:.2f}), 初始距离={d0:.2f}m, "
                    f"路线 {len(route)} 拐点/{route_len:.2f}m ({plan_reason})")

                start = time.time()
                # 超时按距离自适应: 按巡航速度走完**规划路线**所需时间的 _TIMEOUT_FACTOR 倍
                # (用路线长度而不是直线距离: 绕障折线比直线长), 下限 _MIN_RUN_SEC, 上限
                # _MAX_RUN_SEC 兜底。原固定 60s 封顶在 vx=0.05 下有效航程仅约 3m。
                run_timeout = min(_MAX_RUN_SEC,
                                  max(_MIN_RUN_SEC,
                                      route_len / _NAV_ASSUMED_VX * _TIMEOUT_FACTOR))
                zone_t0 = None  # 进入"到达圈"的时刻 (用于未停稳兜底)
                settle_n = 0    # 连续"停稳"周期计数
                best_rem = route_len  # 迄今最小剩余沿程距离 (停滞看门狗基准)
                stall_t0 = start  # 上次"有进展"的时刻
                loc_bad_since = None
                while time.time() - start < run_timeout:
                    if goal_handle.is_cancel_requested:
                        self._send_stop_confirmed()
                        state.set_mode(self, state.MODE_IDLE)
                        result = self._cmd_result(0, "导航已取消", success=False)
                        self.get_logger().info("导航中止: 导航已取消")
                        goal_handle.canceled()
                        return result
                    if state.get_mode(self) != state.MODE_NAVIGATION:
                        # 0x1404 停止指令已发出: 模式回 idle, 导航会话结束
                        self._send_stop_confirmed()
                        result = self._cmd_result(0, "导航已停止", success=False)
                        self.get_logger().info("导航中止: 模式已退出导航（收到停止指令）")
                        goal_handle.abort()
                        return result
                    conf_percent, (rx, ry), (v_lin, v_ang) = self._state()
                    loc_health = self._loc_health_now()
                    if loc_health.can_start:
                        loc_bad_since = None
                    elif loc_bad_since is None:
                        loc_bad_since = time.time()
                    elif time.time() - loc_bad_since >= _LOC_BAD_STOP_SEC:
                        self._send_stop_confirmed()
                        state.set_mode(self, state.MODE_IDLE)
                        reason = (
                            f"导航中定位不可用({loc_health.state}/"
                            f"{loc_health.reason})超过 {_LOC_BAD_STOP_SEC:.0f}s，"
                            f"已停止导航"
                        )
                        result = self._cmd_result(0, reason, success=False)
                        self.get_logger().info(f"导航中止: {reason}")
                        goal_handle.abort()
                        return result
                    d = math.hypot(tx - rx, ty - ry)
                    obs_det, obs_dist = self._obstacle_status()
                    progress = max(0, min(100, int((1 - d / d0) * 100)))
                    if d < _ARRIVE_DIST:
                        # 已进入到达圈: 必须确认真正停稳才算到达, 防止"追航向打摆"失控
                        if zone_t0 is None:
                            zone_t0 = time.time()
                        if v_lin <= _SETTLE_LIN and v_ang <= _SETTLE_ANG:
                            settle_n += 1
                        else:
                            settle_n = 0
                        if settle_n >= _SETTLE_CYCLES:
                            self._send_stop_confirmed()
                            state.set_mode(self, state.MODE_IDLE)
                            result = self._cmd_result(100, "到达目标点")
                            self.get_logger().info("导航结束: 到达目标点")
                            goal_handle.succeed()
                            return result
                        if time.time() - zone_t0 > _ZONE_TIMEOUT:
                            # 已到位却长时间未停稳(多为定位航向不稳导致执行端打摆): 兜底强停
                            self._send_stop_confirmed()
                            state.set_mode(self, state.MODE_IDLE)
                            reason = f"到达点附近未停稳({_ZONE_TIMEOUT:.0f}s)已停止，请检查定位航向是否稳定"
                            result = self._cmd_result(99, reason, success=False)
                            self.get_logger().info(f"导航中止: {reason}")
                            goal_handle.abort()
                            return result
                    else:
                        zone_t0 = None
                        settle_n = 0
                        # 停滞看门狗: 剩余沿程距离较基准改善超过 _STALL_EPS 才算"有进展"
                        # (不能用"到目标直线距离": 绕障折线会先远离目标, 正常绕行会被判成
                        # 卡住)。停障等待(执行端零速等障碍物让开)不算停滞, 一并刷新计时,
                        # 否则正常等障也会被判"停滞"。
                        rem = self._route_remaining(rx, ry)
                        if obs_det:
                            stall_t0 = time.time()
                        elif rem < best_rem - _STALL_EPS:
                            best_rem = rem
                            stall_t0 = time.time()
                        elif time.time() - stall_t0 > _STALL_SEC:
                            self._send_stop_confirmed()
                            state.set_mode(self, state.MODE_IDLE)
                            reason = (f"导航停滞({_STALL_SEC:.0f}s 行程无改善, "
                                      f"剩余 {rem:.2f}m)已停止")
                            result = self._cmd_result(min(progress, 99), reason, success=False)
                            self.get_logger().info(f"导航中止: {reason}")
                            goal_handle.abort()
                            return result
                    self._pub_fb(goal_handle, min(progress, 99),
                                 obstacle_detected=obs_det, obstacle_distance=obs_dist)
                    time.sleep(_LOOP_SEC)

                # 超时 (自适应上限)
                self._send_stop_confirmed()
                state.set_mode(self, state.MODE_IDLE)
                reason = f"导航超时({run_timeout:.0f}s)"
                result = self._cmd_result(0, reason, success=False)
                self.get_logger().info(f"导航中止: {reason}")
                goal_handle.abort()
                return result

            reason = f"未知 cmd_id: {cmd_id}"
            result = self._cmd_result(0, reason, success=False)
            self.get_logger().info(f"导航中止: {reason}")
            goal_handle.abort()
            return result
        except Exception as e:
            log_error(self, f"导航指令执行异常: {e}")
            try:
                self._send_stop_confirmed()
            except Exception:
                pass
            state.set_mode(self, state.MODE_IDLE)
            reason = str(e) or "导航指令执行异常"
            result = self._cmd_result(0, reason, success=False)
            goal_handle.abort()
            return result


def main(args=None):
    ActionNodeBase.run_server(NavServer, args=args)


if __name__ == "__main__":
    main()
