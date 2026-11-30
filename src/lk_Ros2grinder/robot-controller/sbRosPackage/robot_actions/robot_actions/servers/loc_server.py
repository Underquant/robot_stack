"""定位 Action Server — /loc_cmd_group (完整实现, 对齐 sbRos action_loc.py + master_panel._on_reloc)

协议 (对齐 Ros1 sbRos action_loc.py 客户端):
  Goal.req_msg JSON:
    {"cmd_id":"0x1405","mode":0,"target":{"x":..,"y":..,"theta":..},"map_path":".."}  重定位开始
    {"cmd_id":"0x1406","mode":0,"target":{...}}                                       取消定位 → 关闭 run_loc_online
    {"cmd_id":"0x1407","map_name":"..","map_path":".."}                               切换地图
    {"cmd_id":"0x1408","target":{"x":..,"y":..,"theta":..}}                           补发初始位姿 (扩展指令, 不重启进程)
  map_path: 2D/3D 地图单目录, 客户端传入, 缺省回退业务 maps 目录 (lightning map_path 同步指向它)
  Feedback JSON: {"status":"running","step":"..","detail":".."}
  Result   JSON: {"status":"success"|"error","message":".."}

用法: ros2 run robot_actions loc_server
"""
import json
import math
import os
import re
import subprocess
import threading
import time
from collections import deque

from geometry_msgs.msg import Point, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Empty, Float32, Int8, String
from std_srvs.srv import Trigger

from sb_ros_log.log import log_error, log_warn

from .. import paths, proc, state
from ..base import ActionNodeBase
from ..protocol import (
    CMD_LOC_CANCEL, CMD_LOC_REPUBLISH, CMD_LOC_START, CMD_LOC_SWITCH,
    LATCHED_QOS, MAPS_DIR, SERVER_LOC,
    TOPIC_CONFIDENCE, TOPIC_CONFIRM_INIT, TOPIC_INITIALPOSE, TOPIC_STRICT_INIT_YAW,
    TOPIC_JOB_PAUSE_REASON, TOPIC_LOC_HEAL_REQ, TOPIC_LOC_HEALING,
    TOPIC_MASTER_CMD,
    TOPIC_LOC_STATUS, TOPIC_MAP_FILE, TOPIC_MAP_YAML, TOPIC_ODOM,
    SRV_ODOM_CORR_RESET, TOPIC_ODOM_ANCHOR, TOPIC_ODOM_CORR_RESET,
    TOPIC_PF_LOC_REINIT, TOPIC_WHEEL_VEL,
)


# 重启 lightning 后固定等待时长: 让新进程完成 DDS 订阅(启动约需 2~3s)
_FRESH_LAUNCH_GRACE = 3.0

# ---- 定位进程"活着但已失效"判定 (0x1405 复用前) ----
# 2026-10-20 现场: ESKF 协方差爆成 inf/nan 后 run_loc_online 仍存活, loc_status 卡在
# 1、confidence 0.1~0.2、TF 位姿每秒跑出几百米。此时 0x1405 的"复用存活进程"只重发
# /initialpose, 清不掉滤波器内部状态 —— App 上反复标原点/重新定位全部无效。
# 故: 本进程曾定位成功过(状态位到过 GOOD), 之后状态位持续非 GOOD 超过 HEALTH_BAD_HOLD,
# 或状态位停更超过 HEALTH_STATUS_STALE 且持续同样的时长, 即判失效 → 强制 kill 重启。
LOC_STATUS_GOOD = 2
HEALTH_BAD_HOLD = 20.0
HEALTH_STATUS_STALE = 3.0

# ---- 作业中自愈 (2026-10-20) ----
# 作业态(区域/导航)下不能用 20s: region_server 的看门狗 3s/10s 就把作业暂停了, 等满
# 20s 才动手自愈等于让车白停 17s。8s 把"车停住 → 重启 → 复位姿 → 收敛"压到 ~35s。
HEALTH_BAD_HOLD_REGION = 8.0
# 自愈初值取"最后一次 loc_status==GOOD 时采到的 /odom_base"。太旧说明已经很久没定位
# 成功过, 拿它初始化等于开局就偏 —— 宁可不自动重启, 交给人工重新定位。
HEAL_SEED_MAX_AGE = 300.0
SEED_FILE_NAME = "localization_seed.json"
SEED_RESTORE_MAX_AGE_S = 30 * 24 * 3600.0
SEED_RESTORE_ATTEMPTS = 3
SEED_RESTORE_RETRY_S = 8.0
SEED_RESTORE_CONFIRM_TIMEOUT = 20.0
# 正常定位持续为 GOOD 时滚动保存"最后一次健康位姿"，覆盖 App 手动定位、
# 全局自动定位和正常行驶等所有入口。位姿未明显变化时只做低频心跳，
# 避免把 200Hz 的 /odom_base 直接变成高频磁盘写入。
SEED_PERSIST_MIN_WRITE_S = 2.0
SEED_PERSIST_MOVE_M = 1.0
SEED_PERSIST_YAW_RAD = math.radians(15.0)
SEED_PERSIST_HEARTBEAT_S = 30.0
# 作业侧"请求自愈"的有效期: region_server 发 True 起算, 它自己的窗口是 90s(等待)+
# 30s(启动等待), 这里留足余量; 它退出时也会主动发 False, TTL 只是丢包兜底。
HEAL_REQ_TTL = 180.0

# ---- 行末重定位 (2026-10-20, 请求来自 path_follower 的 ROW_END_HEAL) ----
# 执行端把"转向起点"作为水平真值发来(原地转是纯旋转, 水平位移物理上必须为 0)。
# 先走轻量路径(只重发 /initialpose), 收敛不了才升级为 kill+重启 —— 重启要 20~40s,
# 而多数行末慢漂只是滤波器把位姿锁在了旧位置, 重发一次就能拉回来。
REINIT_CONFIRM_TIMEOUT = 15.0   # 重发 initialpose 后等 judge 收敛的上限(s)
REINIT_SETTLE_TIMEOUT = 10.0    # 收敛后再等位姿回到锚点附近的上限(s)
REINIT_TOL_M = 0.30             # 判定"已回到锚点"的水平距离(m), 与执行端验收线一致

ANCHOR_LOCK_TOL_M = 0.03
ANCHOR_LOCK_MAX_CORRECTION_M = 2.0
ANCHOR_LOCK_SETTLE_TIMEOUT = 4.0

_LIDAR_X_DEFAULT = -0.3769
_LIDAR_Y_DEFAULT = 0.0315
_ODOM_CFG_CANDIDATES = (
    "/home/linaro/hl_ws/install/boustrophedon_navigation/share/"
    "boustrophedon_navigation/config/odom_offset.yaml",
    "/home/linaro/hl_ws/src/boustrophedon_navigation/config/odom_offset.yaml",
    os.path.expanduser(
        "~/hl_ws/install/boustrophedon_navigation/share/"
        "boustrophedon_navigation/config/odom_offset.yaml"
    ),
)
_NUMBER_RE = r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)"


def _lidar_offsets():
    """Read calibrated lidar_x/lidar_y from the live odom_offset YAML."""
    for path in _ODOM_CFG_CANDIDATES:
        try:
            with open(path, encoding="utf-8") as stream:
                text = stream.read()
        except OSError:
            continue
        x = re.search(rf"^\s*lidar_x:\s*({_NUMBER_RE})", text, re.M)
        y = re.search(rf"^\s*lidar_y:\s*({_NUMBER_RE})", text, re.M)
        if x and y:
            values = float(x.group(1)), float(y.group(1))
            if all(math.isfinite(value) for value in values):
                return values
    return _LIDAR_X_DEFAULT, _LIDAR_Y_DEFAULT


def _base_to_lidar(x, y, yaw):
    """Convert chassis-center pose (planner/App) to Lightning lidar pose."""
    lx, ly = _lidar_offsets()
    c, s = math.cos(yaw), math.sin(yaw)
    return x + lx * c - ly * s, y + lx * s + ly * c

# ---- 位姿漂移熔断 (2026-10-20 现场: 车没动、定位自己往前跑) ----
# 现场: 行末停车后定位仍报 GOOD(conf 92%), 但 /odom_base 4 分钟往北涨 3.9m(≈1.6cm/s),
# 同期 z 从 +11.7 掉到 -30.1、pitch -9.3° —— 状态位/置信度全都看不出来, 只能靠
# "底盘真值不动 + 定位输出却在动"这条矛盾判。
# 底盘真值用 /wheel_vel(轮速反馈), 不能用 /odom_base: 后者本身就是定位输出。
# 窗长/门限的取法:
#   * 15s 窗 + 水平 20cm ⇒ 1.3cm/s 的慢漂也能兜住; 现场实测静止 20s 噪声只有
#     x 1.7cm / y 2.7cm / z 2cm / pitch 0.4°, 留了 7 倍以上余量;
#   * 门限必须高于 NDT 正常校正台阶(现场 absorb 一次 12cm), 否则会被正常校正误触发;
#   * 轮子必须在整个窗口内都没动过, 否则车在作业中正常行驶时也会"位姿在动"。
LOC_DRIFT_WIN_S = 15.0          # 判据滑窗(s), 同时是"轮子多久没动才算静止"
LOC_DRIFT_XY_M = 0.20           # 窗内水平净位移上限(m)
LOC_DRIFT_Z_M = 0.60            # 窗内 z 变化上限(m); 6 自由度发散时现场是 40m
LOC_DRIFT_TILT_DEG = 3.0        # 窗内俯仰/横滚变化上限(°); 稳态 <0.5°, 现场 -9.3°
LOC_WHEEL_STILL_V = 0.02        # 轮速反馈线速度"静止"阈值(m/s)
LOC_WHEEL_STILL_W = 0.05        # 轮速反馈角速度"静止"阈值(rad/s)
LOC_WHEEL_STALE_S = 2.0         # 轮速反馈超过这么久没更新就不判(发 ~3Hz)
LOC_DRIFT_HEAL_COOLDOWN_S = 60.0  # 两次漂移自愈的最小间隔, 防止反复 kill 进程
LOC_DRIFT_STOP_REPEAT_S = 5.0   # 自愈关闭时重复停车指令的间隔, 防单向话题丢包


class LocServer(ActionNodeBase):
    node_name = "loc_server"
    server_name = SERVER_LOC

    def __init__(self):
        super().__init__()
        state.bind(self)
        # 作业中定位自愈总开关 (与 path_follower/region_server 的 job_loc_heal 同口径,
        #   默认关): false → 作业/导航态不再 kill 重启滤波器(漂移熔断)也不主动补初始位姿,
        #   进程真死了仍会拉起(保活不属自愈)。改参需重启节点生效。
        self._job_loc_heal = bool(self.declare_parameter('job_loc_heal', False).value)
        # 地图路径用 TRANSIENT_LOCAL(depth=1) 发布: 车机 ROS 栈重启后, 后启动的
        # segment_planner / nav_server 也能立刻拿到最后一次下发的地图(详见 protocol.LATCHED_QOS)
        self._pub_map_file = self.create_publisher(String, TOPIC_MAP_FILE, LATCHED_QOS)
        self._pub_map_yaml = self.create_publisher(String, TOPIC_MAP_YAML, LATCHED_QOS)
        self._pub_initialpose = self.create_publisher(PoseWithCovarianceStamped, TOPIC_INITIALPOSE, 10)
        self._pub_strict_init_yaw = self.create_publisher(Bool, TOPIC_STRICT_INIT_YAW, 10)
        self._pub_odom_anchor = self.create_publisher(Point, TOPIC_ODOM_ANCHOR, 10)
        self._pub_odom_yaw_anchor = self.create_publisher(
            Float32, '/odom_offset/yaw_anchor', 10)
        self._pub_odom_corr_reset = self.create_publisher(
            Empty, TOPIC_ODOM_CORR_RESET, 10)
        self._cli_odom_corr_reset = self.create_client(
            Trigger, SRV_ODOM_CORR_RESET)
        # 解除 lightning judge_only 用: 初始位姿后 judge 分数达门槛才发 confirm_init, 否则不发 TF
        # 门槛只控"何时尝试确认", 定位质量真门槛在 lightning yaml min_init_confidence(空旷场地 1.0)。
        # 空旷场地(稀疏柱子)judge_only 单点 NDT 分数天花板 ~0.6~1.1, 1.8 会让 confirm 永远不触发
        # (2026-10-17 现场), 取 0.5 放行尝试, 由 lightning 侧 init 门槛兜底
        self._pub_confirm_init = self.create_publisher(Empty, TOPIC_CONFIRM_INIT, 10)
        self._min_init_conf = 0.5
        self._last_conf = 0.0
        self._last_conf_time = 0.0
        self.create_subscription(Float32, TOPIC_CONFIDENCE, self._on_conf, 10)
        # ---- 定位健康度: 0x1405 复用进程前的失效判定 (见文件头 HEALTH_* 注释) ----
        self._loc_status = None         # 最近一次 /lightning/loc_status, None=未收到
        self._loc_status_time = 0.0     # 收到该状态的时间(monotonic)
        self._ever_good = False         # 本进程是否定位成功过(状态位到过 GOOD)
        self._bad_since = None          # 连续不健康起点, None=当前健康/未知
        self.create_subscription(Int8, TOPIC_LOC_STATUS, self._on_loc_status, 10)
        # ---- 作业中自愈: 缓存"最后一次健康位姿" + /loc_healing 广播 ----
        # /odom_base 是 odom_offset 融合了 map→base_link 的位姿(200Hz)。只在状态位
        # GOOD 且新鲜时采样(见 _odom_cb) —— 滤波器一旦发散, /odom_base 会被带偏,
        # 绝不能拿发散期的位姿当重启初值。
        self._seed_pose = None          # (x, y, yaw) 最后一次健康位姿
        self._seed_t = 0.0              # 采样时刻(monotonic)
        self._last_odom_pose = None      # (x, y, yaw, monotonic) 每帧新鲜值
        self._healing = False           # 正在自愈(kill+重启+重新初始化)
        self._heal_thread = None
        self.create_subscription(Odometry, TOPIC_ODOM, self._odom_cb, 10)
        # ---- 位姿漂移熔断 (见文件头 LOC_DRIFT_* 注释) ----
        # /odom_base 是"定位输出", /wheel_vel 是"底盘实际走没走" —— 两者矛盾才是定位发散。
        self._pose_hist = deque()       # (t, x, y, z, pitch, roll, yaw), 5Hz, 只留 LOC_DRIFT_WIN_S
        self._hist_t = 0.0              # 上次入窗时间(monotonic), 用来限到 5Hz
        self._wheel_v = 0.0
        self._wheel_w = 0.0
        self._wheel_t = 0.0             # 最近一次收到 /wheel_vel 的时间, 0=从未收到
        self._wheel_move_t = 0.0        # 最近一次"轮子在动"的时间
        self._wheel_lost_noted = False
        self._drift_heal_t = 0.0        # 上次漂移自愈的时刻(冷却用)
        self._drift_stop_t = 0.0        # 上次漂移停车告警的时刻
        self.create_subscription(Twist, TOPIC_WHEEL_VEL, self._wheel_cb, 10)
        self.create_timer(1.0, self._guard_loc_drift)
        # 行末自愈: path_follower 把"转向起点"作为真值请求重定位(见 _reinit_cb)
        self.create_subscription(String, TOPIC_PF_LOC_REINIT, self._reinit_cb, 10)
        self._pub_healing = self.create_publisher(Bool, TOPIC_LOC_HEALING, LATCHED_QOS)
        # 先发一帧 False: 后启动的作业侧订阅(LATCHED)不会误判成"自愈中"
        self._pub_healing.publish(Bool(data=False))
        self._pub_master_cmd = self.create_publisher(String, TOPIC_MASTER_CMD, 10)
        self._pub_pause_reason = self.create_publisher(
            String, TOPIC_JOB_PAUSE_REASON, LATCHED_QOS)
        # 作业侧的"请求自愈"(LATCHED): True=有人正缓停等 /loc_healing。
        # 不能只靠 /robot_mode 判作业态 —— 模式缓存 TTL 到期会回 idle(见协议注释)。
        self._heal_req_t = 0.0          # 收到 True 的时刻(monotonic), 0=当前无人等待
        self.create_subscription(Bool, TOPIC_LOC_HEAL_REQ, self._heal_req_cb, LATCHED_QOS)
        # ---- 复用与守护状态 ----
        self._running_map = None        # 当前 run_loc_online 进程加载的地图名(None=未知)
        self._guard_suppress = False    # True=用户主动停定位(0x1406), 守护不拉起
        self._guard_last_launch = 0.0   # 守护最近一次拉起时间戳(防抖)
        # 进程操作锁: 守护与 0x1405 都要"杀旧起新", 多线程执行器下会并发(双起)
        self._loc_proc_lock = threading.Lock()
        self._persistent_seed_lock = threading.Lock()
        self._last_seed_persist_t = 0.0
        self._last_seed_persist_pose = None
        self._persistent_seed = self._load_persistent_seed()
        self._restore_seed_attempted = False
        self._restore_seed_thread = None
        # 定位进程守护: run_loc_online 意外退出(非建图态/未被用户停止)时自动拉起
        self.create_timer(5.0, self._guard_loc)
        # 开机自愈: 按 lightning yaml 记录的地图补发一次地图路径。车机 ROS 栈整体重启后
        # 无人再下发地图(旧版只在 App 切地图的 0x1407 里发), segment_planner / nav_server
        # 会永久停在"地图未加载", 切方案(0x1502)/框选全被忽略, App 上表现为"看不到路径规划"
        # (2026-09-14 现场: 23:54 全量重启后 5 次切方案全部落空)。配合 LATCHED_QOS
        # (TRANSIENT_LOCAL), 后启动的订阅者也能拿到这一帧, 不必再人工去 App 点一次地图。
        self._publish_map_from_config()
        self.create_timer(2.0, self._restore_persistent_seed_once)
        self.create_timer(1.0, self._persist_healthy_seed)

    def _on_conf(self, msg):
        self._last_conf = float(msg.data)
        self._last_conf_time = time.monotonic()

    def _load_persistent_seed(self):
        path = paths.state_path(SEED_FILE_NAME)
        try:
            with open(path, encoding="utf-8") as stream:
                data = json.load(stream)
            x, y, yaw = float(data["x"]), float(data["y"]), float(data["yaw"])
            saved_at = float(data.get("saved_at", 0.0))
            map_name = str(data.get("map_name", "") or "")
            if not all(math.isfinite(v) for v in (x, y, yaw, saved_at)):
                return None
            if time.time() - saved_at > SEED_RESTORE_MAX_AGE_S:
                self.get_logger().info("持久化定位种子已过期，忽略")
                return None
            current_map = self._yaml_map_name()
            if map_name and current_map and map_name != current_map:
                self.get_logger().info(
                    f"持久化定位种子地图不匹配: seed={map_name}, current={current_map}")
                return None
            return {
                "x": x,
                "y": y,
                "yaw": yaw,
                "map_name": map_name,
                "saved_at": saved_at,
            }
        except FileNotFoundError:
            return None
        except Exception as exc:
            log_warn(self, f"读取持久化定位种子失败: {exc}")
            return None

    def _save_persistent_seed(self, x, y, yaw, reason, quiet=False):
        map_name = self._yaml_map_name() or ""
        payload = {
            "map_name": map_name,
            "x": float(x),
            "y": float(y),
            "yaw": float(yaw),
            "saved_at": time.time(),
            "reason": str(reason),
        }
        if not all(math.isfinite(payload[k])
                   for k in ("x", "y", "yaw", "saved_at")):
            return False
        path = paths.state_path(SEED_FILE_NAME)
        try:
            with self._persistent_seed_lock:
                os.makedirs(os.path.dirname(path), exist_ok=True)
                paths.atomic_write_text(
                    path, json.dumps(payload, ensure_ascii=False, indent=2))
                self._persistent_seed = payload
                self._last_seed_persist_t = time.monotonic()
                self._last_seed_persist_pose = (x, y, yaw)
            if not quiet:
                self.get_logger().info(
                    f"持久化定位种子已保存: "
                    f"({x:.3f},{y:.3f},{yaw:.3f}) map={map_name}")
            return True
        except Exception as exc:
            log_warn(self, f"保存持久化定位种子失败: {exc}")
            return False

    def _persist_healthy_seed(self):
        """把最近一次新鲜 GOOD 位姿滚动写入恢复种子。

        App "定位到此处"走 HTTP 直连 Lightning，不经过 0x1405，因此不能只在
        loc_server 的动作入口保存。这里由 loc_server 统一消费 /odom_base：
        无论定位从哪个入口成功，只要状态仍为新鲜 GOOD，就会留下可重启恢复的
        最后健康位姿。
        """
        if self._healing or self._seed_pose is None:
            return
        now = time.monotonic()
        if (self._loc_status != LOC_STATUS_GOOD
                or now - self._loc_status_time > HEALTH_STATUS_STALE
                or now - self._seed_t > HEALTH_STATUS_STALE):
            return
        x, y, yaw = self._seed_pose
        elapsed = now - self._last_seed_persist_t
        if elapsed < SEED_PERSIST_MIN_WRITE_S:
            return
        last_pose = self._last_seed_persist_pose
        moved = float("inf") if last_pose is None else math.hypot(
            x - last_pose[0], y - last_pose[1])
        yaw_delta = float("inf") if last_pose is None else abs(math.atan2(
            math.sin(yaw - last_pose[2]), math.cos(yaw - last_pose[2])))
        if (moved < SEED_PERSIST_MOVE_M
                and yaw_delta < SEED_PERSIST_YAW_RAD
                and elapsed < SEED_PERSIST_HEARTBEAT_S):
            return
        self._save_persistent_seed(
            x, y, yaw, "healthy loc_status=GOOD", quiet=True)

    def _restore_persistent_seed_once(self):
        if self._restore_seed_attempted:
            return
        if self._persistent_seed is None:
            self._restore_seed_attempted = True
            return
        if (self._loc_status == LOC_STATUS_GOOD
                and time.monotonic() - self._loc_status_time
                <= HEALTH_STATUS_STALE):
            self._restore_seed_attempted = True
            return
        if (self._restore_seed_thread is not None
                and self._restore_seed_thread.is_alive()):
            return
        thread = threading.Thread(
            target=self._restore_persistent_seed, daemon=True)
        self._restore_seed_thread = thread
        thread.start()

    def _restore_persistent_seed(self):
        seed = self._persistent_seed
        if seed is None:
            return
        x, y, yaw = seed["x"], seed["y"], seed["yaw"]
        map_name = self._yaml_map_name()
        if not map_name:
            log_warn(self, "持久化定位恢复跳过: 当前地图名未知")
            self._restore_seed_attempted = True
            return
        for attempt in range(1, SEED_RESTORE_ATTEMPTS + 1):
            if (self._loc_status == LOC_STATUS_GOOD
                    and time.monotonic() - self._loc_status_time
                    <= HEALTH_STATUS_STALE):
                self._restore_seed_attempted = True
                self.get_logger().info("持久化定位恢复：定位已由其他入口恢复")
                return
            time.sleep(3.0 if attempt == 1 else SEED_RESTORE_RETRY_S)
            fresh_launch = False
            with self._loc_proc_lock:
                if not self._loc_alive():
                    self._launch_locate()
                    self._running_map = map_name
                    fresh_launch = True
            self.get_logger().info(
                f"持久化定位恢复开始({attempt}/{SEED_RESTORE_ATTEMPTS}): "
                f"({x:.3f},{y:.3f},{yaw:.3f}) map={map_name}")
            self._reset_odom_correction("持久化定位恢复")
            t0 = time.monotonic()
            self._publish_initialpose_with_retry(
                x, y, yaw, fresh_launch=fresh_launch)
            self._reset_odom_correction("持久化定位恢复 confirm 前")
            if not self._confirm_lightning(
                    None, timeout=SEED_RESTORE_CONFIRM_TIMEOUT):
                log_warn(
                    self,
                    f"持久化定位恢复第 {attempt} 次失败: confirm 未收敛",
                )
                continue
            if not self._reanchor_after_confirm(
                    x, y, "持久化定位恢复", target_yaw=yaw):
                log_warn(
                    self,
                    f"持久化定位恢复第 {attempt} 次失败: 锚点未闭合",
                )
                continue
            if self._wait_pose_near(x, y, t0):
                self._seed_pose = (x, y, yaw)
                self._seed_t = time.monotonic()
                self._restore_seed_attempted = True
                self.get_logger().info("持久化定位恢复成功")
                return
            log_warn(
                self,
                f"持久化定位恢复第 {attempt} 次失败: 位姿未回到保存点",
            )
        self._restore_seed_attempted = True
        log_warn(self, "持久化定位恢复重试结束，等待人工定位")

    def _on_loc_status(self, msg):
        """跟踪定位状态位 (0=IDLE 1=INITIALIZING 2=GOOD 3=FOLLOWING_DR 4=FAIL)"""
        self._loc_status = int(msg.data)
        self._loc_status_time = time.monotonic()
        if self._loc_status == LOC_STATUS_GOOD:
            self._ever_good = True
            self._bad_since = None
        elif self._ever_good and self._bad_since is None:
            self._bad_since = self._loc_status_time

    def _odom_cb(self, msg):
        """缓存"最后一次健康位姿" + 位姿滑窗(漂移熔断用)

        /odom_base 是 200Hz, 这里只在 loc_status==GOOD 且状态新鲜时按 2Hz 采样:
        自愈要的是"崩溃前车在哪", 不是逐帧精度。发散期的 /odom_base 已经跟着
        跑飞(现场 TF 每秒几百米), 所以状态位一旦掉下 GOOD 就完全不采。

        位姿滑窗(`_pose_hist`)与状态位无关, 按 5Hz 独立收: 漂移熔断要抓的正是
        "状态位还是 GOOD、但位姿自己在跑", 跟着状态位一起停采就永远抓不到。
        """
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        if not (math.isfinite(p.x) and math.isfinite(p.y) and math.isfinite(yaw)):
            return
        now = time.monotonic()
        self._last_odom_pose = (float(p.x), float(p.y), yaw, now)
        # ---- 漂移熔断滑窗 ----
        if now - self._hist_t >= 0.2:
            self._hist_t = now
            pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x)))))
            roll = math.degrees(math.atan2(2.0 * (q.w * q.x + q.y * q.z),
                                           1.0 - 2.0 * (q.x * q.x + q.y * q.y)))
            z = float(p.z) if math.isfinite(p.z) else 0.0
            self._pose_hist.append((now, float(p.x), float(p.y), z, pitch, roll, yaw))
            while self._pose_hist and now - self._pose_hist[0][0] > LOC_DRIFT_WIN_S:
                self._pose_hist.popleft()
        # ---- 自愈初值 ----
        if self._loc_status != LOC_STATUS_GOOD:
            return
        if now - self._loc_status_time > HEALTH_STATUS_STALE:
            return
        if now - self._seed_t < 0.5:
            return
        self._seed_pose = (float(p.x), float(p.y), yaw)
        self._seed_t = now

    def _wheel_cb(self, msg):
        """底盘轮速反馈 — "车到底动没动"的唯一真值(/odom_base 是定位输出, 不能用)

        只看绝对值: 原地转时线速度≈0 而角速度≠0, 必须两个都小才算静止。
        """
        v, w = float(msg.linear.x), float(msg.angular.z)
        if not (math.isfinite(v) and math.isfinite(w)):
            return
        now = time.monotonic()
        self._wheel_v, self._wheel_w = v, w
        self._wheel_t = now
        self._wheel_lost_noted = False
        if abs(v) > LOC_WHEEL_STILL_V or abs(w) > LOC_WHEEL_STILL_W:
            self._wheel_move_t = now

    def _loc_drift(self):
        """判"底盘静止, 位姿却在自己跑" (漂移熔断, 见 LOC_DRIFT_* 注释)

        返回 (是否发散, 现场说明, 漂移窗口起点位姿)。起点位姿是自愈初值的最佳近似:
        车从头到尾没动过, 窗口最早那一拍就是漂移发生前的位置 —— 比 _seed_pose
        (最后一次 GOOD 采样, 很可能已经漂了)更可信。
        """
        now = time.monotonic()
        if now - self._wheel_t > LOC_WHEEL_STALE_S:
            if not self._wheel_lost_noted:
                self._wheel_lost_noted = True
                self.get_logger().info(
                    f"未收到 {TOPIC_WHEEL_VEL}, 位姿漂移熔断暂不启用"
                    "(底盘反馈是判断'车没动'的唯一依据)")
            return False, "", None
        # 整个窗口内轮子都不许动过(中途动过说明窗口里有真实行驶)
        if now - self._wheel_move_t < LOC_DRIFT_WIN_S:
            return False, "", None
        if len(self._pose_hist) < 2:
            return False, "", None
        t0, x0, y0, z0, p0, r0, yaw0 = self._pose_hist[0]
        if now - t0 < LOC_DRIFT_WIN_S * 0.8:   # 窗还没攒够, 不判
            return False, "", None
        _, x1, y1, z1, p1, r1, _ = self._pose_hist[-1]
        dxy = math.hypot(x1 - x0, y1 - y0)
        dz = abs(z1 - z0)
        dtilt = max(abs(p1 - p0), abs(r1 - r0))
        if dxy <= LOC_DRIFT_XY_M and dz <= LOC_DRIFT_Z_M and dtilt <= LOC_DRIFT_TILT_DEG:
            return False, "", None
        why = (f"底盘静止({now - self._wheel_move_t:.0f}s 未动)但位姿在跑: "
               f"{now - t0:.0f}s 内水平 {dxy*100:.0f}cm/z {dz:.2f}m/俯仰横滚 {dtilt:.1f}°")
        return True, why, (x0, y0, yaw0)

    def _guard_loc_drift(self):
        """漂移熔断定时器(1s): 作业态下发现"车没动、位姿在跑"就阻止继续作业

        始终立即停车并发布 loc_fault，禁止自动 kill/重启 Lightning。空闲态的
        位姿漂移不产生错误动作，故只在区域作业/导航态熔断。
        """
        try:
            if self._healing or not self._ever_good:
                return
            if state.get_mode(self) not in (state.MODE_REGION, state.MODE_NAVIGATION):
                return
            now = time.monotonic()
            if self._loc_status != LOC_STATUS_GOOD or \
                    now - self._loc_status_time > HEALTH_STATUS_STALE:
                return
            drifted, why, _ = self._loc_drift()
            if not drifted:
                self._drift_stop_t = 0.0
                return
            if now - self._drift_stop_t < LOC_DRIFT_STOP_REPEAT_S:
                return
            self._drift_stop_t = now
            self._pub_master_cmd.publish(String(data="stop"))
            self._pub_pause_reason.publish(String(data=json.dumps(
                {
                    "code": "loc_fault",
                    "reason": "pose_drift",
                    "detail": why,
                },
                ensure_ascii=False,
            )))
            log_error(
                self,
                f"位姿漂移熔断: {why} → 已发送停车指令；"
                "禁止自动重启 Lightning，等待人工重新定位")
        except Exception as e:
            self.get_logger().info(f"位姿漂移熔断异常: {e}")

    def _loc_unhealthy(self, hold=None):
        """定位进程"存活但已失效" → 必须 kill 重启, 不能复用

        只在"本进程曾定位成功过"之后判定: 冷启动/等 initialpose 阶段状态位也是非
        GOOD, 那时复用进程(只重发 initialpose)本来就是正确行为。
        @param hold 不健康要持续多久才判失效; None = 按当前模式取
                    (作业/导航用 HEALTH_BAD_HOLD_REGION, 其余 HEALTH_BAD_HOLD)
        返回 (是否失效, 现场说明)。
        """
        if not self._ever_good:
            return False, ""
        if hold is None:
            hold = (HEALTH_BAD_HOLD_REGION
                    if state.get_mode(self) in (state.MODE_REGION, state.MODE_NAVIGATION)
                    else HEALTH_BAD_HOLD)
        now = time.monotonic()
        stale = now - self._loc_status_time > HEALTH_STATUS_STALE
        if not stale and self._loc_status == LOC_STATUS_GOOD:
            return False, ""
        # 不健康起点: 状态位掉下 GOOD 的时刻; 状态停更则以最后收到的时间起算
        since = self._bad_since if self._bad_since is not None else self._loc_status_time
        held = now - since
        if held < hold:
            return False, ""
        return True, (f"loc_status={self._loc_status} 持续 {held:.0f}s"
                      f"{'(状态停更)' if stale else ''}, confidence={self._last_conf:.2f}")

    # ---- 工具 ----
    def _update_lightning_map_path(self, map_name, maps_dir=""):
        """更新 lightning yaml map_path (目录由客户端 map_path 传入, 缺省业务 maps 目录)

        路径走 paths.lightning_yaml()（真源在程序面 ${INSTALL_DIR}/config/，源码树只作兜底）；
        写用原子替换：原来是 open(w) 半截写会把配置写坏，下次定位直接 YAML::BadFile。
        """
        maps_dir = maps_dir or MAPS_DIR
        yaml_path = paths.lightning_yaml()
        previous_map = self._yaml_map_name()
        try:
            if not os.path.exists(yaml_path):
                self.get_logger().info(f"lightning yaml 不存在: {yaml_path}")
                return
            with open(yaml_path) as f:
                lines = f.readlines()
            if not lines:
                # 防空写: yaml 已被清空时不要覆盖成空文件 (需先恢复 yaml)
                self.get_logger().info(f"lightning yaml 为空, 跳过更新: {yaml_path}")
                return
            new_path = f"  map_path: {maps_dir}/{map_name}/\n"
            paths.atomic_write_text(yaml_path, "".join(
                new_path if line.strip().startswith("map_path:") else line
                for line in lines))
            if previous_map != map_name:
                self._invalidate_healthy_pose_cache(
                    f"地图切换 {previous_map or '未知'} -> {map_name}")
        except Exception as e:
            self.get_logger().info(f"YAML 更新失败: {e}")

    def _invalidate_healthy_pose_cache(self, reason):
        """切图后禁止把旧图位姿写到新图种子里，等待新图重新定位成功。"""
        self._loc_status = None
        self._loc_status_time = 0.0
        self._ever_good = False
        self._bad_since = None
        self._seed_pose = None
        self._seed_t = 0.0
        self._last_odom_pose = None
        self._last_seed_persist_t = 0.0
        self._last_seed_persist_pose = None
        self.get_logger().info(f"已作废旧图健康位姿缓存: {reason}")

    def _publish_map_files(self, map_name, maps_dir=""):
        """发布 2D 地图文件路径 (目录由客户端 map_path 传入, 缺省用业务 maps 目录; 旧版平铺兜底)"""
        maps_dir = maps_dir or MAPS_DIR
        folder = os.path.join(maps_dir, map_name)
        if os.path.isfile(os.path.join(folder, "map.pgm")):
            pgm = os.path.join(folder, "map.pgm")
            yaml = os.path.join(folder, "map.yaml")
        else:  # 旧版平铺 <name>.pgm/.yaml 兜底
            pgm = f"{maps_dir}/{map_name}.pgm"
            yaml = f"{maps_dir}/{map_name}.yaml"
        self._pub_map_file.publish(String(data=pgm))
        self._pub_map_yaml.publish(String(data=yaml))

    def _publish_map_from_config(self):
        """启动时按 lightning yaml 的 map_path 补发一次地图路径(见 __init__ 注释)"""
        try:
            map_dir = ""
            with open(paths.lightning_yaml()) as f:
                for line in f:
                    if line.strip().startswith("map_path:"):
                        map_dir = line.split("map_path:", 1)[1].strip().strip("'\"")
                        break
            map_dir = map_dir.rstrip("/")
            map_name = os.path.basename(map_dir)
            if not (map_name and os.path.isfile(os.path.join(map_dir, "map.pgm"))):
                self.get_logger().info(f"启动补发地图跳过: yaml 无有效 map_path ({map_dir or '未配置'})")
                return
            self._publish_map_files(map_name, os.path.dirname(map_dir))
            self.get_logger().info(f"启动补发地图路径: {map_name}")
        except Exception as e:
            self.get_logger().info(f"启动补发地图路径失败: {e}")

    def _publish_initialpose(self, x, y, theta):
        # All action/recovery callers provide chassis-center coordinates, the
        # same frame as /odom_base and planned path. Lightning expects the
        # calibrated lidar center in /initialpose.
        lidar_x, lidar_y = _base_to_lidar(x, y, theta)
        pose = PoseWithCovarianceStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.pose.position.x = float(lidar_x)
        pose.pose.pose.position.y = float(lidar_y)
        pose.pose.pose.orientation.z = math.sin(theta / 2.0)
        pose.pose.pose.orientation.w = math.cos(theta / 2.0)
        pose.pose.covariance[0] = 0.25   # x 方差
        pose.pose.covariance[7] = 0.25   # y 方差
        pose.pose.covariance[35] = 0.1   # yaw 方差
        self._pub_initialpose.publish(pose)

    def _publish_strict_init_yaw(self, enabled: bool):
        msg = Bool()
        msg.data = bool(enabled)
        self._pub_strict_init_yaw.publish(msg)
        # 先让 lightning 切换初始化策略，再发 /initialpose，避免跨 topic 时序竞争。
        time.sleep(0.05)

    def _reset_odom_correction(self, reason):
        """Clear accumulated turn correction after relocalization."""
        # 无论服务是否存在都广播一次基准重建事件，让 path_follower 同步清空
        # 自己的累计漂移计数。否则 odom_offset 已清零，而执行端仍认为累计
        # 漂移超过 1m，之后会永久停止发布转向补偿。
        self._pub_odom_corr_reset.publish(Empty())
        if self._cli_odom_corr_reset.wait_for_service(timeout_sec=2.0):
            future = self._cli_odom_corr_reset.call_async(Trigger.Request())
            deadline = time.monotonic() + 3.0
            while not future.done() and time.monotonic() < deadline:
                time.sleep(0.05)
            if (future.done() and future.result() is not None
                    and future.result().success):
                self.get_logger().info(
                    f"清零 odom_offset 累计校正成功: {reason}; "
                    f"{future.result().message}")
                return True
        for _ in range(3):
            self._pub_odom_corr_reset.publish(Empty())
            time.sleep(0.05)
        log_warn(
            self,
            f"清零 odom_offset 服务未确认，已发送兼容话题: {reason}",
        )
        return False

    def _align_odom_to_anchor(self, x, y, reason, target_yaw=None):
        """Close a confirmed relocalization onto an explicit anchor."""
        deadline = time.monotonic() + ANCHOR_LOCK_SETTLE_TIMEOUT
        sample = None
        while time.monotonic() < deadline:
            latest = self._last_odom_pose
            if latest is not None and time.monotonic() - latest[3] <= 0.5:
                sample = latest
                break
            time.sleep(0.05)
        if sample is None:
            log_warn(self, f"定位锚点未对齐: /odom_base 无新鲜样本; {reason}")
            return False
        for _ in range(3):
            ax, ay = sample[0], sample[1]
            dx, dy = ax - x, ay - y
            error = math.hypot(dx, dy)
            if error <= ANCHOR_LOCK_TOL_M:
                self.get_logger().info(
                    f"定位锚点已闭合: 实际=({ax:.3f},{ay:.3f}) "
                    f"目标=({x:.3f},{y:.3f}) 误差={error*100:.1f}cm; {reason}")
                return True
            if error > ANCHOR_LOCK_MAX_CORRECTION_M:
                log_warn(
                    self,
                    f"定位锚点未对齐: NDT=({ax:.3f},{ay:.3f}) "
                    f"目标=({x:.3f},{y:.3f}) 相差={error*100:.1f}cm，"
                    f"超过局部锚点上限 {ANCHOR_LOCK_MAX_CORRECTION_M*100:.0f}cm，"
                    f"拒绝强制平移; {reason}",
                )
                return False

            msg = Point()
            msg.x = float(dx)
            msg.y = float(dy)
            msg.z = 0.0
            published_t = time.monotonic()
            self._pub_odom_anchor.publish(msg)
            self.get_logger().info(
                f"定位锚点校正: NDT=({ax:.3f},{ay:.3f}) "
                f"目标=({x:.3f},{y:.3f}) 纠正={error*100:.1f}cm; {reason}")

            wait_until = time.monotonic() + 1.5
            next_sample = None
            while time.monotonic() < wait_until:
                latest = self._last_odom_pose
                if latest is not None and latest[3] > published_t:
                    next_sample = latest
                    break
                time.sleep(0.03)
            if next_sample is None:
                latest = self._last_odom_pose
                if latest is not None and time.monotonic() - latest[3] <= 1.0:
                    next_sample = latest
                else:
                    log_warn(
                        self,
                        f"定位锚点校正后 /odom_base 未更新; {reason}",
                    )
                    return False
            sample = next_sample

        dx, dy = sample[0] - x, sample[1] - y
        error = math.hypot(dx, dy)
        log_warn(
            self,
            f"定位锚点闭合未达 {ANCHOR_LOCK_TOL_M*100:.0f}cm: "
            f"剩余 {error*100:.1f}cm; {reason}",
        )
        return False

    def _reanchor_after_confirm(self, x, y, reason, target_yaw=None):
        """Discard old corrections, then close the new pose onto the anchor."""
        reset_ok = self._reset_odom_correction(reason)
        aligned = self._align_odom_to_anchor(
            x, y, reason, target_yaw=target_yaw)
        return reset_ok and aligned

    def _loc_alive(self):
        """run_loc_online 是否有存活进程 (排除僵尸, 防误判)

        直扫 /proc 而不是 `pgrep -f` + `ps -o stat=`: 本函数挂在 5s 守护定时器上,
        空转态也每 5s 调一次, 而每次 fork/exec 两个进程在车机上要 10~25ms(约
        0.2~0.5% 一颗核), 还平白每 5s 在系统里塞两个短命进程。
        匹配语义与 `pgrep -f` 对齐 —— 它读的也是 /proc/<pid>/cmdline 的 argv 拼接串。
        僵尸 cmdline 为空、本就命中不了, 保留 stat 的 'Z' 判断只是双保险。
        """
        try:
            for pid in os.listdir("/proc"):
                if not pid.isdigit():
                    continue
                try:
                    with open(f"/proc/{pid}/cmdline", "rb") as f:
                        cmdline = f.read().replace(b"\0", b" ")
                    if b"run_loc_online" not in cmdline:
                        continue
                    with open(f"/proc/{pid}/stat") as f:
                        raw = f.read()
                    # stat 是 "pid (comm) state ...": comm 里可能有空格/括号, 故取
                    # 最后一个 ')' 之后的那个字符(state) —— 状态之后的字段不含 ')'
                    if raw[raw.rindex(")") + 2] != "Z":
                        return True
                except (OSError, ValueError, IndexError):
                    # 进程在两次读之间退出(OSError), 或 stat 内容异常 —— 跳过该 pid
                    continue
        except OSError:
            pass
        return False

    def _yaml_map_name(self):
        """读 lightning yaml 当前 map_path 的地图名 (守护拉起后跟踪加载的地图)"""
        try:
            with open(paths.lightning_yaml()) as f:
                for line in f:
                    s = line.strip()
                    if s.startswith("map_path:"):
                        p = s.split(":", 1)[1].strip().strip('"').strip("'")
                        return os.path.basename(p.rstrip("/\\")) or None
        except Exception:
            pass
        return None

    def _guard_loc(self):
        """定位进程守护：活的 Lightning 绝不因状态退化而自动重启。

        2026-11-16 实车证明：无特征长直线中 `FOLLOWING_DR` 是预期输出，
        kill+重启 Lightning 会丢失地图基准，并在错误位置反复初始化。
        因此：
        - 进程存活时只诊断，不 kill、不重启；由长直线 DR 或上层暂停处理；
        - 作业/导航中进程真的退出时不自动重启，发布定位故障等待人工处理；
        - 空闲态进程退出仍保留基础拉起，避免服务永久消失。
        """
        try:
            if self._guard_suppress:
                return
            if state.get_mode(self) == state.MODE_MAPPING:
                return
            if self._healing:
                return
            if self._loc_alive():
                unhealthy, why = self._loc_unhealthy()
                if unhealthy:
                    self.get_logger().info(
                        f"定位状态退化但不自动重启 Lightning: {why}; "
                        "长直线DR继续或暂停等待人工重新定位")
                return
            if (
                state.get_mode(self) in (state.MODE_REGION, state.MODE_NAVIGATION)
                or self._heal_req_now()
            ):
                self._guard_last_launch = time.monotonic()
                self.get_logger().info(
                    "作业/导航中 run_loc_online 已退出；禁止自动重启 Lightning，"
                    "等待人工重新定位")
                self._pub_pause_reason.publish(String(data=json.dumps(
                    {"code": "loc_fault", "reason": "process_exit_no_restart"},
                    ensure_ascii=False,
                )))
                return
            if time.monotonic() - self._guard_last_launch < 10.0:
                return  # 防抖: 进程秒退时避免每 5s 狂拉
            with self._loc_proc_lock:
                if self._loc_alive():
                    return
                self.get_logger().info(
                    f"空闲态 run_loc_online 已退出({self._heal_ctx()})，"
                    "仅基础拉起进程；不自动补 initialpose，不重建坐标基准")
                self._launch_locate()
                self._running_map = self._yaml_map_name()
                self._guard_last_launch = time.monotonic()
        except Exception as e:
            self.get_logger().info(f"定位守护异常: {e}")

    def _heal_req_cb(self, msg):
        """作业侧请求自愈: True=已缓停正在等 /loc_healing, False=等待结束

        用它代替 /robot_mode 判"是不是作业中"(模式缓存 TTL 会回 idle, 2026-10-24 16:04
        现场就是因此把作业中途的进程退出当空闲态处理)。False 时清掉, 避免下一拍守护拿
        过期意图去做"作业级"的重启。
        """
        on = bool(msg.data)
        if on and not self._job_loc_heal:
            self.get_logger().info("作业中自愈已关闭, 忽略作业侧自愈请求")
            return
        self._heal_req_t = time.monotonic() if on else 0.0
        if on:
            self.get_logger().info(
                "收到作业侧自愈请求: /loc_heal_request=True "
                "(作业侧已缓停, 正在等 /loc_healing)")
        else:
            self.get_logger().info(
                "作业侧自愈请求结束: /loc_heal_request=False (已恢复/转人工/取消)")

    def _heal_req_now(self):
        return (self._heal_req_t > 0.0
                and time.monotonic() - self._heal_req_t <= HEAL_REQ_TTL)

    def _heal_ctx(self):
        """自愈日志上下文: 谁在等、模式、初值可用性 —— 现场照这一行就能判断走了哪条分支"""
        return (f"请求={'是' if self._heal_req_now() else '否'}, "
                f"mode={state.get_mode(self)}, "
                f"seed={'可用' if self._seed_ok() else '无'}")

    def _seed_ok(self):
        """有没有可用于重启的"最后健康位姿"(见 HEAL_SEED_MAX_AGE)"""
        return (self._seed_pose is not None
                and time.monotonic() - self._seed_t <= HEAL_SEED_MAX_AGE)

    def _set_healing(self, on):
        """广播自愈状态: 作业侧据此缓停等待, 而不是判故障收尾"""
        self._healing = bool(on)
        self._pub_healing.publish(Bool(data=self._healing))
        # 作业侧只认这一帧: 打出来才能和 region_server 的等待窗口对上时间
        self.get_logger().info(
            f"广播 /loc_healing={'True(自愈开始)' if self._healing else 'False(自愈结束)'}")

    def _heal_loc(self, why, seed=None, force=False):
        """定位自愈: kill 掉发散的 run_loc_online → 用最后一次健康位姿重新初始化

        现场(2026-10-20): ESKF 协方差爆成 inf/nan 后进程仍存活, 反复发 /initialpose
        完全无效, 只能换进程才能清掉滤波器内部状态。
        前提是**车已停住**(region_server 看门狗 3s 内就缓停了车), 否则重启初值会
        落后于真实位置, 新车一上来就带着米级偏差。
        @param seed  指定初值(x, y, yaw); None = 用最后一次健康位姿
        @param force True = 不看健康度判定直接重启(位姿漂移熔断用: 状态位还是
                     GOOD, _loc_unhealthy 不会返回失效, 但位姿已经在跑)
        """
        seed = seed if seed is not None else self._seed_pose
        if seed is None:
            self.get_logger().info(f"跳过完整自愈({why}): 无可用初值, 需人工重新定位")
            return
        try:
            with self._loc_proc_lock:
                if not force and (not self._loc_alive() or not self._loc_unhealthy()[0]):
                    self.get_logger().info(
                        f"跳过完整自愈({why}): 进程存活且未判失效"
                        f"({self._heal_ctx()})")
                    return
                self._set_healing(True)
                self.get_logger().info(
                    f"执行完整自愈开始({why}; 作业侧"
                    f"{'等待中' if self._heal_req_now() else '未在等待'}, {self._heal_ctx()}): "
                    f"kill 旧进程 → 拉起 lightning → 以 "
                    f"({seed[0]:.2f}, {seed[1]:.2f}, {seed[2]:.3f}) 重新初始化")
                proc.pkill_f("run_loc_online")
                time.sleep(0.5)
                self._last_conf = 0.0
                self._last_conf_time = 0.0
                self._launch_locate()
                self._running_map = self._yaml_map_name()
                self._guard_last_launch = time.monotonic()
            # 发布/等待放锁外: 这段要 10~20s, 不能让 0x1405/0x1406 一直等锁
            self._publish_initialpose_with_retry(seed[0], seed[1], seed[2], fresh_launch=True)
            ok = self._confirm_lightning(None)
            if ok:
                self._reanchor_after_confirm(
                    seed[0], seed[1], "定位自愈", target_yaw=seed[2])
            self.get_logger().info(
                "执行完整自愈结束: 已重新确认初始位姿, 作业侧可续跑" if ok
                else "执行完整自愈结束: 重启后未等到收敛, 交由上层看门狗决定后续")
        except Exception as e:
            self.get_logger().info(f"执行完整自愈异常({why}): {e}")
        finally:
            # 重启前后位姿是不连续的, 旧滑窗不能留(否则下一拍立刻又判"位姿在跑")
            self._pose_hist.clear()
            self._wheel_move_t = time.monotonic()
            self._set_healing(False)

    def _reinit_cb(self, msg):
        """执行端请求"按指定锚点重新定位" (std_msgs/String, JSON; 见 protocol.TOPIC_PF_LOC_REINIT)

        行末原地转是纯旋转, 水平位移物理上必须为 0 —— 执行端把转向起点当真值发来。
        定位侧只负责按这个锚点把滤波器拉回来; 作业是否继续由执行端(ROW_END_HEAL)
        按自己的偏差判据决定, 这里不回执。
        """
        try:
            if not self._job_loc_heal:
                self.get_logger().info("作业中自愈已关闭, 忽略行末重定位请求")
                return
            req = json.loads(msg.data or "{}")
            x, y = float(req["x"]), float(req["y"])
            theta = float(req.get("theta", 0.0))
        except Exception as e:
            self.get_logger().info(f"行末重定位请求解析失败: {e} ({msg.data!r})")
            return
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(theta)):
            self.get_logger().info(f"行末重定位请求锚点非法: ({x}, {y}, {theta})")
            return
        if self._healing:
            self.get_logger().info("行末重定位: 已有自愈在进行, 忽略本次请求")
            return
        reason = str(req.get("reason", "row_end_dev"))
        # force_restart: 转向期发散(yaw 反馈卡死 / 位姿乱跑)会带坏滤波器内部状态
        # (现场 z 从 +11.7 掉到 -30.1、pitch -9.3°), 重发 initialpose 清不掉, 直接换进程。
        force = bool(req.get("force_restart", False))
        # 重发+等收敛要 10~40s, 必须离开订阅回调线程(否则执行器被堵住)
        threading.Thread(target=self._reinit_at, args=(x, y, theta, reason, force),
                         daemon=True).start()

    def _reinit_at(self, x, y, theta, reason, force_restart=False):
        """按调用方给的锚点重新定位: 先轻量重发 initialpose, 不收敛再 kill+重启

        为什么锚点优先于 _seed_pose: _seed_pose 采的是"最后 GOOD 时的位姿", 行末慢漂
        期间状态位一直是 GOOD(现场 conf 92%), 采到的正是被漂了 60cm 的那个位姿 ——
        拿它重启等于把错误位置固化。转向起点的水平分量才是这个场景唯一的真值。
        """
        try:
            healthy = (self._loc_alive() and not self._loc_unhealthy()[0]
                       and not force_restart)
            if healthy:
                self._set_healing(True)
                self.get_logger().info(
                    f"行末重定位({reason}): 先按锚点 ({x:.2f}, {y:.2f}, {theta:.3f}) "
                    f"重发 initialpose(不重启进程)")
                self._last_conf = 0.0
                self._last_conf_time = 0.0
                t0 = time.monotonic()
                self._publish_initialpose_with_retry(x, y, theta)
                if (self._confirm_lightning(
                        None, timeout=REINIT_CONFIRM_TIMEOUT)
                        and self._reanchor_after_confirm(
                            x, y, "行末重定位", target_yaw=theta)
                        and self._wait_pose_near(x, y, t0)):
                    self.get_logger().info("行末重定位完成: 已收敛到锚点")
                    return
                self.get_logger().info("行末重定位: 重发 initialpose 未收敛, 升级为 kill+重启")
            # ---- 升级: 只有换进程才能清掉滤波器内部状态(同 _heal_loc) ----
            with self._loc_proc_lock:
                self._set_healing(True)
                self.get_logger().info(
                    f"行末重定位({reason}): kill+重启 lightning, 以锚点 "
                    f"({x:.2f}, {y:.2f}, {theta:.3f}) 作初值")
                proc.pkill_f("run_loc_online")
                time.sleep(0.5)
                self._last_conf = 0.0
                self._last_conf_time = 0.0
                self._launch_locate()
                self._running_map = self._yaml_map_name()
                self._guard_last_launch = time.monotonic()
            t0 = time.monotonic()
            self._publish_initialpose_with_retry(x, y, theta, fresh_launch=True)
            if (self._confirm_lightning(
                    None, timeout=REINIT_CONFIRM_TIMEOUT)
                    and self._reanchor_after_confirm(
                        x, y, "行末重定位(重启)", target_yaw=theta)
                    and self._wait_pose_near(x, y, t0)):
                self.get_logger().info("行末重定位完成: 重启后已收敛到锚点")
            else:
                self.get_logger().info("行末重定位: 重启后仍未收敛, 交由上层看门狗/人工处理")
        except Exception as e:
            self.get_logger().info(f"行末重定位异常: {e}")
        finally:
            # 重定位后位姿会整体挪到锚点, 漂移熔断的旧滑窗必须清掉
            self._pose_hist.clear()
            self._wheel_move_t = time.monotonic()
            self._set_healing(False)

    def _wait_pose_near(self, x, y, since, timeout=None, tol=REINIT_TOL_M):
        """等 /odom_base 重新落到锚点附近(只认 since 之后采到的样本)

        since 过滤是关键: 重定位前 _seed_pose 里存的就是漂移后的位姿, 不滤时间会把
        "还没生效"误判成"已经收敛"。
        """
        timeout = REINIT_SETTLE_TIMEOUT if timeout is None else timeout
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if (self._seed_pose is not None and self._seed_t > since
                    and time.monotonic() - self._seed_t <= HEALTH_STATUS_STALE):
                d = math.hypot(self._seed_pose[0] - x, self._seed_pose[1] - y)
                if d <= tol:
                    self.get_logger().info(f"行末重定位: 位姿已回到锚点 {d*100:.1f}cm 内")
                    return True
            time.sleep(0.2)
        return False

    def _launch_locate(self):
        # 新进程从"从未定位成功"开始, 清空健康度跟踪, 避免沿用上一进程的失效状态
        self._loc_status = None
        self._loc_status_time = 0.0
        self._ever_good = False
        self._bad_since = None
        # lightning 输出重定向到日志文件, 便于 NDT 匹配失败时诊断 (原 DEVNULL 无法排查)。
        # 目录缺失/无权限都退回 DEVNULL: 定位是常驻守护, 不能因为写不了日志就不拉起
        # (paths.log_path 负责把 logs/ 先建出来)。
        try:
            log_file = open(paths.log_path("run_loc_online.log"), "a")
        except Exception:
            log_file = subprocess.DEVNULL
        subprocess.Popen(
            # flock: 与 start.sh 4e-6(开机常驻/自愈)共用同一把锁, 保证全车只有一个
            #   run_loc_online。本守护与 0x1405 的"先杀后起"之间存在 kill 空窗(0.5s),
            #   start.sh 自愈也可能同时判定"未运行"—— 只靠 _loc_alive() 轮询挡不住
            #   并发拉起(会出两个进程抢同一份地图/同一份日志)。锁随进程存活, 退出自动释放;
            #   抢不到时 flock -n 立即退出, 守护下一轮(5s 后)再判断, 不会堆积进程。
            ["flock", "-n", "/tmp/run_loc_online.lock",
             "ros2", "run", "lightning", "run_loc_online", "--config", paths.lightning_yaml()],
            start_new_session=True,
            stdout=log_file, stderr=log_file)
        if log_file is not subprocess.DEVNULL:
            log_file.close()  # 子进程已继承 fd, 父进程立即关闭避免句柄泄漏

    def _wait_initialpose_subscriber(self, timeout=10.0):
        """等待 /initialpose 出现订阅者 (run_loc_online 启动需 2~3s)

        Popen 异步启动进程后立即发布 initialpose 会因订阅未建立而丢失,
        run_loc_online 将永远等不到初始位姿 → 不初始化 → 不发布 confidence。
        """
        start = time.time()
        while time.time() - start < timeout:
            if self._pub_initialpose.get_subscription_count() > 0:
                self.get_logger().info(
                    f"/initialpose 订阅者已出现, 等待 {time.time()-start:.1f}s")
                return True
            time.sleep(0.5)
        self.get_logger().info(
            f"/initialpose 订阅者未出现, {int(timeout)}s 超时, 仍尝试发布")
        return False

    def _publish_initialpose_with_retry(self, x, y, theta, timeout=10.0, fresh_launch=False):
        """启动 run_loc_online 后发布初始位姿: 等待订阅者 + 重复发布, 防消息丢失

        fresh_launch=True: 刚 kill+重启过 run_loc_online。被 pkill 的旧进程订阅在
        DDS 发现表里仍可能存活 1~2s(残留), 立即轮询会误判"订阅者已出现"提前发布,
        而新进程还没建订阅 → initialpose 全丢 (2026-09-06 12:08 现场事故)。
        先固定等待 _FRESH_LAUNCH_GRACE, 让新进程完成订阅后再发布。
        """
        if fresh_launch:
            time.sleep(_FRESH_LAUNCH_GRACE)
        self._wait_initialpose_subscriber(timeout)
        time.sleep(0.5)  # 订阅建立后稍等, 确保消息能被接收
        self._publish_initialpose(x, y, theta)
        # volatile QoS 消息可能因时序仍丢失, 保险起见重复发布几次
        for i in range(3):
            time.sleep(0.5)
            self._publish_initialpose(x, y, theta)
            self.get_logger().info(f"initialpose 重复发布 #{i+1}")

    def _confirm_lightning(self, goal_handle=None, timeout=15.0):
        """初始位姿后等待 judge_only 收敛(confidence≥1.8), 再发 /lightning/confirm_init

        lightning 收到 /initialpose 只进入 judge_only(不发 TF map→base_link),
        必须再收 /lightning/confirm_init 才会正式初始化并广播 TF → odom_offset 才能发 /odom_base。
        ConfirmInit 会用当前 NDT 匹配位姿初始化; 收敛超时则不确认(位姿可能标错, 留给上层处理)。
        @param goal_handle 可为 None(自愈线程里没有 action goal, 不发 feedback)
        """
        if goal_handle is not None:
            self._fb(goal_handle, "running", "等待定位收敛")
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if self._last_conf_time > 0 and \
                    time.monotonic() - self._last_conf_time <= 5.0 and \
                    self._last_conf >= self._min_init_conf:
                if goal_handle is not None:
                    self._fb(goal_handle, "running", "定位收敛", f"confidence={self._last_conf:.2f}")
                for i in range(3):
                    self._pub_confirm_init.publish(Empty())
                    self.get_logger().info(f"confirm_init 发布 #{i+1}")
                    time.sleep(0.3)
                return True
            time.sleep(0.5)
        self.get_logger().info(
            f"等待定位收敛超时({int(timeout)}s), last_conf={self._last_conf:.2f}, 未发送 confirm_init")
        return False

    # ---- 执行 ----
    def _execute(self, goal_handle):
        req = self._parse_goal(goal_handle)
        cmd_id = str(req.get("cmd_id", ""))
        map_name = str(req.get("map_name", "map") or "map")
        target = req.get("target", {}) or {}
        self.get_logger().info(
            f"收到定位指令: cmd_id={cmd_id} map_name={map_name} "
            f"target=({target.get('x', 0)}, {target.get('y', 0)}, {target.get('theta', 0)})")

        try:
            map_path = str(req.get("map_path", "") or "")
            # 建图/导航/区域作业中禁止重定位/切图 (会改 map_path / 杀 lightning 打断建图或作业)
            if cmd_id in (CMD_LOC_START, CMD_LOC_SWITCH, CMD_LOC_REPUBLISH) and \
                    state.get_mode(self) in (state.MODE_MAPPING, state.MODE_NAVIGATION,
                                             state.MODE_REGION):
                goal_handle.abort()
                return self._err("建图/导航/作业中不能重定位/切换地图")
            with state.command_lock() as locked:
                if not locked:
                    goal_handle.abort()
                    return self._err(state.LOCK_BUSY_MSG)
                if cmd_id == CMD_LOC_SWITCH:
                    self._fb(goal_handle, "running", "切换地图", map_name)
                    self._publish_map_files(map_name, map_path)
                    self._update_lightning_map_path(map_name, map_path)
                    self._reset_odom_correction(f"切换地图 {map_name}")
                    goal_handle.succeed()
                    return self._ok(f"地图切换: {map_name}")

                if cmd_id == CMD_LOC_START:
                    x = float(target.get("x", 0)); y = float(target.get("y", 0))
                    theta = float(target.get("theta", 0))
                    strict_yaw = bool(target.get("strict_yaw", False))
                    # 复用优化: 进程存活 + 地图未变 + 滤波器健康 → 不重启, 直接重发初始位姿
                    # (lightning 只在启动时加载 yaml map_path, 换地图必须重启才能生效;
                    #  同图重定位每次都冷启动(20~40s)且冷启动阶段最易 NDT 发散)
                    # 例外(2026-10-20): 进程虽存活但已失效(ESKF 发散)时复用无效,
                    # 必须 kill 重启才能清掉滤波器内部状态, 见 _loc_unhealthy()。
                    self._fb(goal_handle, "running", "检查定位进程")
                    alive = self._loc_alive()
                    # 进程已死时不必判健康度(need_restart 已为真), 也避免状态停更误报
                    unhealthy, health_why = self._loc_unhealthy() if alive else (False, "")
                    need_restart = (not alive
                                    or (self._running_map != map_name)
                                    or unhealthy)
                    fresh_launch = False
                    if unhealthy:
                        self.get_logger().info(
                            f"定位进程存活但已失效({health_why}), 强制 kill 重启")
                    if need_restart:
                        self._fb(goal_handle, "running", "停止旧定位进程")
                        # 杀旧起新全程持锁: 与守护互斥, 防止 kill→launch 空窗被守护插进来双起
                        with self._loc_proc_lock:
                            proc.pkill_f("run_loc_online")   # 只杀定位进程, 不误伤建图 run_slam_online
                            time.sleep(0.5)
                            # 清掉旧实例残留的置信度, 防止误确认
                            self._last_conf = 0.0
                            self._last_conf_time = 0.0
                            self._fb(goal_handle, "running", "更新 lightning 地图路径", map_name)
                            self._update_lightning_map_path(map_name, map_path)
                            self._fb(goal_handle, "running", "启动 run_loc_online")
                            self._launch_locate()
                            self._running_map = map_name
                        fresh_launch = True
                    else:
                        self._fb(goal_handle, "running", "复用运行中的 run_loc_online", f"map={map_name}")
                        self._last_conf = 0.0
                        self._last_conf_time = 0.0
                    self._fb(goal_handle, "running", "发布初始位姿", f"({x:.2f}, {y:.2f}, {theta:.2f})")
                    # 等待 run_loc_online 订阅 /initialpose 后再发布, 防止初始位姿消息丢失
                    self._publish_strict_init_yaw(strict_yaw)
                    self._publish_initialpose_with_retry(x, y, theta, fresh_launch=fresh_launch)
                    # judge_only 收敛后发 confirm_init, 解除只判断模式 → 正式定位并广播 TF
                    try:
                        confirmed = self._confirm_lightning(goal_handle)
                    finally:
                        if strict_yaw:
                            self._publish_strict_init_yaw(False)
                    self._guard_suppress = False   # 定位指令恢复守护(进程意外退出时自动拉起)
                    if not confirmed:
                        goal_handle.abort()
                        return self._err(
                            "定位确认超时：Lightning 未在时限内收敛",
                            {"localized": False, "map_name": map_name,
                             "reason": "confirm_timeout",
                             "confidence": float(self._last_conf)})
                    anchored = self._reanchor_after_confirm(
                        x, y, f"0x1405 {map_name} ({x:.2f},{y:.2f})",
                        target_yaw=theta)
                    if not anchored:
                        goal_handle.abort()
                        return self._err(
                            "定位已收敛，但车体坐标锚点未闭合，请保持静止后重试",
                            {"localized": False, "map_name": map_name,
                             "reason": "anchor_not_closed",
                             "confidence": float(self._last_conf)})
                    pose = self._last_odom_pose
                    if (pose is None
                            or time.monotonic() - pose[3] > HEALTH_STATUS_STALE):
                        pose = (x, y, theta, time.monotonic())
                    self._save_persistent_seed(
                        pose[0], pose[1], pose[2], "0x1405 confirmed")
                    goal_handle.succeed()
                    return self._ok(
                        f"重定位完成: map={map_name}",
                        {"localized": True, "map_name": map_name,
                         "x": round(float(pose[0]), 3),
                         "y": round(float(pose[1]), 3),
                         "yaw": round(float(pose[2]), 6),
                         "confidence": float(self._last_conf),
                         "source": "loc_server"})

                if cmd_id == CMD_LOC_REPUBLISH:
                    # 补发初始位姿 (不重启定位进程): 后端未收到置信度时自动触发, 防 initialpose 丢失
                    x = float(target.get("x", 0)); y = float(target.get("y", 0))
                    theta = float(target.get("theta", 0))
                    strict_yaw = bool(target.get("strict_yaw", False))
                    fresh_launch = False
                    # 判定+拉起一并持锁: 与守护互斥, 否则守护同时判定"未运行"会双起
                    with self._loc_proc_lock:
                        if not self._loc_alive():
                            # 进程已退出(崩溃/被误杀): 补发前先按当前地图拉起, 否则 initialpose 无人接收
                            self._fb(goal_handle, "running", "定位进程已退出, 重新拉起", map_name)
                            self._update_lightning_map_path(map_name, map_path)
                            self._launch_locate()
                            self._running_map = map_name
                            fresh_launch = True
                    self._fb(goal_handle, "running", "补发初始位姿", f"({x:.2f}, {y:.2f}, {theta:.2f})")
                    self._publish_strict_init_yaw(strict_yaw)
                    self._publish_initialpose_with_retry(x, y, theta, fresh_launch=fresh_launch)
                    # 重新进入 judge_only 后同样需要 confirm_init 才会发 TF
                    try:
                        confirmed = self._confirm_lightning(goal_handle)
                    finally:
                        if strict_yaw:
                            self._publish_strict_init_yaw(False)
                    if not confirmed:
                        goal_handle.abort()
                        return self._err(
                            "补发初始位姿后定位确认超时",
                            {"localized": False, "map_name": map_name,
                             "reason": "confirm_timeout"})
                    if not self._reanchor_after_confirm(
                            x, y, f"0x1408 {map_name} ({x:.2f},{y:.2f})",
                            target_yaw=theta):
                        goal_handle.abort()
                        return self._err(
                            "补发初始位姿后车体坐标锚点未闭合",
                            {"localized": False, "map_name": map_name,
                             "reason": "anchor_not_closed"})
                    pose = self._last_odom_pose
                    if (pose is None
                            or time.monotonic() - pose[3] > HEALTH_STATUS_STALE):
                        pose = (x, y, theta, time.monotonic())
                    self._save_persistent_seed(
                        pose[0], pose[1], pose[2], "0x1408 confirmed")
                    goal_handle.succeed()
                    return self._ok("已补发初始位姿")

                if cmd_id == CMD_LOC_CANCEL:
                    # 会话式模型: 取消/结束定位 → 关闭 run_loc_online
                    # (只杀 run_loc_online, 不误伤建图的 run_slam_online)
                    self._fb(goal_handle, "running", "停止定位进程")
                    # 先置抑制再杀并全程持锁: 否则 pkill 与置位之间守护会判定"未运行"抢拉起,
                    # 用户已取消定位却仍有 lightning 残留(白烧 CPU + 干扰后续 0x1405)
                    self._guard_suppress = True    # 用户主动停止: 守护不再自动拉起, 下次 0x1405 恢复
                    with self._loc_proc_lock:
                        proc.pkill_f("run_loc_online")
                    self._running_map = None
                    goal_handle.succeed()
                    return self._ok("已停止定位进程")

                goal_handle.abort()
                return self._err(f"未知 cmd_id: {cmd_id}")
        except Exception as e:
            self.get_logger().info(f"定位指令执行异常: {e}")
            goal_handle.abort()
            return self._err(str(e))


def main(args=None):
    ActionNodeBase.run_server(LocServer, args=args)


if __name__ == "__main__":
    main()
