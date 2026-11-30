"""停障(避障)口径回归测试 —— 零依赖, 不需要 rclpy / 不连车。

覆盖 2026-09-27/28 现场定下来的几条口径, 都是踩过坑才改出来的、靠人肉读代码
回归不可靠, 故固化成断言:
  * 前方梯形判定区(含侧向随距离放宽、后方忽略)
  * "快到转弯"判定距离收 1m, 以及"阈值本就不足 1m 时不缩"的守卫
  * 8 帧建停 / 停障后 15s 锁定期 / 期满再 15 帧恢复(且锁定期从**停障建立**起算)
  * 停障恢复后磨盘让位 4s(窗口内车保持零速)
  * 感知断流(>2s)由 fail-open 改 fail-safe: 判为有障停车、上报 obstacle_source_ok
  * 避障模式('stop'/'detour'/'off')语义 + detour 只在 FOLLOW 段绕行
  * detour_supported 按"障碍源在不在"如实上报(障碍源缺失即降级)
  * 三款机型的 obstacle_threshold 默认值与各自 lidar_x 的补偿口径一致

被测代码是**真实实现**: 直接把 sbRosPackage/.../path_follower.py 读进来 exec,
用桩替掉 rclpy/消息包等外部依赖, 再拿 PathFollower.__new__() 造一个不跑 __init__
的实例(实例常量从 __init__ 的源码里按字面量取, 所以改了常量测试会跟着变)。

跑法(在 robot-controller/ 目录下):
    python -m unittest discover -s tests -v
    或  python tests/test_obstacle_guard.py
"""

import ast
import copy
import json
import os
import re
import sys
import time
import types
import unittest
from collections import deque

from sbkit.ros.motion_safety import MotionLimits, MotionSafetySupervisor

_HERE = os.path.dirname(os.path.abspath(__file__))
_ROOT = os.path.dirname(_HERE)
_PF_PATH = os.path.join(_ROOT, "sbRosPackage", "robot_path_follower",
                        "robot_path_follower", "path_follower.py")
_MODELS_DIR = os.path.join(_ROOT, "config", "models")

# 车体前缘的停障目标距离: obstacle_threshold = 本值 + |lidar_x|(见机型 yaml 注释)
BUMPER_TARGET_M = 3.0


# ══════════════════════════════════════════════════════════════
#  桩: 时钟 / 发布器 / 外部模块
# ══════════════════════════════════════════════════════════════

class _Stamp:
    """假时间戳: 只要 .nanoseconds, 且支持相减(代码里 (now - last).nanoseconds)"""

    __slots__ = ("nanoseconds",)

    def __init__(self, ns):
        self.nanoseconds = int(ns)

    def __sub__(self, other):
        return _Stamp(self.nanoseconds - other.nanoseconds)


class _Clock:
    """可控时钟: t 是秒, tick() 前进"""

    def __init__(self):
        self.t = 0.0

    def tick(self, dt):
        self.t += dt

    def now(self):
        return _Stamp(self.t * 1e9)


class _Pub:
    def __init__(self):
        self.msgs = []

    def publish(self, msg):
        self.msgs.append(msg)


class _Node:
    def __init__(self, *a, **k):
        pass


class _Mixin:
    """JobRecorderMixin 的桩 —— 必须是独立类, 不能直接用 object

    class PathFollower(JobRecorderMixin, Node) 里两个基类若都是 object 会 MRO 冲突。
    """


class _Msg:
    def __init__(self, **kw):
        self.__dict__.update(kw)


class _Twist:
    def __init__(self):
        self.linear = _Msg(x=0.0, y=0.0, z=0.0)
        self.angular = _Msg(x=0.0, y=0.0, z=0.0)


class _String:
    def __init__(self, data=""):
        self.data = data


def _stub(name, **attrs):
    m = types.ModuleType(name)
    for k, v in attrs.items():
        setattr(m, k, v)
    sys.modules[name] = m
    return m


_SRC = ""
_NS = {}


def _install_stubs():
    """把 path_follower 的外部依赖替成桩(不装真包, 本机也没有 rclpy)"""
    for name in ("rclpy", "geometry_msgs", "nav_msgs", "visualization_msgs",
                 "std_msgs", "sb_ros_log", "robot_path_follower"):
        _stub(name)
    _stub("rclpy.node", Node=_Node)
    _stub("geometry_msgs.msg", Twist=_Twist, Point=_Msg)
    _stub("nav_msgs.msg", Odometry=_Msg, Path=_Msg)
    _stub("visualization_msgs.msg", Marker=_Msg)
    _stub("std_msgs.msg", Bool=_Msg, Empty=_Msg, Float32=float, Int8=_Msg,
          String=_String)
    _stub("sb_ros_log.log",
          log_error=lambda *a, **k: None, log_warn=lambda *a, **k: None)
    _stub("robot_path_follower.control_law",
          LateralController=object,
          line_projection=lambda *a, **k: 0.0,
          norm_angle=lambda a: a)
    _stub("robot_path_follower.job_recorder", JobRecorderMixin=_Mixin)
    _stub("robot_path_follower.path_utils", PathUtils=object)
    # 参数文件落点(见 robot_actions.paths.node_params_path): 本机没有 ROS 工作区,
    # 直接回文件名即可 —— 被测逻辑不读参数文件。
    _stub("robot_actions", paths=None)
    _stub("robot_actions.paths", node_params_path=lambda env_var, filename: filename)
    _stub("robot_actions.protocol", TOPIC_ODOM_CORR_RESET="/odom_offset/reset_correction")
    try:
        import numpy  # noqa: F401
    except ImportError:   # 本机没装也不影响: 被测逻辑不用 numpy
        _stub("numpy", array=lambda *a, **k: None, ndarray=object)


def _load():
    """读源码 exec 成模块命名空间(即真实实现的第二份实例)"""
    global _SRC, _NS
    with open(_PF_PATH, encoding="utf-8") as f:
        _SRC = f.read()
    # robot_actions 的桩只在下面 exec 的 import 期间需要; 用完必须还原,
    # 否则同一进程里 test_route_repair 拿到的 robot_actions 是个空壳, 无法
    # 导入真实的 robot_actions.plan_detour (桩没有 __path__)。
    saved = {
        name: sys.modules.get(name)
        for name in ("robot_actions.protocol", "robot_actions.paths", "robot_actions")
    }
    _install_stubs()
    _NS = {
        "__name__": "robot_path_follower.path_follower",
        "__package__": "robot_path_follower",
        "__file__": _PF_PATH,
    }
    try:
        exec(compile(_SRC, _PF_PATH, "exec"), _NS)
    finally:
        for name, module in saved.items():
            if module is None:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = module


def _init_literal_consts(src):
    """从 __init__ 源码里取"字面量"赋值给 self 的属性

    这样 STOP_CONFIRM / RESUME_HOLD_SEC / VFD_RESUME_LEAD_SEC / OBS_TIMEOUT_SEC
    等常量都来自真实代码 —— 现场调了常量, 测试跟着变, 不会各测各的。
    """
    out = {}
    for node in ast.walk(ast.parse(src)):
        if isinstance(node, ast.FunctionDef) and node.name == "__init__":
            for st in ast.walk(node):
                if isinstance(st, ast.Assign) and len(st.targets) == 1:
                    t = st.targets[0]
                    if (isinstance(t, ast.Attribute) and isinstance(t.value, ast.Name)
                            and t.value.id == "self"):
                        try:
                            out[t.attr] = ast.literal_eval(st.value)
                        except (ValueError, SyntaxError):
                            pass
    return out


_load()
_PF = _NS["PathFollower"]
_CONSTS = _init_literal_consts(_SRC)

# 双头机的现场标定阈值 —— 多数用例用它(与车机当前值一致)
_THRESHOLD = 3.3769


def make_node(threshold=_THRESHOLD, mode="stop", state="FOLLOW", has_src=True):
    """造一个不跑 __init__ 的实例: 常量取真实 __init__ 的字面量, 时钟/发布器替成桩

    has_src: 障碍源(human_tracker_ros2)是否可用 —— __init__ 里 import 成功才为 True,
    失败会降级为无障碍模式。它决定 detour_supported 的上报值。
    """
    n = _PF.__new__(_PF)
    for k, v in _CONSTS.items():
        setattr(n, k, copy.deepcopy(v))
    n._clock = _Clock()
    n.get_clock = lambda: n._clock
    n.obstacle_status_pub = _Pub()
    n.obstacle_stop_dist = float(threshold)
    n.obstacles = []
    n._seg_remain = None
    n.state = state
    n.obstacle_mode = mode
    n._has_obstacle_src = has_src
    # 作业中定位自愈开关(2026-10-25 起默认关)。这些用例验的是自愈打开时的原有口径。
    n.job_loc_heal = True
    n._motion_safety = MotionSafetySupervisor(
        MotionLimits(max_linear=0.30, max_angular=0.30)
    )
    n._safety_last_issues = ()
    n.motion_safety_pub = _Pub()
    n._cmd_pub_raw = _Pub()
    n.cmd_pub = _NS["_GuardedTwistPublisher"](n, n._cmd_pub_raw)
    n.loop_cnt = 0
    return n


def tick(n, dt=1.0 / 30.0, times=1):
    for _ in range(times):
        n._clock.tick(dt)


def step(n, obstacle_hit, dt=1.0 / 30.0):
    """走一拍真实循环里的停障逻辑: 时钟前进 → 断流检测 → 门控 → 状态机"""
    tick(n, dt)
    n._update_obs_stale()
    if obstacle_hit is None:
        obstacle_hit = n._obstacle_hit_now()
    n._stop_hysteresis(obstacle_hit)
    return obstacle_hit


# ══════════════════════════════════════════════════════════════
#  1. 前方梯形判定区
# ══════════════════════════════════════════════════════════════

class TestFrontZone(unittest.TestCase):

    def _hit(self, obstacles, threshold=_THRESHOLD, seg_remain=None):
        n = make_node(threshold)
        n.obstacles = list(obstacles)
        n._seg_remain = seg_remain
        return n._check_obstacle()

    def test_正前方命中(self):
        self.assertTrue(self._hit([(3.0, 0.0)]))

    def test_超出判距不命中(self):
        self.assertFalse(self._hit([(_THRESHOLD + 0.01, 0.0)]))

    def test_侧向随距离放宽(self):
        # lx=3.0 → side_limit = 0.4 + 0.3*3.0 = 1.3m
        self.assertTrue(self._hit([(3.0, 1.2)]))
        self.assertFalse(self._hit([(3.0, 1.4)]))
        # 近了侧向就收窄: lx=1.0 → side_limit = 0.7m
        self.assertFalse(self._hit([(1.0, 0.9)]))

    def test_后方忽略(self):
        # STOP_BACK = -0.3: 车身后半的人/物不该触发停障(磨盘在车后)
        self.assertFalse(self._hit([(-1.0, 0.0)]))
        self.assertFalse(self._hit([(-0.31, 0.0)]))

    def test_无障碍不停车(self):
        self.assertFalse(self._hit([]))

    def test_多个障碍任一命中(self):
        self.assertTrue(self._hit([(5.0, 0.0), (2.0, 0.5)]))


# ══════════════════════════════════════════════════════════════
#  2. 快到转弯判定距离收 1m
# ══════════════════════════════════════════════════════════════

class TestTurnShrink(unittest.TestCase):

    def _hit(self, obstacles, seg_remain, threshold=_THRESHOLD):
        n = make_node(threshold)
        n.obstacles = list(obstacles)
        n._seg_remain = seg_remain
        return n._check_obstacle()

    def test_剩余里程不足时收1m(self):
        shrink = _CONSTS["OBSTACLE_TURN_SHRINK"]
        self.assertEqual(shrink, 1.0)
        # 剩余 2.0m < 阈值 3.3769 → 判距变 2.3769, 3.0m 外的障碍不再算数
        self.assertFalse(self._hit([(3.0, 0.0)], seg_remain=2.0))
        # 2.3769 之内仍要停
        self.assertTrue(self._hit([(2.0, 0.0)], seg_remain=2.0))

    def test_剩余里程充足不缩(self):
        self.assertTrue(self._hit([(3.0, 0.0)], seg_remain=10.0))

    def test_非前行态不缩(self):
        # _seg_remain=None(IDLE/转向态)时按原阈值判
        self.assertTrue(self._hit([(3.0, 0.0)], seg_remain=None))

    def test_阈值不足1m时守卫不缩(self):
        # 现场把阈值调到 ≤1m 时, 减 1m 会缩成 0 → 转角附近前方完全失去保护。
        # 守卫(stop_front > OBSTACLE_TURN_SHRINK)必须挡住这种"缩没了"。
        self.assertTrue(self._hit([(0.9, 0.0)], seg_remain=0.2, threshold=1.0))


# ══════════════════════════════════════════════════════════════
#  3. 8 帧建停 / 15s 锁定 / 15 帧恢复
# ══════════════════════════════════════════════════════════════

class TestStopHysteresis(unittest.TestCase):

    def test_八帧建停(self):
        n = make_node()
        for _ in range(n.STOP_CONFIRM - 1):
            step(n, True)
            self.assertFalse(n.obstacle_stop)
        step(n, True)
        self.assertTrue(n.obstacle_stop)
        self.assertIsNotNone(n._stop_since)

    def test_未满八帧可被中断(self):
        n = make_node()
        for _ in range(n.STOP_CONFIRM - 1):
            step(n, True)
        step(n, False)                 # 中间漏一拍
        self.assertEqual(n._stop_frame_cnt, n.STOP_CONFIRM - 2)
        step(n, True)
        self.assertFalse(n.obstacle_stop)

    def test_停障后15s内不判无障(self):
        n = make_node()
        for _ in range(n.STOP_CONFIRM):
            step(n, True)
        self.assertTrue(n.obstacle_stop)
        # 障碍立刻消失, 锁定期内走 400 拍(≈13s)仍不放行
        for _ in range(400):
            step(n, False)
            self.assertTrue(n.obstacle_stop)

    def test_锁定期满后需15帧确认(self):
        n = make_node()
        for _ in range(n.STOP_CONFIRM):
            step(n, True)
        # 直接快进到锁定期刚过(时钟跳, 不逐拍走)
        n._clock.tick(n.RESUME_HOLD_SEC + 0.05)
        for _ in range(n.RESUME_CONFIRM - 1):
            step(n, False, dt=0.0)
            self.assertTrue(n.obstacle_stop)
        step(n, False, dt=0.0)
        self.assertFalse(n.obstacle_stop)

    def test_锁定期从停障建立起算(self):
        '''人站车前 30s 才走: 锁定期早已过完, 人一走 0.5s 就复走, 不会"再等 15s"'''
        n = make_node()
        for _ in range(n.STOP_CONFIRM):
            step(n, True)
        for _ in range(int(30.0 * 30)):      # 人一直站着 30s
            step(n, True)
        self.assertTrue(n.obstacle_stop)
        for _ in range(n.RESUME_CONFIRM - 1):  # 人一走, 只需 15 帧(≈0.5s)
            step(n, False)
            self.assertTrue(n.obstacle_stop)
        step(n, False)
        self.assertFalse(n.obstacle_stop)


# ══════════════════════════════════════════════════════════════
#  4. 停障恢复的磨盘让位 4s
# ══════════════════════════════════════════════════════════════

class TestVfdResumeLead(unittest.TestCase):

    def _stopped_node(self):
        n = make_node()
        for _ in range(n.STOP_CONFIRM):
            step(n, True)
        n._clock.tick(n.RESUME_HOLD_SEC + 0.05)
        for _ in range(n.RESUME_CONFIRM):
            step(n, False, dt=0.0)
        return n

    def test_恢复即开让位窗口(self):
        n = self._stopped_node()
        self.assertFalse(n.obstacle_stop)
        self.assertIsNotNone(n._vfd_lead_until)
        lead = n._vfd_lead_until - n._clock.t
        self.assertAlmostEqual(lead, n.VFD_RESUME_LEAD_SEC, places=6)
        self.assertEqual(n.VFD_RESUME_LEAD_SEC, 4.0)

    def test_窗口内要求零速(self):
        n = self._stopped_node()
        n._clock.tick(n.VFD_RESUME_LEAD_SEC - 0.1)
        self.assertTrue(n._vfd_resume_hold())      # 还没到速 → 车继续等

    def test_窗口期满放行并清窗口(self):
        n = self._stopped_node()
        n._clock.tick(n.VFD_RESUME_LEAD_SEC + 0.1)
        self.assertFalse(n._vfd_resume_hold())
        self.assertIsNone(n._vfd_lead_until)       # 只放行一次, 窗口已清

    def test_未停障过不产生窗口(self):
        n = make_node()
        self.assertFalse(n._vfd_resume_hold())
        self.assertIsNone(n._vfd_lead_until)

    def test_停障关清掉让位窗口(self):
        n = self._stopped_node()
        n._obstacle_mode_cb(_String("off"))
        self.assertIsNone(n._vfd_lead_until)


# ══════════════════════════════════════════════════════════════
#  5. 感知断流 → fail-safe
# ══════════════════════════════════════════════════════════════

class TestObsStale(unittest.TestCase):

    def test_超时阈值(self):
        n = make_node()
        n._last_obs_time = n.get_clock().now()
        n._update_obs_stale()
        self.assertFalse(n._obs_stale)
        n._clock.tick(n.OBS_TIMEOUT_SEC - 0.1)
        n._update_obs_stale()
        self.assertFalse(n._obs_stale)
        n._clock.tick(0.2)
        n._update_obs_stale()
        self.assertTrue(n._obs_stale)

    def test_从未收到不算断流(self):
        # 启动时感知就不可用(降级路径), 不该把车永久按停
        n = make_node()
        n._last_obs_time = None
        n._clock.tick(100.0)
        n._update_obs_stale()
        self.assertFalse(n._obs_stale)
        self.assertFalse(n._obstacle_hit_now())

    def test_断流按有障处理车停住(self):
        """回归 fail-open 事故: 感知崩了不能当成"前方没人"放行"""
        n = make_node()
        n._last_obs_time = n.get_clock().now()
        n.obstacles = []                     # 崩前最后一帧恰好没人
        n._clock.tick(n.OBS_TIMEOUT_SEC + 0.1)
        n._update_obs_stale()
        self.assertTrue(n._obs_stale)
        self.assertTrue(n._obstacle_hit_now())
        for _ in range(n.STOP_CONFIRM):
            step(n, None)                    # 走真实门控(obstacle_hit=None)
        self.assertTrue(n.obstacle_stop)

    def test_停障关时断流不停车(self):
        # 'off' 优先于断流: 用户明确要求不判障, 不该反过来把车按死
        n = make_node(mode="off")
        n._last_obs_time = n.get_clock().now()
        n._clock.tick(n.OBS_TIMEOUT_SEC + 0.1)
        self.assertFalse(n._obstacle_hit_now())

    def test_空闲态断流不判障(self):
        """2026-09-30 现场: 作业结束/暂停(IDLE)时断流仍被判有障, obstacle_detected 一直顶起

        车没在动就没有需要保护的移动, 断流 fail-safe 只该管"会发运动指令"的状态;
        否则这个 stop 还会带进下一场作业开头(要先等满 RESUME_HOLD_SEC 才肯走)。
        """
        for state in ("IDLE", "TURN_SETTLE", "TURN_WAIT"):
            n = make_node(state=state)
            n._last_obs_time = n.get_clock().now()
            n._clock.tick(n.OBS_TIMEOUT_SEC + 0.1)
            n._update_obs_stale()
            self.assertTrue(n._obs_stale, state)          # 断流本身照报
            self.assertFalse(n._obstacle_hit_now(), state)  # 但不判障
            for _ in range(n.STOP_CONFIRM + 2):
                step(n, None)
            self.assertFalse(n.obstacle_stop, state)      # 车没被按停

    def test_断流不自动清空障碍(self):
        # 上报的 obstacle_distance 要留"最后已知值", 靠 obstacle_source_ok 区分口径
        n = make_node()
        n.obstacles = [(2.0, 0.0)]
        n._last_obs_time = n.get_clock().now()
        n._clock.tick(n.OBS_TIMEOUT_SEC + 0.1)
        step(n, None)
        self.assertEqual(n.obstacles, [(2.0, 0.0)])

    def test_上报表带断流标志(self):
        n = make_node()
        n._last_obs_time = n.get_clock().now()
        n._update_obs_stale()
        n._publish_obstacle_status()
        ok = json.loads(n.obstacle_status_pub.msgs[-1].data)
        self.assertTrue(ok["obstacle_source_ok"])
        self.assertTrue(ok["detour_supported"])      # 障碍源在 → 具备绕障能力
        n._clock.tick(n.OBS_TIMEOUT_SEC + 0.1)
        n._update_obs_stale()
        n._publish_obstacle_status()
        bad = json.loads(n.obstacle_status_pub.msgs[-1].data)
        self.assertFalse(bad["obstacle_source_ok"])

    def test_障碍源缺失时不上报绕障能力(self):
        """human_tracker_ros2 未 source/未编译 → 降级为无障碍模式, detour 也就无从谈起

        必须如实报 false: 上层若按 true 下发 detour, 车机上没人会去绕。
        """
        n = make_node(has_src=False)
        n._publish_obstacle_status()
        bad = json.loads(n.obstacle_status_pub.msgs[-1].data)
        self.assertFalse(bad["detour_supported"])

    def test_断流恢复后走正常恢复确认(self):
        n = make_node()
        n._last_obs_time = n.get_clock().now()
        n._clock.tick(n.OBS_TIMEOUT_SEC + 0.1)
        for _ in range(n.STOP_CONFIRM):
            step(n, None)
        self.assertTrue(n.obstacle_stop)
        # 感知恢复(一直在出数)且确实没人 → 走正常口径: 15s 锁定 + 15 帧确认
        for _ in range(int(n.RESUME_HOLD_SEC * 30) + n.RESUME_CONFIRM + 10):
            n._last_obs_time = n.get_clock().now()
            step(n, None)
        self.assertFalse(n._obs_stale)
        self.assertFalse(n.obstacle_stop)
        self.assertIsNotNone(n._vfd_lead_until)        # 恢复同样让位磨盘


# ══════════════════════════════════════════════════════════════
#  6. 避障模式 stop / detour / off
# ══════════════════════════════════════════════════════════════

class TestObstacleMode(unittest.TestCase):

    def test_停障关完全不判障(self):
        n = make_node(mode="off")
        n.obstacles = [(2.0, 0.0)]
        self.assertFalse(n._obstacle_hit_now())

    def test_停障关立刻解除在生效的停障(self):
        n = make_node()
        for _ in range(n.STOP_CONFIRM):
            step(n, True)
        self.assertTrue(n.obstacle_stop)
        n._obstacle_mode_cb(_String("off"))
        self.assertFalse(n.obstacle_stop)     # 不该让用户干等 15s+0.5s
        self.assertIsNone(n._stop_since)

    def test_停障开照常判障(self):
        n = make_node()
        n.obstacles = [(2.0, 0.0)]
        n._obstacle_mode_cb(_String("stop"))
        self.assertEqual(n.obstacle_mode, "stop")
        self.assertTrue(n._obstacle_hit_now())

    def test_detour被接受(self):
        """2026-10-16 起重新放行 detour: 执行端在 FOLLOW 段横向平移绕行

        2026-09-27~10-16 之间曾硬拒 detour(只停障), 本条锁住新口径不再回退。
        """
        n = make_node(mode="off")
        n._obstacle_mode_cb(_String("detour"))
        self.assertEqual(n.obstacle_mode, "detour")
        n2 = make_node(mode="stop")
        n2._obstacle_mode_cb(_String("detour"))
        self.assertEqual(n2.obstacle_mode, "detour")

    def test_detour不清掉已建立的停障(self):
        """detour 是"绕", 不是"不判障" —— 已建立的停障仍由障碍本身解除

        与 'off' 的区别正在这里: off 是用户要求立刻放行, detour 只换绕行策略。
        """
        n = make_node()
        for _ in range(n.STOP_CONFIRM):
            step(n, True)
        self.assertTrue(n.obstacle_stop)
        n._obstacle_mode_cb(_String("detour"))
        self.assertTrue(n.obstacle_stop)
        self.assertIsNotNone(n._stop_since)

    def test_上报当前模式(self):
        """/obstacle_status 要带 obstacle_mode, 否则上层(App)无法回填当前值"""
        n = make_node()
        n._obstacle_mode_cb(_String("detour"))
        rep = json.loads(n.obstacle_status_pub.msgs[-1].data)
        self.assertEqual(rep["obstacle_mode"], "detour")

    def test_大小写与空白容错(self):
        n = make_node()
        n._obstacle_mode_cb(_String(" Detour "))
        self.assertEqual(n.obstacle_mode, "detour")

    def test_非法值被忽略(self):
        n = make_node(mode="stop")
        for bad in ("", "STOPX", "绕障", "DETOURX", None):
            n._obstacle_mode_cb(_String(bad))
            self.assertEqual(n.obstacle_mode, "stop")


# ══════════════════════════════════════════════════════════════
#  7. 机型默认值的补偿口径(obstacle_threshold = 3.0 + |lidar_x|)
# ══════════════════════════════════════════════════════════════

_MODEL_FILES = ("robot_grinder_1h.yaml", "robot_grinder_2h.yaml", "robot_grinder_3h.yaml")
_RE_LIDAR_X = re.compile(r"(?m)^\s*lidar_x:\s*(-?\d+(?:\.\d+)?)")
_RE_OBST = re.compile(r"(?m)^\s*obstacle_threshold:\s*(-?\d+(?:\.\d+)?)")


class TestModelDefaults(unittest.TestCase):
    """path_follower 拿不到 lidar_x, 只用 obstacle_threshold —— 两者必须人工同步

    回归点: 现场重标 lidar_x 后忘了改 obstacle_threshold, 停障点会随偏置一起漂,
    表现为"阈值没动、车却停得更近/更远了"。
    """

    def test_三款机型阈值与lidar_x一致(self):
        for name in _MODEL_FILES:
            path = os.path.join(_MODELS_DIR, name)
            with open(path, encoding="utf-8") as f:
                text = f.read()
            m_lx = _RE_LIDAR_X.search(text)
            m_ob = _RE_OBST.search(text)
            self.assertIsNotNone(m_lx, f"{name}: 缺 lidar_x")
            self.assertIsNotNone(m_ob, f"{name}: 缺 obstacle_threshold")
            lidar_x = float(m_lx.group(1))
            threshold = float(m_ob.group(1))
            self.assertAlmostEqual(
                threshold, BUMPER_TARGET_M + abs(lidar_x), places=4,
                msg=f"{name}: obstacle_threshold={threshold} 应等于 "
                    f"{BUMPER_TARGET_M} + |lidar_x|={abs(lidar_x)}")

    def test_阈值落在参数页量程内(self):
        # 量程见 grinder_params.py 的 _num("obstacle_threshold", ..., 0.1, 5.0, 0.01),
        # 越界会让参数页「恢复默认值」被校验拒掉
        for name in _MODEL_FILES:
            with open(os.path.join(_MODELS_DIR, name), encoding="utf-8") as f:
                v = float(_RE_OBST.search(f.read()).group(1))
            self.assertGreaterEqual(v, 0.1)
            self.assertLessEqual(v, 5.0)


# ══════════════════════════════════════════════════════════════
#  8. 横偏发散告警 / 停车 (2026-10-20, 见 _LAT_* 常量)
# ══════════════════════════════════════════════════════════════

def make_lat_node():
    """只装横偏判定需要的东西: 用假时钟推进 10s/5s 窗口, 自停只记原因不跑真实 _cmd_stop"""
    n = make_node()
    n.lateral_pub = _Pub()
    n._lat_hist = deque()
    n._lat_warn = False
    n._lat_over_since = None
    n._lat_pub_ts = 0.0
    n._stopped = None
    n._cmd_stop = lambda reason="cmd=stop": setattr(n, "_stopped", reason)
    return n


def feed(n, cross, secs, fps=10.0):
    """按 fps 喂 secs 秒的横偏, 返回最后一拍的 (限速比例, 是否停车)"""
    out = (1.0, False)
    for _ in range(int(secs * fps)):
        out = n._update_lateral(cross)
        tick(n, 1.0 / fps)
    return out


class TestLateralDrift(unittest.TestCase):

    def test_正常横偏不告警(self):
        n = make_lat_node()
        self.assertEqual(feed(n, 0.08, 20.0), (1.0, False))
        self.assertFalse(n._lat_warn)
        self.assertEqual(n.lateral_pub.msgs, [])      # 没进告警态就不上报

    def test_持续变大到15cm降速50(self):
        n = make_lat_node()
        out = (1.0, False)
        for i in range(120):                          # 12s 内 16cm → 20cm
            out = n._update_lateral(0.16 + 0.04 * i / 119)
            tick(n, 0.1)
        self.assertEqual(out, (0.5, False))
        self.assertTrue(n._lat_warn)
        self.assertEqual(json.loads(n.lateral_pub.msgs[-1].data)["level"], "warn")

    def test_回落解除降速(self):
        n = make_lat_node()
        for i in range(120):
            n._update_lateral(0.16 + 0.04 * i / 119)
            tick(n, 0.1)
        self.assertTrue(n._lat_warn)
        out = feed(n, 0.10, 2.0)                      # 回落到 13cm 以下
        self.assertEqual(out, (1.0, False))
        self.assertFalse(n._lat_warn)
        self.assertEqual(json.loads(n.lateral_pub.msgs[-1].data)["level"], "ok")

    def test_持续30cm停车并上报自停原因(self):
        n = make_lat_node()
        out = feed(n, 0.32, 5.2)
        self.assertEqual(out, (1.0, True))
        self.assertEqual(n._stopped, "lateral_drift")
        self.assertEqual(json.loads(n.lateral_pub.msgs[-1].data)["level"], "pause")
        # 自停原因必须进 SELF_FAULT_REASONS, 否则上层拿不到原因、App 不会弹框
        self.assertIn("lateral_drift", _NS["SELF_FAULT_REASONS"])

    def test_阈值附近抖动不误报(self):
        # 在 15cm 上下抖(±2cm)但没在增大: 不能降速; 计时可被迟滞维持, 但"未增大"不触发
        n = make_lat_node()
        for i in range(150):
            n._update_lateral(0.15 + (0.02 if i % 2 else -0.02))
            tick(n, 0.1)
        self.assertFalse(n._lat_warn)
        self.assertEqual(n.lateral_pub.msgs, [])


# ══════════════════════════════════════════════════════════════
#  9. 行末自愈 (2026-10-20, 见 ROW_END_HEAL / _begin_row_end_heal)
# ══════════════════════════════════════════════════════════════

class TestRowEndHeal(unittest.TestCase):

    def _node(self):
        n = make_node()
        n.cmd_pub = _Pub()
        n.loc_reinit_pub = _Pub()
        n.row_end_dev_max = 0.30
        n._ctrl_yaw = 0.5
        n._turn_start_x, n._turn_start_y = 1.0, 2.0
        n._anchor_x, n._anchor_y = 1.0, 2.0
        n._turn_max_step = 0.026
        return n

    def test_转向起点取中位数不被单帧尖峰拉偏(self):
        # 5 帧里混一两个 1~2cm 尖峰: 均值会被拉偏, 中位数不会(现场 23.1mm 抖动那次)
        med = _NS["_median5"]
        self.assertAlmostEqual(med([0.0, 0.0, 1.0, 0.0, 0.0]), 0.0)
        self.assertAlmostEqual(med([0.0, 0.0, 0.0, 1.0, 10.0]), 0.0)
        self.assertAlmostEqual(med([1.0, 2.0, 3.0, 4.0]), 2.5)   # 偶数个退化取中间均值

    def test_开始行末自愈停车并按锚点请求重定位(self):
        n = self._node()
        n._begin_row_end_heal(0.62)
        self.assertEqual(n.state, "ROW_END_HEAL")
        self.assertIsNotNone(n._row_end_heal_since)
        self.assertEqual(len(n.cmd_pub.msgs), 1)          # 先发一帧零速
        req = json.loads(n.loc_reinit_pub.msgs[-1].data)
        self.assertAlmostEqual(req["x"], 1.0)
        self.assertAlmostEqual(req["y"], 2.0)
        self.assertAlmostEqual(req["theta"], 0.5)
        self.assertEqual(req["reason"], "row_end_dev")

    def test_分级常量口径(self):
        # 验收线 ≤ 告警线(row_end_dev_max) ≤ 自愈上限, 且单帧突跳判据小于自愈上限:
        # 反过来会出现"还没到告警线就先自愈"或"真滑移被当成慢漂硬压"
        tol = _NS["ROW_END_TOL_M"]
        cap = _NS["ROW_END_HEAL_MAX_M"]
        split = _NS["ROW_END_STEP_SPLIT_M"]
        self.assertLessEqual(tol, 0.30)
        self.assertGreater(cap, 0.30)
        self.assertLessEqual(split, 0.05)


class TestTurnDivergence(unittest.TestCase):
    """转向期定位发散保护 —— 2026-10-20 现场: 车没动位姿往北跑 1.1m/9s,
    yaw 卡在 92.8° 20s 只变 0.25°, 控制器以为没转到位一直转(实际转过头)。"""

    def _node(self, yaw=0.0):
        n = make_node(state="TURN")
        n.cmd_pub = _Pub()
        n.loc_reinit_pub = _Pub()
        n.master_running = True
        n._loc_healing = False
        n._ctrl_yaw = yaw
        n._turn_start_x, n._turn_start_y = 1.0, 2.0
        n._turn_start_yaw = yaw
        n._turn_pose_hist = deque()
        n._turn_cmd_since = None
        n.robot_x, n.robot_y = 1.0, 2.0
        return n

    def _set_hist(self, n, dx, dy, age_s):
        """把一条 age_s 秒前的历史样本塞进滑窗(时间用真实 monotonic, 与实现同源)"""
        t = time.monotonic() - age_s
        n._turn_pose_hist.append((t, n.robot_x - dx, n.robot_y - dy))

    def test_位姿自己在走判发散并强制重启(self):
        n = self._node(yaw=1.62)
        n._turn_cmd_since = time.monotonic()   # yaw 判据不参与, 只测速度判据
        self._set_hist(n, 0.20, 0.0, 0.7)   # 0.7s 走了 20cm → 28cm/s
        self.assertTrue(n._guard_turn_divergence(1.62))
        self.assertEqual(n.state, "ROW_END_HEAL")
        req = json.loads(n.loc_reinit_pub.msgs[-1].data)
        self.assertTrue(req["force_restart"])
        self.assertEqual(req["reason"], "loc_turn_drift")
        self.assertAlmostEqual(req["x"], 1.0)

    def test_yaw卡死判发散(self):
        n = self._node(yaw=1.62)
        n._turn_cmd_since = time.monotonic() - 5.0    # 已发 5s 旋转指令
        self._set_hist(n, 0.001, 0.0, 0.7)      # 位置基本没动
        self.assertTrue(n._guard_turn_divergence(1.62))
        req = json.loads(n.loc_reinit_pub.msgs[-1].data)
        self.assertEqual(req["reason"], "loc_yaw_stuck")

    def test_正常转向不误报(self):
        n = self._node(yaw=0.0)
        n._turn_cmd_since = time.monotonic() - 5.0
        self._set_hist(n, 0.01, 0.0, 0.7)       # 1.4cm/s 的慢漂
        # 5s 转了 30°(0.52rad) → 有反馈, 不判卡死
        self.assertFalse(n._guard_turn_divergence(0.52))
        self.assertEqual(n.state, "TURN")

    def test_定位自愈窗口内不重复判故障(self):
        n = self._node(yaw=1.62)
        n._loc_healing = True
        n._turn_cmd_since = time.monotonic() - 5.0
        self._set_hist(n, 0.20, 0.0, 0.7)
        self.assertFalse(n._guard_turn_divergence(1.62))
        self.assertEqual(n.state, "TURN")


class TestJumpFaultHeal(unittest.TestCase):
    """远跳变 3s 未稳定 → 先按跳变前位姿自动重定位, 不再直接停作业 (2026-10-24)"""

    def _node(self):
        n = make_node(state="FOLLOW")
        n.cmd_pub = _Pub()
        n.loc_reinit_pub = _Pub()
        n.master_running = True
        n._loc_healing = False
        n._ctrl_yaw = 0.5
        n._ctrl_x, n._ctrl_y = 1.0, 2.0
        n._ctrl_jump_ref = (1.0, 2.0)
        n._ctrl_jump_offset0 = 0.47
        n._ctrl_jump_hold_since = time.monotonic() - 3.0
        n._fault_reason = None
        n.robot_x, n.robot_y = 2.0, 3.0
        n._turn_pose_hist = deque()
        n._rec_close = lambda *a, **k: None
        n._lat_hist = deque()
        n._lat_warn = False
        n.path_pts = None
        return n

    def test_超时改为自动重定位不停作业(self):
        n = self._node()
        n._begin_jump_fault_heal(1.08)
        self.assertEqual(n.state, "ROW_END_HEAL")
        self.assertTrue(n.master_running)          # 作业不收尾
        self.assertIsNone(n._fault_reason)         # 不上报 loc_fault, App 不弹框
        self.assertEqual((n._anchor_x, n._anchor_y), (1.0, 2.0))
        self.assertEqual(n._heal_resume, "jump")
        self.assertEqual(n._heal_resume_state, "FOLLOW")
        self.assertEqual(len(n.cmd_pub.msgs), 1)   # 先发一帧零速
        req = json.loads(n.loc_reinit_pub.msgs[-1].data)
        self.assertEqual(req["reason"], "loc_fault")
        self.assertAlmostEqual(req["x"], 1.0)
        self.assertAlmostEqual(req["y"], 2.0)
        self.assertAlmostEqual(req["theta"], 0.5)
        # 交给 loc_server 先走轻量 initialpose, 不收敛它会自己升级为重启
        self.assertFalse(req.get("force_restart", False))

    def test_无冻结参考时仍按原口径停车(self):
        n = self._node()
        n._ctrl_jump_ref = None
        n._begin_jump_fault_heal(0.9)
        self.assertEqual(n.state, "IDLE")
        self.assertFalse(n.master_running)
        self.assertEqual(n._fault_reason, "loc_fault")

    def test_收敛后清冻结并恢复原作业状态(self):
        n = self._node()
        n._begin_jump_fault_heal(1.08)
        n._anchor_x = n._anchor_y = None      # _control 判收敛前已清锚点
        n.robot_x, n.robot_y = 1.05, 2.02
        n._finish_jump_heal(0.054, 0.52)
        self.assertEqual(n.state, "FOLLOW")
        self.assertIsNone(n._ctrl_jump_hold_since)
        self.assertIsNone(n._ctrl_jump_ref)
        self.assertIsNone(n._row_end_heal_since)
        self.assertIsNone(n._heal_resume_state)
        self.assertAlmostEqual(n._ctrl_x, 1.05)
        self.assertAlmostEqual(n._ctrl_y, 2.02)
        self.assertTrue(n.master_running)     # 全程未停车


class LongStraightObservabilityTest(unittest.TestCase):
    def test_only_middle_of_long_follow_is_admitted(self):
        fn = _NS["long_straight_observability_safe"]
        common = dict(
            state="FOLLOW", running=True, seg_len=67.76, s=30.0,
            wheel_fresh=True, loc_healing=False,
            lateral_warn=False, ndt_low_confidence=True, min_length_m=20.0,
            checkpoint_margin_m=6.0, segment_dev_m=0.0,
            max_segment_dev_m=0.05,
        )
        self.assertTrue(fn(**common))
        self.assertFalse(fn(**{**common, "s": 62.0}))
        self.assertFalse(fn(**{**common, "seg_len": 1.0, "s": 0.5}))
        self.assertFalse(fn(**{**common, "state": "TURN"}))
        self.assertFalse(fn(**{**common, "wheel_fresh": False}))
        self.assertFalse(fn(**{**common, "loc_healing": True}))
        self.assertFalse(fn(**{**common, "lateral_warn": True}))
        self.assertTrue(fn(**{
            **common,
            "ndt_low_confidence": False,
            "loc_status_following_dr": True,
        }))
        self.assertFalse(fn(**{
            **common,
            "ndt_low_confidence": False,
            "loc_status_following_dr": False,
        }))
        self.assertFalse(fn(**{**common, "segment_dev_m": 0.06}))


class TestChassisFeedbackGuard(unittest.TestCase):
    """底盘断链必须先报 chassis_no_feedback，不能被误判成定位 yaw 卡死。"""

    def test_非零指令起步宽限内不误报(self):
        guard = _NS["chassis_feedback_fault"]
        self.assertFalse(guard(True, 10.0, None, 11.9))

    def test_超过宽限且完全无反馈则报故障(self):
        guard = _NS["chassis_feedback_fault"]
        self.assertTrue(guard(True, 10.0, None, 12.1))

    def test_反馈新鲜时不报故障(self):
        guard = _NS["chassis_feedback_fault"]
        self.assertFalse(guard(True, 10.0, 12.0, 12.2))

    def test_反馈中断超时则报故障(self):
        guard = _NS["chassis_feedback_fault"]
        self.assertTrue(guard(True, 10.0, 10.0, 12.1))

    def test_零速指令不判底盘故障(self):
        guard = _NS["chassis_feedback_fault"]
        self.assertFalse(guard(False, 10.0, None, 20.0))

    def test_发布非零指令前先核验轮速反馈(self):
        n = make_node(state="TURN")
        n._cmd_pub_raw = _Pub()
        n._wheel_fb_ts = None
        n._motion_cmd_since = time.monotonic() - 2.1
        reasons = []
        n._cmd_stop = reasons.append
        twist = _Twist()
        twist.angular.z = 0.1
        n._publish_auto_cmd(twist)
        self.assertEqual(reasons, ["chassis_no_feedback"])
        self.assertEqual(n._cmd_pub_raw.msgs, [])

    def test_轮速反馈正常时照常发布(self):
        n = make_node(state="TURN")
        n._cmd_pub_raw = _Pub()
        n._wheel_fb_ts = time.monotonic()
        n._motion_cmd_since = time.monotonic() - 2.1
        n._wheel_linear = 0.03
        n._wheel_angular = 0.0
        n._chassis_no_motion_since = None
        n._cmd_stop = lambda reason: self.fail(reason)
        twist = _Twist()
        twist.angular.z = 0.1
        n._publish_auto_cmd(twist)
        self.assertEqual(len(n._cmd_pub_raw.msgs), 1)
        self.assertAlmostEqual(n._cmd_pub_raw.msgs[0].angular.z, 0.1)

    def test_反馈正常但车轮持续不动则报底盘未执行(self):
        n = make_node(state="TURN")
        n._cmd_pub_raw = _Pub()
        n._wheel_fb_ts = time.monotonic()
        n._motion_cmd_since = time.monotonic() - 4.0
        n._wheel_linear = 0.0
        n._wheel_angular = 0.0
        n._chassis_no_motion_since = time.monotonic() - 2.0
        reasons = []
        n._cmd_stop = reasons.append
        twist = _Twist()
        twist.angular.z = 0.1
        n._publish_auto_cmd(twist)
        self.assertEqual(reasons, ["chassis_not_moving"])
        self.assertEqual(n._cmd_pub_raw.msgs, [])


class TestMotionSafetyOutput(unittest.TestCase):
    def test_auto_output_is_clamped_by_common_safety_gate(self):
        n = make_node(state="FOLLOW")
        n._wheel_fb_ts = time.monotonic()
        n._motion_cmd_since = None
        twist = _Twist()
        twist.linear.x = 1.0
        twist.angular.z = -0.8

        n._publish_auto_cmd(twist)

        self.assertEqual(len(n._cmd_pub_raw.msgs), 1)
        self.assertAlmostEqual(n._cmd_pub_raw.msgs[0].linear.x, 0.30)
        self.assertAlmostEqual(n._cmd_pub_raw.msgs[0].angular.z, -0.30)
        state = json.loads(n.motion_safety_pub.msgs[-1].data)
        self.assertIn("linear_speed_limit", state["decision"]["issues"])

    def test_runtime_estop_stops_all_following_output(self):
        n = make_node(state="FOLLOW")
        n._wheel_fb_ts = time.monotonic()
        n._motion_cmd_since = None
        n._motion_safety_cmd_cb(
            _String(json.dumps({"action": "estop", "reason": "operator"}))
        )
        self.assertTrue(n._motion_safety.emergency_stop)
        self.assertAlmostEqual(n._cmd_pub_raw.msgs[-1].linear.x, 0.0)
        self.assertAlmostEqual(n._cmd_pub_raw.msgs[-1].angular.z, 0.0)

        twist = _Twist()
        twist.linear.x = 0.1
        n._publish_auto_cmd(twist)
        self.assertAlmostEqual(n._cmd_pub_raw.msgs[-1].linear.x, 0.0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
