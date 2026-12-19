"""FAST-LIO 崩溃自动恢复看门狗（2026-12-18）。

背景（collected_logs/robot_logs_20261215_170751）：
  - 16:46:27 推算/定位丢失后车停了，但研磨机没停，原地磨了约 14s；
    17:00:24 第二次丢失空转 13s。根因是研磨机只在 App 点暂停/停止时才关，
    safety_guard 丢定位只把速度清零、不管研磨机，coverage 丢定位只"原地等"。
  - 同一时段 DR 满 60s 被判 LOST，而 FAST-LIO 其实还在工作——这个 60s/15m
    截止已在 relocalization.cpp 移除，DR 现在只看 LIO 是否还在递推。
  - 17:02:39 全局重定位认错位置（y=-0.48 vs 实际 16.9）：所以恢复时不能从零
    盲搜，必须把「崩溃前最后的 global_pose」作为 /initialpose 初值重新定位。

本模块在 App 桥的后台 asyncio 任务里周期检查，仅当「作业正在运行 + /odom 停流」
才判定 FAST-LIO 崩溃并按安全顺序恢复：

    停研磨机 → 停车(coverage/pause) → robot.sh restart lio
    → 等 /odom 恢复 → 以崩溃前位姿发 /initialpose 重定位
    → 等 TRACKING+ready → 重启研磨机 + 续作(coverage/start)

设计原则（便于无 ROS 环境单测）：
  - 本模块不 import rclpy，也不 import ros_bridge；所有对 ROS/进程的动作都通过
    注入的 deps 完成（与 job_control.py 同款风格）。
  - deps 至少提供：
      node                      AppBridgeNode（有 get_latest / publish_initial_pose）
      is_mapping() -> bool      是否处于建图会话（建图时 lio 行为不同，不触发）
      is_transitioning() -> bool 建图正在切栈（启动/保存/切回导航）：完全避开
      command_locked() -> bool   system._lock 被进程管理命令占用：避开，防并发重启
      job_state() -> str        当前 /job_state（'running'/'paused'/...）
      stop_grinder()            await，立刻停磨盘（复用 job_control.stop_job）
      pause_coverage() -> (ok,msg) await，停车（复用 coverage/pause 服务）
      restart_lio() -> (ok,msg) await，重启 lio 模块（复用 system._run）
      wait_localized(timeout) -> (ok, info) await，轮询到 TRACKING+ready
      sleep(sec)                await
      now() -> float            monotonic 秒
      log(msg)                  日志回调
"""
import asyncio
from types import SimpleNamespace

# ---- 可调参数（通过模块级常量注入，测试可 monkeypatch）----
# /odom 停流多久判 FAST-LIO 崩溃。必须 > lio 正常发布间隔(10Hz=0.1s) + 抖动余量，
# 又不能太长（现场空转 13~14s 已不可接受）。3s 覆盖偶发丢帧又明显短于事故空转时长。
ODOM_STALL_S = 3.0
# 轮询周期。
POLL_S = 0.5
# 重启 lio 后等 /odom 恢复的最长时间（robot.sh restart lio 自带 wait_topic /odom 30s）。
WAIT_ODOM_S = 45.0
# 发 /initialpose 后等重新定位成功的最长时间。
WAIT_LOCALIZE_S = 60.0
# 两次恢复之间的最小间隔，防止 lio 起不来时反复重启（作业会被留在暂停态）。
RECOVERY_COOLDOWN_S = 20.0


class LioRecovery:
    """纯逻辑看门狗；构造时注入 deps，run() 为常驻协程。"""

    def __init__(self, deps):
        # 接受 dict 或命名空间，统一成属性访问（app.py 装配用 dict，测试注入桩也用 dict）。
        self.deps = SimpleNamespace(**deps) if isinstance(deps, dict) else deps
        self._busy = False
        self._last_recovery = None  # monotonic 秒
        self._recovery_count = 0

    async def run(self):
        await self.deps.log('LIO recovery watchdog started')
        while True:
            try:
                await self._tick()
            except asyncio.CancelledError:
                raise
            except Exception as error:  # noqa: BLE001 - 看门狗自身绝不能崩
                await self.deps.log(f'LIO recovery watchdog tick error: {error!r}')
            await self.deps.sleep(POLL_S)

    async def _tick(self):
        d = self.deps
        if self._busy:
            return
        # 2026-12-19：建图受理瞬间就置 STARTING，这里同步挡住看门狗；
        # getattr 兜底是为了兼容只注入旧依赖的调用方/测试。
        if getattr(d, 'is_transitioning', lambda: False)():
            return
        if getattr(d, 'command_locked', lambda: False)():
            return
        if d.is_mapping():
            return
        if d.job_state() != 'running':
            return
        if self._last_recovery is not None and \
                d.now() - self._last_recovery < RECOVERY_COOLDOWN_S:
            return

        odom = d.node.get_latest('odom', max_age=None)
        if odom is None:
            return  # 还没收到过 /odom，不据此判定崩溃（可能 lio 尚未启动）
        age = odom[1]
        if age <= ODOM_STALL_S:
            return

        # 崩溃前最后的全局位姿（不设 max_age：LIO 停流后 global_pose 也停发，
        # 但缓存里那一条有效的位姿正是我们要回去的位置）。
        pose = d.node.get_latest('global_pose', max_age=None)
        await self.recover(pose[0] if pose else None, age)

    async def recover(self, last_pose, stall_age: float) -> bool:
        """执行恢复流程。返回是否成功复工。任一步失败都把作业留在「停车+停磨盘」安全态。"""
        d = self.deps
        self._busy = True
        self._last_recovery = d.now()
        self._recovery_count += 1
        attempt = self._recovery_count
        try:
            await d.log(f'[LIO recovery #{attempt}] /odom stalled {stall_age:.1f}s '
                        'while job running -> stop grinder/car first')
            # 1) 先停磨盘（同步、立刻），再停車。顺序是安全关键：磨盘不停，原地空转伤人/损盘。
            await d.stop_grinder()
            ok, msg = await d.pause_coverage()
            await d.log(f'[LIO recovery #{attempt}] coverage/pause: {ok} {msg}')

            # 2) 只重启 lio（FAST-LIO + lio_bridge），loc/nav 保留。
            ok, msg = await d.restart_lio()
            await d.log(f'[LIO recovery #{attempt}] restart lio: {ok} {msg}')
            if not ok:
                await d.log(f'[LIO recovery #{attempt}] lio restart failed; job left paused, grinder off')
                return False

            # 3) 等 FAST-LIO 恢复发布 /odom。
            if not await self._wait_odom():
                await d.log(f'[LIO recovery #{attempt}] /odom did not recover in {WAIT_ODOM_S}s; '
                            'job left paused, grinder off')
                return False

            # 4) 用崩溃前最后的位姿重新全局定位（不是从零盲搜，避免认错位置）。
            if last_pose is not None:
                x = last_pose.pose.position.x
                y = last_pose.pose.position.y
                q = last_pose.pose.orientation
                yaw = _yaw_of(q.x, q.y, q.z, q.w)
                await d.log(f'[LIO recovery #{attempt}] re-localize at last pose '
                            f'x={x:.2f} y={y:.2f} yaw={yaw:.2f}')
                d.node.publish_initial_pose(x, y, yaw)
            else:
                await d.log(f'[LIO recovery #{attempt}] no cached global_pose; '
                            'relocalization will global-search')

            localized, info = await d.wait_localized(WAIT_LOCALIZE_S)
            if not localized:
                await d.log(f'[LIO recovery #{attempt}] re-localization failed ({info}); '
                            'job left paused, grinder off')
                return False

            # 5) 定位恢复后才重启磨盘并续作。start_job 会重新走「启磨盘+预热+coverage/start」，
            #    coverage/start 在 PAUSED 态直接 resume，从断点继续行走。
            resumed = await d.resume_job()
            await d.log(f'[LIO recovery #{attempt}] localized; resume job: {resumed}')
            return bool(resumed)
        finally:
            self._busy = False

    async def _wait_odom(self) -> bool:
        d = self.deps
        deadline = d.now() + WAIT_ODOM_S
        while d.now() < deadline:
            entry = d.node.get_latest('odom', max_age=2.0)
            if entry is not None:
                return True
            await d.sleep(POLL_S)
        return False


def _yaw_of(x: float, y: float, z: float, w: float) -> float:
    """从四元数取 yaw（与 relocalization 的 yaw 约定一致）。"""
    import math
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
