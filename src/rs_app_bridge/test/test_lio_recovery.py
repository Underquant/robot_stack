"""回归：FAST-LIO 崩溃自动恢复看门狗（2026-12-18）。

覆盖：
  - 只在「作业运行中 + /odom 停流超时 + 非建图 + 非冷却」才触发；
  - 恢复顺序安全关键：先停磨盘 → 停车 → 重启 lio → 等 odom → 原位置重定位
    → 等 TRACKING+ready → 才重启磨盘续作；
  - 任一环节失败（重启失败 / odom 不恢复 / 重定位失败）都把作业留在安全态，
    不重启磨盘；
  - 用崩溃前最后的 global_pose 作为 /initialpose 初值（不是从零盲搜）。

用注入桩替代 ROS/进程/时间，无需 rclpy。"""
import asyncio
import sys
import types

import pytest

pytest.importorskip('fastapi')


def _pose(x=1.5, y=16.9, yaw=3.14159):
    """最小 PoseStamped 桩：只需 position/orientation 的字段。"""
    q = types.SimpleNamespace(x=0.0, y=0.0, z=__import__('math').sin(yaw / 2), w=__import__('math').cos(yaw / 2))
    return types.SimpleNamespace(pose=types.SimpleNamespace(
        position=types.SimpleNamespace(x=x, y=y), orientation=q))


class FakeNode:
    def __init__(self, odom=None, odom_age=99.0, pose=None):
        self._entries = {}
        if odom is not None:
            self._entries['odom'] = (odom, odom_age)
        if pose is not None:
            self._entries['global_pose'] = (pose, 0.0)
        self.initial_poses = []

    def get_latest(self, key, max_age=None):
        entry = self._entries.get(key)
        if entry is None:
            return None
        if max_age is not None and entry[1] > max_age:
            return None
        return entry

    def publish_initial_pose(self, x, y, yaw):
        self.initial_poses.append((x, y, yaw))


def _deps(node, *, job='running', mapping=False, localized=(True, {}), restart=(True, 'ok'),
          odom_recovers=True, resume=True):
    """构造看门狗依赖桩并记录动作顺序。"""
    actions = []
    clock = {'t': 1000.0}

    async def log(msg):
        actions.append(('log', msg))

    async def stop_grinder():
        actions.append(('stop_grinder',))

    async def pause_coverage():
        actions.append(('pause_coverage',))
        return True, 'paused'

    async def restart_lio():
        actions.append(('restart_lio',))
        return restart

    async def wait_localized(timeout):
        actions.append(('wait_localized', timeout))
        return localized

    async def resume_job():
        actions.append(('resume_job',))
        return resume

    async def sleep(sec):
        actions.append(('sleep', sec))
        clock['t'] += sec  # 推进假时钟，_wait_odom 的 deadline 才会到期
        if odom_recovers and ('restart_lio',) in actions:
            # restart 之后把 /odom 缓存刷新成新鲜帧，_wait_odom 能立刻返回
            node._entries['odom'] = (object(), 0.0)

    return {
        'node': node,
        'is_mapping': lambda: mapping,
        'job_state': lambda: job,
        'stop_grinder': stop_grinder,
        'pause_coverage': pause_coverage,
        'restart_lio': restart_lio,
        'wait_localized': wait_localized,
        'resume_job': resume_job,
        'sleep': sleep,
        'now': lambda: clock['t'],
        'log': log,
    }, actions


def _run(coro):
    return asyncio.run(coro)


def _load_recovery():
    sys.modules.pop('rs_app_bridge.lio_recovery', None)
    import rs_app_bridge.lio_recovery as lr
    return lr


@pytest.fixture()
def lr(monkeypatch):
    mod = _load_recovery()
    monkeypatch.setattr(mod, 'RECOVERY_COOLDOWN_S', 0.0)  # 测试里不设冷却
    monkeypatch.setattr(mod, 'WAIT_ODOM_S', 1.0)          # odom 不恢复时快速到期
    monkeypatch.setattr(mod, 'POLL_S', 0.25)
    return mod


def test_tick_ignores_when_job_not_running(lr):
    node = FakeNode(odom=object(), odom_age=99.0)
    d, actions = _deps(node, job='paused')
    _run(lr.LioRecovery(d)._tick())
    assert actions == []


def test_tick_ignores_when_mapping(lr):
    node = FakeNode(odom=object(), odom_age=99.0)
    d, actions = _deps(node, mapping=True)
    _run(lr.LioRecovery(d)._tick())
    assert actions == []


def test_tick_ignores_during_mapping_transition(lr):
    """建图受理瞬间就置 STARTING，看门狗不得在切栈窗口重启 lio。"""
    node = FakeNode(odom=object(), odom_age=99.0)
    d, actions = _deps(node)
    d['is_transitioning'] = lambda: True
    _run(lr.LioRecovery(d)._tick())
    assert actions == []


def test_tick_ignores_when_command_locked(lr):
    """进程管理命令持锁期间，看门狗必须让路。"""
    node = FakeNode(odom=object(), odom_age=99.0)
    d, actions = _deps(node)
    d['command_locked'] = lambda: True
    _run(lr.LioRecovery(d)._tick())
    assert actions == []


def test_app_wiring_restart_lio_converts_returncode(monkeypatch):
    """真实装配里 robot.sh 返回码 0 必须转成 ok=True（不是 falsy 的 0）。"""
    from rs_app_bridge import app as app_mod
    from rs_app_bridge.routes import mapping, system
    from rs_app_bridge.ros_bridge import ros_bridge

    calls = []

    def fake_run(args, timeout=240, *a, **kw):
        calls.append((args, timeout))
        return 0, 'ok'

    monkeypatch.setattr(system, '_run', fake_run)
    monkeypatch.setattr(ros_bridge, '_node', types.SimpleNamespace(
        get_latest=lambda *_a, **_kw: None,
        call_trigger=lambda *_a, **_kw: (True, 'ok')))
    monkeypatch.setattr(mapping, 'is_mapping', lambda: False)
    monkeypatch.setattr(mapping, 'is_transitioning', lambda: False)

    async def build_and_restart():
        deps = app_mod._build_lio_recovery().deps
        return await deps.restart_lio()

    ok, msg = _run(build_and_restart())
    assert ok is True and msg == 'ok'
    assert calls == [(['restart', 'lio'], 240)]


def test_tick_ignores_when_odom_fresh(lr):
    node = FakeNode(odom=object(), odom_age=0.1)
    d, actions = _deps(node)
    _run(lr.LioRecovery(d)._tick())
    assert actions == []


def test_tick_ignores_when_no_odom_ever(lr):
    node = FakeNode()  # 从未收到 /odom
    d, actions = _deps(node)
    _run(lr.LioRecovery(d)._tick())
    assert actions == []


def test_tick_ignores_during_cooldown(lr):
    node = FakeNode(odom=object(), odom_age=99.0)
    d, actions = _deps(node)
    watchdog = lr.LioRecovery(d)
    watchdog._last_recovery = d['now']()  # 刚恢复过
    lr.RECOVERY_COOLDOWN_S = 100.0
    try:
        _run(watchdog._tick())
        assert actions == []
    finally:
        lr.RECOVERY_COOLDOWN_S = 0.0


def test_full_recovery_order_and_last_pose_hint(lr):
    pose = _pose(1.5, 16.9, 3.14159)
    node = FakeNode(odom=object(), odom_age=10.0, pose=pose)
    d, actions = _deps(node)
    _run(lr.LioRecovery(d)._tick())

    kinds = [a[0] for a in actions]
    # 安全关键的顺序：停磨盘 → 停车 → 重启 lio → (等 odom) → 重定位 → 复工。
    assert kinds.index('stop_grinder') < kinds.index('pause_coverage') < kinds.index('restart_lio')
    assert kinds.index('restart_lio') < kinds.index('wait_localized') < kinds.index('resume_job')
    # 重启 lio 之后才重定位。
    assert node.initial_poses  # 发了 /initialpose
    x, y, yaw = node.initial_poses[0]
    assert (x, y) == (1.5, 16.9)
    assert abs(abs(yaw) - 3.14159) < 1e-3  # -180/180 都接受
    assert kinds.count('resume_job') == 1


def test_restart_failure_leaves_job_paused_grinder_off(lr):
    node = FakeNode(odom=object(), odom_age=10.0, pose=_pose())
    d, actions = _deps(node, restart=(False, 'robot.sh failed'))
    ok = _run(lr.LioRecovery(d).recover(_pose(), 10.0))
    assert ok is False
    kinds = [a[0] for a in actions]
    assert 'stop_grinder' in kinds and 'pause_coverage' in kinds
    assert 'resume_job' not in kinds  # 磨盘不重启


def test_relocalization_failure_does_not_resume(lr):
    node = FakeNode(odom=object(), odom_age=10.0, pose=_pose())
    d, actions = _deps(node, localized=(False, 'state=LOST'))
    ok = _run(lr.LioRecovery(d).recover(_pose(), 10.0))
    assert ok is False
    assert 'resume_job' not in [a[0] for a in actions]


def test_odom_not_recovering_does_not_resume(lr):
    node = FakeNode(odom=object(), odom_age=10.0, pose=_pose())
    d, actions = _deps(node, odom_recovers=False)
    ok = _run(lr.LioRecovery(d).recover(_pose(), 10.0))
    assert ok is False
    kinds = [a[0] for a in actions]
    assert 'restart_lio' in kinds
    assert 'resume_job' not in kinds
    assert 'wait_localized' not in kinds
