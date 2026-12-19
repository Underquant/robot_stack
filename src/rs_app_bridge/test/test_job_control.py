"""回归：作业启停的磨盘联动编排（2026-12-14 需求）。

覆盖：
  - 开始作业：自动读设定磨盘转速/直行速度 → 启磨盘 → 延时 → 触发 coverage/start；
  - 延时可实时配置（disc_start_delay），0 = 不延时；
  - 暂停/停止：立刻停磨盘，并作废预热期内挂起的「延时后移动」（竞态安全）；
  - 预热期内再次 start：旧任务作废，不产生两次移动触发；
  - 暂停恢复：重新走启磨盘 + 延时，不复用旧节奏。

用注入桩替代 chassis/working/node，无需 rclpy 即可精确控制时序（monkeypatch _sleep）。
"""
import asyncio
import sys
import types

import pytest

pytest.importorskip('fastapi')


@pytest.fixture()
def jc(monkeypatch):
    """装载 job_control，注入 chassis/working 桩，node 记录所有动作。"""
    actions = []

    chassis_mod = types.ModuleType('rs_app_bridge.routes.chassis')
    vfd = {'cmd': 'stop', 'target_rpm': 0}

    def get_vfd_state():
        return dict(vfd)

    def set_vfd_cmd(cmd):
        vfd['cmd'] = cmd
        actions.append(('vfd_cmd', cmd))

    chassis_mod.get_vfd_state = get_vfd_state
    chassis_mod.set_vfd_cmd = set_vfd_cmd
    monkeypatch.setitem(sys.modules, 'rs_app_bridge.routes.chassis', chassis_mod)

    working_mod = types.ModuleType('rs_app_bridge.routes.working')
    state = {'work_speed': 0.03, 'turn_speed': 0.10, 'disc_start_delay': 8.0}
    working_mod.get_working_state = lambda: dict(state)
    monkeypatch.setitem(sys.modules, 'rs_app_bridge.routes.working', working_mod)

    # 强制重导入，确保拿到上面注入的桩
    sys.modules.pop('rs_app_bridge.job_control', None)
    import rs_app_bridge.job_control as job_control
    # 立即消费挂起任务的 sleep：记录延时值、不真实等待
    sleeps = []

    async def fast_sleep(delay):
        sleeps.append(delay)
        await asyncio.sleep(0)

    monkeypatch.setattr(job_control, '_sleep', fast_sleep)

    def call_trigger(name):
        actions.append(('trigger', name))
        return True, 'ok'

    node = types.SimpleNamespace(
        publish_disc_speed=lambda rpm: actions.append(('disc_speed', rpm)),
        publish_disc_switch=lambda on: actions.append(('disc_switch', on)),
        force_work_speed=lambda v, w: (actions.append(('force_speed', v, w)) or (True, 'ok')),
        call_trigger=call_trigger,
        # 建图/切图清历史现场会调这两个，桩要备齐免得测试误报错
        clear_job_cache=lambda: actions.append(('clear_cache',)) or ['coverage/path'],
        clear_selected_region=lambda: actions.append(('clear_sel',)),
    )
    return job_control, actions, vfd, state, sleeps, node


def _run(coro):
    return asyncio.run(coro)


async def _settle(job_control):
    """让挂起的延时任务跑完（fast_sleep 只让出一个 tick，必要时多让几次）。"""
    for _ in range(5):
        await asyncio.sleep(0)
        task = job_control._pending_start
        if task is not None:
            try:
                await asyncio.wait_for(task, timeout=0.2)
            except asyncio.CancelledError:
                pass
        else:
            break


def test_start_reads_settings_and_starts_disc_then_moves(jc):
    job_control, actions, vfd, state, sleeps, node = jc
    vfd['target_rpm'] = 1200
    state.update(work_speed=0.05, turn_speed=0.12, disc_start_delay=5.0)

    async def scenario():
        ok, msg, data = await job_control.start_job(node)
        # 此时磨盘已启、移动还没触发（延时任务挂起）
        mid = list(actions)
        await _settle(job_control)
        return ok, data, mid, list(actions)

    ok, data, mid, final = _run(scenario())
    assert ok is True
    # 立即阶段：读设定转速 → 写转速 → 开磨盘 → 重下发速度
    assert ('disc_speed', 1200) in mid
    assert ('disc_switch', True) in mid
    assert ('vfd_cmd', 'fwd') in mid
    assert ('force_speed', 0.05, 0.12) in mid
    assert ('trigger', 'coverage/start') not in mid  # 移动必须等延时
    # 延时结束后才触发移动
    assert ('trigger', 'coverage/start') in final
    assert sleeps == [5.0]
    assert data['disc_rpm'] == 1200 and data['work_speed'] == 0.05
    assert data['preheat_delay_s'] == 5.0


def test_delay_zero_moves_immediately(jc):
    job_control, actions, vfd, state, sleeps, node = jc
    state['disc_start_delay'] = 0.0

    async def scenario():
        ok, msg, data = await job_control.start_job(node)
        await _settle(job_control)
        return msg, list(actions)

    msg, final = _run(scenario())
    assert '立即' in msg
    assert sleeps == []  # 0 延时不 sleep
    assert ('trigger', 'coverage/start') in final
    assert ('disc_switch', True) in final


def test_stop_during_preheat_stops_disc_and_cancels_move(jc):
    job_control, actions, vfd, state, sleeps, node = jc
    state['disc_start_delay'] = 5.0

    async def scenario():
        await job_control.start_job(node)
        # 延时任务已挂起但还没唤醒；此时 user 点停止
        ok, msg = await job_control.stop_job(node)
        before = list(actions)
        await _settle(job_control)
        return ok, before, list(actions)

    ok, before, final = _run(scenario())
    assert ok is True
    assert ('disc_switch', False) in before       # 立刻停磨盘
    assert vfd['cmd'] == 'stop'                   # VFD 状态同步为停止
    assert ('trigger', 'coverage/start') not in final  # 延时移动被拦下


def test_new_start_during_preheat_supersedes_old(jc):
    job_control, actions, vfd, state, sleeps, node = jc
    state['disc_start_delay'] = 5.0

    # 不带 suppress_duplicate（region/start 之外的内部调用）：新一轮作废上一轮。
    async def scenario():
        await job_control.start_job(node)
        await job_control.start_job(node)  # 恢复/重开：作废上一轮
        await _settle(job_control)
        return list(actions)

    final = _run(scenario())
    # 两次 start 各启一次磨盘，但只有最后一轮触发一次移动
    assert final.count(('trigger', 'coverage/start')) == 1
    assert final.count(('disc_switch', True)) == 2


def test_duplicate_start_same_segment_keeps_countdown(jc, monkeypatch):
    """App 连点「开始」：同一段范围的重复点击不重置 8s 预热倒计时。"""
    job_control, actions, vfd, state, sleeps, node = jc
    state['disc_start_delay'] = 8.0
    now = {'t': 100.0}
    monkeypatch.setattr(job_control, '_clock', lambda: now['t'])

    async def scenario():
        await job_control.start_job(node, seg_from=0, seg_to=3, suppress_duplicate=True)
        now['t'] = 102.0     # 已过 2s，剩余 6s
        ok, msg, data = await job_control.start_job(
            node, seg_from=0, seg_to=3, suppress_duplicate=True)
        await _settle(job_control)
        return ok, msg, data, list(sleeps)

    ok, msg, data, got_sleeps = _run(scenario())
    assert ok is True
    assert '剩余 6s' in msg
    assert data['remaining_s'] == 6.0
    assert got_sleeps == [8.0]        # 只 sleep 一次，倒计时没被重置
    assert actions.count(('disc_switch', True)) == 1   # 磨盘没有重复启停


def test_failed_coverage_start_stops_disc(jc):
    """预热结束但 coverage/start 失败：磨盘必须立即停，不能空转（2026-12-18）。"""
    job_control, actions, vfd, state, sleeps, node = jc
    state['disc_start_delay'] = 1.0
    # 让本轮的 coverage/start 返回失败
    def fail_trigger(name):
        actions.append(('trigger', name))
        return False, 'coverage rejected'

    node.call_trigger = fail_trigger

    async def scenario():
        await job_control.start_job(node)
        await _settle(job_control)
        return list(actions)

    final = _run(scenario())
    assert ('trigger', 'coverage/start') in final
    # 启动失败后磨盘被关掉，VFD 同步为停止
    assert ('disc_switch', False) in final
    assert vfd['cmd'] == 'stop'


def test_reported_job_state_covers_preheat_window(jc):
    """预热期对上层报 running（App 暂停按钮只看 job_state），
    预热结束/暂停后覆盖立刻消失，由真实 coverage 状态接管。"""
    job_control, actions, vfd, state, sleeps, node = jc
    state['disc_start_delay'] = 5.0
    assert job_control.reported_job_state() is None

    async def scenario():
        await job_control.start_job(node)
        during = job_control.reported_job_state()
        await _settle(job_control)
        after = job_control.reported_job_state()
        await job_control.start_job(node)
        await job_control.stop_job(node)
        stopped = job_control.reported_job_state()
        return during, after, stopped

    during, after, stopped = _run(scenario())
    assert during == 'running'
    assert after is None
    assert stopped is None


def test_configured_delay_tracks_live_param(jc):
    job_control, actions, vfd, state, sleeps, node = jc
    assert job_control.configured_delay() == 8.0  # 默认 8s（2026-12-18）
    state['disc_start_delay'] = 2.5  # /working/params 实时改
    assert job_control.configured_delay() == 2.5
    state['disc_start_delay'] = -1  # 非法值兜底
    assert job_control.configured_delay() == 8.0
