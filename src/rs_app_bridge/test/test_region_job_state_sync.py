"""回归测试：作业状态同步 App + /region/start|stop|abort 协议对齐（api-usage §11.4~11.6）。

覆盖的现场 bug：/coverage/state 与 /job_state 是 latched 且只在状态跳变时发布，
运行一段时间后 WS 用 5s 时效读成 idle，App 点「结束」提示"当前没有进行中的作业"。
"""
import importlib
import sys
import types

import pytest

pytest.importorskip('fastapi')
from fastapi import FastAPI  # noqa: E402
from fastapi.testclient import TestClient  # noqa: E402


def _msg(data):
    return types.SimpleNamespace(data=data)


def _fake_latest(values):
    """values: key -> (msg, age)；按 get_latest 的 max_age 语义返回 None。"""
    def get_latest(key, max_age=None):
        entry = values.get(key)
        if entry is None:
            return None
        if max_age is not None and entry[1] > max_age:
            return None
        return entry
    return get_latest


@pytest.fixture()
def ws_module(monkeypatch):
    values = {
        'job_state': (_msg('running'), 30.0),      # latched，30s 前跳变后一直没重发
        'coverage/state': (_msg('RUNNING'), 30.0),
        'segment_progress': (_msg('3/8 已完成37%'), 1.0),
    }
    node = types.SimpleNamespace(
        get_latest=_fake_latest(values),
        nav_status=lambda: {},
        mapping_online=lambda: False,
        full_path_points=lambda: [],
        selected_region=lambda: [],
    )
    monkeypatch.setitem(sys.modules, 'rs_app_bridge.ros_bridge',
                        types.SimpleNamespace(ros_bridge=types.SimpleNamespace(node=node)))
    mapping_mod = types.ModuleType('rs_app_bridge.routes.mapping')
    mapping_mod.is_mapping = lambda: False
    monkeypatch.setitem(sys.modules, 'rs_app_bridge.routes.mapping', mapping_mod)
    chassis_mod = types.ModuleType('rs_app_bridge.routes.chassis')
    chassis_mod._SPEED_LIMIT_LINEAR = 0.6
    chassis_mod._SPEED_LIMIT_ANGULAR = 0.6
    chassis_mod.arm_manual_velocity = lambda *a, **k: None
    chassis_mod.clear_manual_velocity = lambda: None
    chassis_mod.get_aux_state = lambda: {}
    chassis_mod.get_vfd_state = lambda: {'cmd': 'stop', 'target_rpm': 0}
    monkeypatch.setitem(sys.modules, 'rs_app_bridge.routes.chassis', chassis_mod)

    import rs_app_bridge.routes as routes_pkg
    sys.modules.pop('rs_app_bridge.routes.ws', None)
    monkeypatch.delattr(routes_pkg, 'ws', raising=False)
    ws = importlib.import_module('rs_app_bridge.routes.ws')
    return ws, values


def test_ws_keeps_running_when_latched_state_is_old(ws_module):
    ws, _values = ws_module
    status = ws._build_status()
    # App AutoFragment.resolveJobUi 只看顶层 job_state；running 时结束按钮才放行
    assert status['job_state'] == 'running'
    assert status['grinder']['job_state'] == 'running'
    assert status['robot_mode'] == 'job'
    assert status['motion_state'] == 'moving'
    assert status['segment_progress'] == '3/8 已完成37%'


def test_ws_exposes_segment_total_even_minutes_after_planning(ws_module):
    """规划完 App 可能几分钟后才打开「开始作业」弹窗：总段数是 latched，
    必须按 max_age=None 读，否则弹窗「总段数」永远显示 '--'。"""
    ws, values = ws_module
    values['segment_total'] = (_msg(7), 180.0)   # 3 分钟前规划时发的
    status = ws._build_status()
    assert status['segment_total'] == 7
    assert status['grinder']['segment_total'] == 7
    values.clear()
    assert ws._build_status()['segment_total'] == 0


def test_ws_drops_stale_full_progress_on_new_run(ws_module):
    ws, values = ws_module
    values['job_state'] = (_msg('running'), 0.1)
    values['segment_progress'] = (_msg('8/8 已完成100%'), 20.0)
    assert ws._build_status()['segment_progress'] == ''
    values['segment_progress'] = (_msg('0/8 已完成0%'), 0.05)
    assert ws._build_status()['segment_progress'] == '0/8 已完成0%'


def test_ws_idle_without_job(ws_module):
    ws, values = ws_module
    values.clear()
    status = ws._build_status()
    assert status['job_state'] == 'idle'
    assert status['robot_mode'] != 'job'
    assert status['motion_state'] == 'stopped'


@pytest.fixture()
def region_client(monkeypatch):
    calls = []
    values = {}

    def call_trigger(name):
        calls.append(('trigger', name))
        return True, 'ok'

    # 路径/选区/方案：latched 快照（模拟规划完成后几分钟再读），供 /region/current 回归
    values['full_path_pts'] = [[0.0, 0.0], [1.0, 0.0], [1.0, 2.0]]
    values['region_polygon'] = [[0.0, 0.0], [2.0, 0.0], [2.0, 3.0], [0.0, 3.0]]
    values['variant_applied'] = '{"variant": 3, "edge_sweep": true}'

    node = types.SimpleNamespace(
        localization_readiness=lambda: (True, 'ready'),
        call_trigger=call_trigger,
        publish_job_seg_range=lambda f, t: calls.append(('seg', f, t)),
        set_selected_region=lambda pts: None,
        clear_selected_region=lambda: calls.append(('clear_sel',)),
        get_latest=_fake_latest(values),
        full_path_points=lambda: values['full_path_pts'],
        selected_region=lambda: values['region_polygon'],
        applied_variant=lambda: {'variant': 3, 'edge_sweep': True},
    )
    monkeypatch.setitem(sys.modules, 'rs_app_bridge.ros_bridge',
                        types.SimpleNamespace(ros_bridge=types.SimpleNamespace(node=node)))

    # 作业启停已下沉到 job_control 编排：region 只负责定位校验、段范围与编排调用。
    # 这里用桩替代，专注验证 region 层职责；编排本身由 test_job_control.py 覆盖。
    jc = types.ModuleType('rs_app_bridge.job_control')

    async def _start_job(_node, seg_from=None, seg_to=-1):
        calls.append(('start_job', seg_from, seg_to))
        return True, '磨盘已启动', {'disc_rpm': 1200, 'work_speed': 0.03, 'delay': 5.0}

    async def _stop_job(_node):
        calls.append(('stop_job',))
        return True, '磨盘已停止'

    jc.start_job = _start_job
    jc.stop_job = _stop_job
    monkeypatch.setitem(sys.modules, 'rs_app_bridge.job_control', jc)
    # `from .. import job_control` 走的是包属性，可能已被别的测试绑定成真实模块，
    # 必须一并替换包属性，桩才生效。
    import rs_app_bridge
    monkeypatch.setattr(rs_app_bridge, 'job_control', jc, raising=False)

    import rs_app_bridge.routes as routes_pkg
    sys.modules.pop('rs_app_bridge.routes.region', None)
    monkeypatch.delattr(routes_pkg, 'region', raising=False)
    region = importlib.import_module('rs_app_bridge.routes.region')
    app = FastAPI()
    app.include_router(region.router)
    with TestClient(app) as client:
        yield client, calls, values


def test_region_start_publishes_segment_range(region_client):
    client, calls, _values = region_client
    r = client.post('/api/v1/region/start',
                    json={'seg_from': 2, 'seg_to': 5, 'timeout': 60})
    assert r.status_code == 200 and r.json()['status'] == 'success'
    # 段范围先落地，再交给 job_control 编排启磨盘→延时→移动
    assert calls[:2] == [('seg', 2, 5), ('start_job', 2, 5)]
    data = r.json()['data']
    assert data['seg_from'] == 2 and data['seg_to'] == 5
    assert data['timeout'] == 60 and data['timeout_applied'] is False
    assert data['disc_rpm'] == 1200  # 编排回带的设定值


def test_region_start_without_body_runs_whole_path(region_client):
    client, calls, _values = region_client
    r = client.post('/api/v1/region/start')
    assert r.status_code == 200 and r.json()['status'] == 'success'
    assert calls == [('start_job', None, -1)]


def test_region_start_rejects_bad_segment_before_publishing(region_client):
    client, calls, _values = region_client
    for body in ({'seg_from': -1}, {'seg_from': 3, 'seg_to': 1}, {'timeout': 0}):
        r = client.post('/api/v1/region/start', json=body)
        assert r.status_code == 200 and r.json()['status'] == 'error'
    assert calls == []


def test_region_stop_is_pause_and_abort_clears_region(region_client):
    client, calls, _values = region_client
    r = client.post('/api/v1/region/stop')
    assert r.json()['status'] == 'success'
    # 先停磨盘（编排），再暂停底层覆盖作业
    assert calls == [('stop_job',), ('trigger', 'coverage/pause')]
    assert r.json()['data']['grinder_stopped'] is True

    calls.clear()
    r = client.post('/api/v1/region/abort')
    assert r.json()['status'] == 'success'
    assert calls == [('stop_job',), ('trigger', 'coverage/stop'),
                     ('trigger', 'coverage/clear_region'), ('clear_sel',)]
    assert r.json()['data']['grinder_stopped'] is True


def test_region_current_keeps_running_when_latched_state_is_old(region_client):
    client, _calls, values = region_client
    values['job_state'] = (_msg('running'), 30.0)
    values['coverage/state'] = (_msg('RUNNING'), 30.0)
    values['segment_progress'] = (_msg('5/8 已完成62%'), 30.0)
    data = client.get('/api/v1/region/current').json()['data']
    assert data['job_state'] == 'running'
    assert data['segment_progress'] == '5/8 已完成62%'


def test_region_current_exposes_full_path_snapshot(region_client):
    """/region/current 必须返回完整路径快照——App「开始作业」弹窗据此判断有无路径。

    现场 bug：此前只返回状态/进度 5 个字段，full_path_pts 缺失 → App 提示
    "当前还没有作业路径，开始后将执行整条路径"，即使 coverage_node 早已规划好。
    """
    client, _calls, values = region_client
    values['job_state'] = (_msg('ready'), 200.0)       # 规划完 3 分钟才打开弹窗
    values['segment_total'] = (_msg(9), 200.0)
    data = client.get('/api/v1/region/current').json()['data']
    assert data['full_path_pts'] == [[0.0, 0.0], [1.0, 0.0], [1.0, 2.0]]
    assert data['region_polygon'] == [[0.0, 0.0], [2.0, 0.0], [2.0, 3.0], [0.0, 3.0]]
    assert data['selected_points_count'] == 4
    assert data['path_variant'] == 3
    assert data['full_path_variant'] == 3
    assert data['edge_sweep'] is True
    assert data['segment_labels'] == []
    assert data['segment_total'] == 9
