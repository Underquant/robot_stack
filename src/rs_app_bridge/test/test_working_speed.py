"""回归：App /working/params 下发作业速度（api-usage.md §11.8 / §13.4）。

2026-12-13 起 speed_manager 的 slow/normal/fast 档位取消，速度以 App 为准：
  - POST /working/params 只处理携带字段，发布 /work_speed、/work_turn_speed；
  - 非法值拒绝且不发布；
  - WS ws_status 的 grinder.work_speed/turn_speed 回显已生效值，不再写死 0.0。

用假节点替换 rclpy 依赖，可在无 ROS 环境下运行。
"""
import importlib
import sys
import types

import pytest

pytest.importorskip('fastapi')
from fastapi import FastAPI  # noqa: E402
from fastapi.testclient import TestClient  # noqa: E402


@pytest.fixture()
def working_fixture(monkeypatch):
    sent = {'v': [], 'w': [], 'width': []}
    node = types.SimpleNamespace(
        get_latest=lambda *_args, **_kwargs: None,
        nav_status=lambda: {},
        mapping_online=lambda: False,
        full_path_points=lambda: [],
        selected_region=lambda: [],
        publish_work_speed=lambda v: sent['v'].append(v),
        publish_work_turn_speed=lambda w: sent['w'].append(w),
        publish_working_width=lambda width: sent['width'].append(width),
        applied_variant=lambda: {'variant': 3, 'edge_sweep': True, 'available': True},
        set_path_variant=lambda v, es=None: sent.setdefault('variant', []).append((v, es)) or (True, 'ok', {'variant': v, 'edge_sweep': es}),
        force_work_speed=lambda v=None, w=None: sent.setdefault('force', []).append((v, w)) or (sent.get('force_ok', True), 'ok'),
    )
    monkeypatch.setitem(sys.modules, 'rs_app_bridge.ros_bridge',
                        types.SimpleNamespace(ros_bridge=types.SimpleNamespace(node=node)))

    import rs_app_bridge.routes as routes_pkg
    sys.modules.pop('rs_app_bridge.routes.working', None)
    monkeypatch.delattr(routes_pkg, 'working', raising=False)
    working = importlib.import_module('rs_app_bridge.routes.working')
    monkeypatch.setattr(working, '_WORKING_STATE',
                        {'working_width': 0.5, 'robot_width': 2.5, 'work_speed': 0.03, 'turn_speed': 0.1})

    # ws 状态帧依赖的桩：chassis / mapping 用假模块，避免把 rclpy/PIL 拖进来
    chassis_mod = types.ModuleType('rs_app_bridge.routes.chassis')
    chassis_mod._SPEED_LIMIT_LINEAR = 0.6
    chassis_mod._SPEED_LIMIT_ANGULAR = 0.6
    chassis_mod.arm_manual_velocity = lambda *a, **k: None
    chassis_mod.clear_manual_velocity = lambda: None
    chassis_mod.get_aux_state = lambda: {'grind_lift': False, 'water': False, 'light': False, 'fan': False}
    chassis_mod.get_vfd_state = lambda: {'cmd': 'stop', 'target_rpm': 0}
    monkeypatch.setitem(sys.modules, 'rs_app_bridge.routes.chassis', chassis_mod)
    mapping_mod = types.ModuleType('rs_app_bridge.routes.mapping')
    mapping_mod.is_mapping = lambda: False
    monkeypatch.setitem(sys.modules, 'rs_app_bridge.routes.mapping', mapping_mod)

    sys.modules.pop('rs_app_bridge.routes.ws', None)
    monkeypatch.delattr(routes_pkg, 'ws', raising=False)
    ws = importlib.import_module('rs_app_bridge.routes.ws')

    app = FastAPI()
    app.include_router(working.router)
    return TestClient(app), sent, working, ws


def test_working_params_publishes_speed_and_echoes(working_fixture):
    c, sent, working, ws = working_fixture
    r = c.post('/api/v1/working/params', json={'work_speed': 0.03, 'turn_speed': 0.1})
    assert r.json()['status'] == 'success'
    assert sent['force'] == [(0.03, 0.1)]  # 强制下发并确认
    assert sent['v'] == [] and sent['w'] == []  # 话题由 force 内部补发，API 不再单独发
    # 部分更新：只发 work_speed 不应重复下发 turn_speed
    r = c.post('/api/v1/working/params', json={'work_speed': 0.05})
    assert r.json()['status'] == 'success'
    assert sent['force'] == [(0.03, 0.1), (0.05, None)]
    assert sent['v'] == [] and sent['w'] == []
    status = ws._build_status()
    assert status['grinder']['work_speed'] == 0.05
    assert status['grinder']['turn_speed'] == 0.1
    assert working.get_working_state()['work_speed'] == 0.05


def test_working_params_rejects_invalid_without_publishing(working_fixture):
    c, sent, working, ws = working_fixture
    for bad in ({'work_speed': 0}, {'work_speed': 9}, {'turn_speed': -1}, {'work_speed': 'x'}):
        r = c.post('/api/v1/working/params', json=bad)
        assert r.json()['status'] == 'error', bad
    assert sent.get('force', []) == [] and sent['v'] == [] and sent['w'] == []
    assert ws._build_status()['grinder']['work_speed'] == 0.03


def test_working_params_force_failure_reports_error(working_fixture):
    """强制下发失败时不能返回成功，也不能把值记进状态/WS 回显。"""
    c, sent, working, ws = working_fixture
    sent['force_ok'] = False  # 让 force_work_speed 桩返回失败
    r = c.post('/api/v1/working/params', json={'work_speed': 0.08})
    assert r.json()['status'] == 'error'
    assert '强制下发' in r.json()['message']
    assert working.get_working_state()['work_speed'] == 0.03
    assert ws._build_status()['grinder']['work_speed'] == 0.03


def test_working_params_publishes_width(working_fixture):
    """App working_width 必须发布到 /working_width（2026-12-15：此前只记状态不发话题，
    规划一直用 yaml 默认 1.55，App 设的 0.50 无效）。部分更新：只带宽度时不碰速度。
    """
    c, sent, working, ws = working_fixture
    r = c.post('/api/v1/working/params', json={'working_width': 0.5})
    assert r.json()['status'] == 'success'
    assert sent['width'] == [0.5]
    assert sent['v'] == [] and sent['w'] == [] and sent.get('force', []) == []
    assert working.get_working_state()['working_width'] == 0.5

    # 非法宽度拒绝且不发布
    r = c.post('/api/v1/working/params', json={'working_width': 99})
    assert r.json()['status'] == 'error'
    assert sent['width'] == [0.5]


def test_working_params_accepts_edge_sweep(working_fixture):
    """部分 App 版本把贴边开关放在作业参数里，必须和 /path/set-variant 一样生效。"""
    c, sent, working, ws = working_fixture
    r = c.post('/api/v1/working/params', json={'edge_sweep': False})
    assert r.json()['status'] == 'success'
    # 保留当前生效方案(3)，只改贴边开关；不能把方案悄悄重置成 0
    assert sent['variant'] == [(3, False)]
    assert working.get_working_state()['edge_sweep'] is False

