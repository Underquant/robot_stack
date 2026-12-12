"""回归测试：作业规划路径 / 作业选区从 ROS 桥接真实回推到 WS 状态帧。

覆盖两个原 bug：
  ② coverage_node 的 /coverage/path 没被订阅、WS grinder.full_path_pts 硬编码 []
  ③ /region/selected 提交的选区没被记住、WS grinder.region_polygon 硬编码 []
     （App 每 0.5s 收到空帧就把本地刚画的选区抹掉）

用假节点替换 rclpy 依赖，可在无 ROS 环境下运行。
"""
import importlib
import sys
import types

import pytest

pytest.importorskip('fastapi')
from fastapi import FastAPI  # noqa: E402
from fastapi.testclient import TestClient  # noqa: E402

from rs_app_bridge.msg_convert import path_to_points  # noqa: E402


def _path(coords):
    """造一个只有 pose.position 的 nav_msgs/Path 替身。"""
    poses = []
    for x, y in coords:
        pos = types.SimpleNamespace(x=x, y=y)
        poses.append(types.SimpleNamespace(pose=types.SimpleNamespace(position=pos)))
    return types.SimpleNamespace(poses=poses)


def test_path_to_points_basic():
    assert path_to_points(_path([[1, 2], [3, 4]])) == [[1.0, 2.0], [3.0, 4.0]]


def test_path_to_points_empty_path_is_empty_list():
    # coverage_node 清区/IDLE 时发 header-only 的空 Path
    assert path_to_points(_path([])) == []
    assert path_to_points(None) == []


def test_path_to_points_caps_and_keeps_ends():
    coords = [[i, i] for i in range(10)]
    pts = path_to_points(_path(coords), max_points=3)
    assert len(pts) == 3
    assert pts[0] == [0.0, 0.0] and pts[-1] == [9.0, 9.0]


def test_path_to_points_skips_nonfinite():
    pts = path_to_points(_path([[1, 2], [float('nan'), 3], [4, 5]]))
    assert pts == [[1.0, 2.0], [4.0, 5.0]]


@pytest.fixture()
def ws_fixture(monkeypatch):
    node = types.SimpleNamespace(
        get_latest=lambda key, max_age=None: None,
        nav_status=lambda: {},
        mapping_online=lambda: False,
        full_path_points=lambda: [[1.0, 2.0], [3.0, 4.0]],
        selected_region=lambda: [[5.0, 6.0], [7.0, 8.0], [9.0, 10.0]],
    )
    monkeypatch.setitem(sys.modules, 'rs_app_bridge.ros_bridge',
                        types.SimpleNamespace(ros_bridge=types.SimpleNamespace(node=node)))

    # 只 stub ws 依赖的两个路由模块，避免把 PIL / geometry_msgs 拖进来
    mapping_mod = types.ModuleType('rs_app_bridge.routes.mapping')
    mapping_mod.is_mapping = lambda: False
    monkeypatch.setitem(sys.modules, 'rs_app_bridge.routes.mapping', mapping_mod)
    chassis_mod = types.ModuleType('rs_app_bridge.routes.chassis')
    chassis_mod._SPEED_LIMIT_LINEAR = 0.6
    chassis_mod._SPEED_LIMIT_ANGULAR = 0.6
    chassis_mod.arm_manual_velocity = lambda *a, **k: None
    chassis_mod.clear_manual_velocity = lambda: None
    # ws 状态帧新增了 aux / vfd 回显，桩模块也要提供对应取值函数
    chassis_mod.get_aux_state = lambda: {
        'grind_lift': False, 'water': False, 'light': False, 'fan': False}
    chassis_mod.get_vfd_state = lambda: {'cmd': 'stop', 'target_rpm': 0}
    monkeypatch.setitem(sys.modules, 'rs_app_bridge.routes.chassis', chassis_mod)

    import rs_app_bridge.routes as routes_pkg
    sys.modules.pop('rs_app_bridge.routes.ws', None)
    monkeypatch.delattr(routes_pkg, 'ws', raising=False)
    ws = importlib.import_module('rs_app_bridge.routes.ws')
    return ws, node


def test_ws_status_pushes_real_path_and_region(ws_fixture):
    ws, _node = ws_fixture
    grinder = ws._build_status()['grinder']
    assert grinder['full_path_pts'] == [[1.0, 2.0], [3.0, 4.0]]
    assert grinder['region_polygon'] == [[5.0, 6.0], [7.0, 8.0], [9.0, 10.0]]


def test_ws_status_falls_back_to_empty_when_no_plan(ws_fixture):
    ws, node = ws_fixture
    node.full_path_points = lambda: []
    node.selected_region = lambda: []
    grinder = ws._build_status()['grinder']
    assert grinder['full_path_pts'] == []
    assert grinder['region_polygon'] == []


@pytest.fixture()
def region_fixture(monkeypatch):
    calls = {'set': [], 'clear': 0}

    def _set(points):
        calls['set'].append(points)

    def _clear():
        calls['clear'] += 1

    node = types.SimpleNamespace(
        localization_readiness=lambda: (True, 'ready'),
        publish_selected_region=lambda points: (True, 'accepted'),
        call_trigger=lambda name: (True, 'ok'),
        set_selected_region=_set,
        clear_selected_region=_clear,
    )
    monkeypatch.setitem(sys.modules, 'rs_app_bridge.ros_bridge',
                        types.SimpleNamespace(ros_bridge=types.SimpleNamespace(node=node)))

    import rs_app_bridge.routes as routes_pkg
    sys.modules.pop('rs_app_bridge.routes.region', None)
    monkeypatch.delattr(routes_pkg, 'region', raising=False)
    region = importlib.import_module('rs_app_bridge.routes.region')
    app = FastAPI()
    app.include_router(region.router)
    with TestClient(app) as client:
        yield client, calls


def test_set_region_remembers_polygon(region_fixture):
    client, calls = region_fixture
    pts = [[0, 0], [1, 0], [1, 1], [0, 1]]
    r = client.post('/api/v1/region/selected', json={'points': pts, 'frame_id': 'map'})
    assert r.status_code == 200 and r.json()['status'] == 'success'
    assert calls['set'] == [[[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]]]


def test_clear_region_forgets_polygon(region_fixture):
    client, calls = region_fixture
    r = client.delete('/api/v1/region/selected')
    assert r.status_code == 200 and r.json()['status'] == 'success'
    assert calls['clear'] == 1
