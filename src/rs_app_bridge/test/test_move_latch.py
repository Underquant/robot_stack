"""回归测试：HTTP /move 锁存速度并按 20Hz 续发，/stop 或空闲超时后停车。

只装配 chassis 路由，并用假的 ros_bridge 替换 rclpy 依赖，可在无 ROS 环境下运行。
"""
import sys
import time
import types

import pytest

pytest.importorskip('fastapi')
from fastapi import FastAPI  # noqa: E402
from fastapi.testclient import TestClient  # noqa: E402


class TwistStub:
    def __init__(self):
        self.linear = types.SimpleNamespace(x=0.0)
        self.angular = types.SimpleNamespace(z=0.0)


@pytest.fixture()
def fixture(monkeypatch):
    published = []
    pub = types.SimpleNamespace(publish=lambda msg: published.append((msg.linear.x, msg.angular.z)))
    node = types.SimpleNamespace(cmd_vel_manual_pub=pub)
    fake_bridge = types.SimpleNamespace(ros_bridge=types.SimpleNamespace(node=node))
    monkeypatch.setitem(sys.modules, 'rs_app_bridge.ros_bridge', fake_bridge)
    geom_msg = types.ModuleType('geometry_msgs.msg')
    geom_msg.Twist = TwistStub
    geom = types.ModuleType('geometry_msgs')
    geom.msg = geom_msg
    monkeypatch.setitem(sys.modules, 'geometry_msgs', geom)
    monkeypatch.setitem(sys.modules, 'geometry_msgs.msg', geom_msg)
    import importlib
    import rs_app_bridge.routes as routes_pkg

    sys.modules.pop('rs_app_bridge.routes.chassis', None)
    monkeypatch.delattr(routes_pkg, 'chassis', raising=False)
    chassis = importlib.import_module('rs_app_bridge.routes.chassis')

    monkeypatch.setattr(chassis, 'REPUBLISH_HZ', 20.0)
    monkeypatch.setattr(chassis, 'LATCH_IDLE_SEC', 0.2)
    app = FastAPI()
    app.include_router(chassis.router)
    with TestClient(app) as c:
        try:
            yield c, published
        finally:
            c.post('/api/v1/stop')


def test_move_republishes_until_stop(fixture):
    c, published = fixture
    published.clear()
    r = c.post('/api/v1/move', json={'linear_x': 0.3, 'angular_z': 0.0})
    assert r.status_code == 200 and r.json()['status'] == 'success'
    assert published[0] == (0.3, 0.0)
    time.sleep(0.12)
    assert len(published) >= 3                       # 20Hz 续发生效
    assert all(v == (0.3, 0.0) for v in published)

    c.post('/api/v1/stop')
    assert published[-1] == (0.0, 0.0)
    count = len(published)
    time.sleep(0.1)
    assert len(published) == count                   # /stop 后续发真的停了


def test_move_idle_timeout_stops(fixture):
    c, published = fixture
    published.clear()
    c.post('/api/v1/move', json={'linear_x': 0.2, 'angular_z': 0.1})
    time.sleep(0.12)
    assert len(published) >= 3
    time.sleep(0.15)                                 # 超过 0.2s 空闲时限
    assert published[-1] == (0.0, 0.0)
    count = len(published)
    time.sleep(0.1)
    assert len(published) == count                   # 超时后不再续发


def test_zero_move_acts_as_stop(fixture):
    c, published = fixture
    c.post('/api/v1/move', json={'linear_x': 0.3, 'angular_z': 0.0})
    published.clear()
    c.post('/api/v1/move', json={'linear_x': 0.0, 'angular_z': 0.0})
    assert published == [(0.0, 0.0)]
    time.sleep(0.1)
    assert len(published) == 1


def test_speed_passed_through_without_api_limit(fixture):
    """2026-12-14：中间层不再限速/换算，App 下发多少就透传多少；急停由 safety_guard 处理。"""
    c, published = fixture
    published.clear()
    r = c.post('/api/v1/move', json={'linear_x': 1.0, 'angular_z': 0.0})
    assert r.json()['status'] == 'success'
    assert published == [(1.0, 0.0)]
