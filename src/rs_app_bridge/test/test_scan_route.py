"""回归：GET /slam/scan —— App 点云对齐设初始位姿的按需取点接口。

要点：
  - 结果符合契约 {available, points:[[x,y],...], frame, count}；
  - App 不请求时 relocalization 侧不发布/不采样（本测试用假节点记录调用次数，
    证明接口只在被 GET 时才去取点，没有任何后台定时器/发布者）；
  - 定位未就绪（service 不可用 / 失败）时静默返回 available=false，不抛 5xx；
  - max_points<=0 时回退默认 1000，非法大值由 C++ 侧 clamp。
"""
import types

import pytest

pytest.importorskip('fastapi')
from fastapi import FastAPI  # noqa: E402
from fastapi.testclient import TestClient  # noqa: E402

from rs_app_bridge.response import ok_result  # noqa: E402


@pytest.fixture()
def client(monkeypatch):
    from rs_app_bridge.routes import localization
    from rs_app_bridge.ros_bridge import ros_bridge

    calls = []

    def fake_get_scan_points(max_points=1000):
        calls.append(max_points)
        pts = [[float(i), float(i) + 0.5] for i in range(min(max_points, 4))]
        return {'available': True, 'points': pts, 'frame': 'base_footprint', 'count': len(pts)}

    node = types.SimpleNamespace(get_scan_points=fake_get_scan_points)
    monkeypatch.setattr(ros_bridge, '_node', node)
    monkeypatch.setattr(localization, 'ros_bridge', ros_bridge)

    app = FastAPI()
    app.include_router(localization.router)
    return TestClient(app), calls


def test_scan_returns_contract_and_is_on_demand(client):
    api, calls = client
    # 建 app/未请求前没有任何取点调用——证明「不请求不发布」
    assert calls == []

    r = api.get('/api/v1/slam/scan', params={'max_points': 4})
    assert r.status_code == 200
    data = r.json()['data']
    assert data['available'] is True
    assert data['points'] == [[0.0, 0.5], [1.0, 1.5], [2.0, 2.5], [3.0, 3.5]]
    assert data['frame'] == 'base_footprint'
    assert data['count'] == 4
    assert calls == [4]  # 只有这一次 GET 才取点


def test_scan_default_max_points(client):
    api, calls = client
    r = api.get('/api/v1/slam/scan')
    assert r.status_code == 200
    assert calls == [1000]


def test_scan_unavailable_is_silent(monkeypatch):
    from rs_app_bridge.routes import localization
    from rs_app_bridge.ros_bridge import ros_bridge

    node = types.SimpleNamespace(
        get_scan_points=lambda *_a, **_k: {'available': False, 'reason': 'service not available'})
    monkeypatch.setattr(ros_bridge, '_node', node)
    monkeypatch.setattr(localization, 'ros_bridge', ros_bridge)

    app = FastAPI()
    app.include_router(localization.router)
    r = TestClient(app).get('/api/v1/slam/scan')
    assert r.status_code == 200
    body = r.json()
    assert body['status'] == 'success'  # 静默失败：业务成功、available=false
    assert body['data']['available'] is False
    assert body['data']['points'] == []
    assert body['data']['reason']
