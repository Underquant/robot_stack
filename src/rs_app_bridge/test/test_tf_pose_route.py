"""回归：GET /slam/tf_pose —— 返回机器人当前位姿 map→base（来自 /global_pose）。

要点：
  - 有 global_pose 缓存且新鲜 -> available=true，x/y/yaw 来自机器人当前位姿；
  - 缓存缺失/过期（max_age=1s）-> available=false（App 静默失败）；
  - 机器人一动位姿就变，必须读最新缓存，不能是 1Hz 的 map→odom 静态变换。
"""
import asyncio
import math
import types

import pytest

pytest.importorskip('fastapi')

from rs_app_bridge.routes import status  # noqa: E402


def _pose(x, y, yaw_quat_z, yaw_quat_w, frame='map'):
    return types.SimpleNamespace(
        header=types.SimpleNamespace(frame_id=frame),
        pose=types.SimpleNamespace(
            position=types.SimpleNamespace(x=x, y=y),
            orientation=types.SimpleNamespace(
                x=0.0, y=0.0, z=yaw_quat_z, w=yaw_quat_w)))


def _run(monkeypatch, get_latest):
    node = types.SimpleNamespace(get_latest=get_latest)
    monkeypatch.setattr(status, 'ros_bridge', types.SimpleNamespace(node=node))
    return asyncio.run(status.tf_pose())


def test_tf_pose_returns_current_map_to_base_pose(monkeypatch):
    # yaw=+0.5 rad -> quat(z=sin(.25), w=cos(.25))
    msg = _pose(1.23, 4.56, math.sin(0.25), math.cos(0.25))
    reads = []

    def get_latest(key, max_age=None):
        reads.append((key, max_age))
        return (msg, 0.2) if key == 'global_pose' else None

    resp = _run(monkeypatch, get_latest)
    assert resp['status'] == 'success'
    data = resp['data']
    assert data['available'] is True
    assert data['frame_id'] == 'map'
    assert data['x'] == pytest.approx(1.23)
    assert data['y'] == pytest.approx(4.56)
    assert data['yaw'] == pytest.approx(0.5, abs=1e-6)
    assert data['age_sec'] == 0.2
    # 只读 global_pose（map→base 当前位姿），1s 时效；不再读 localization/map_odom
    assert reads == [('global_pose', 1.0)]


def test_tf_pose_unavailable_when_no_cache(monkeypatch):
    resp = _run(monkeypatch, lambda key, max_age=None: None)
    assert resp['status'] == 'success'          # 静默失败，不抛 5xx
    assert resp['data']['available'] is False
    assert resp['data']['x'] == 0.0


def test_tf_pose_unavailable_when_stale(monkeypatch):
    # 缓存超过 1s 时效 -> get_latest 返回 None -> unavailable
    def get_latest(key, max_age=None):
        assert key == 'global_pose'
        assert max_age == 1.0
        return None

    resp = _run(monkeypatch, get_latest)
    assert resp['data']['available'] is False
