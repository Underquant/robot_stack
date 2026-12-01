"""无 ROS 环境下的集成测试：登录、地图库、进程管理（用假的 robot.sh）。
ros_bridge 用 monkeypatch 替成空实现，避免需要 rclpy。"""
import os
import stat
import sys
import types

import pytest

pytest.importorskip('fastapi')
pytest.importorskip('PIL')
from fastapi.testclient import TestClient  # noqa: E402
from PIL import Image  # noqa: E402

FAKE_ROBOT = """#!/usr/bin/env bash
STATE=${FAKE_STATE:?}
case "$1" in
  status) echo "模块 状态 日志"; [ -f $STATE ] && while read m; do echo "$m running x"; done < $STATE; exit 0;;
  start) shift; for m in "$@"; do echo $m >> $STATE; done; echo "PCD=$PCD"; exit 0;;
  stop) shift; if [ $# -eq 0 ]; then rm -f $STATE; else for m in "$@"; do sed -i "/^$m$/d" $STATE; done; fi; exit 0;;
esac
"""


@pytest.fixture()
def client(tmp_path, monkeypatch):
    maps = tmp_path / 'maps'
    for n in ('map_a', 'map_b', 'map_20261201_142030_000123', '工厂 一号'):
        d = maps / n
        d.mkdir(parents=True)
        (d / f'{n}.pcd').write_bytes(b'PCD')
        Image.new('L', (8, 8), 254).save(d / f'{n}.pgm')
        (d / f'{n}.yaml').write_text(f'image: {n}.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n')
    sh = tmp_path / 'robot.sh'
    sh.write_text(FAKE_ROBOT)
    sh.chmod(sh.stat().st_mode | stat.S_IEXEC)
    monkeypatch.setenv('RS_MAPS_DIR', str(maps))
    monkeypatch.setenv('RS_ROBOT_SH', str(sh))
    monkeypatch.setenv('FAKE_STATE', str(tmp_path / 'state'))
    monkeypatch.setenv('RS_APP_BRIDGE_DB', str(tmp_path / 'u.db'))
    from rs_app_bridge import auth_store
    auth_store._store = None if hasattr(auth_store, '_store') else None
    fake = types.SimpleNamespace(start=lambda: None, stop=lambda: None)
    import rs_app_bridge.ros_bridge as rb
    monkeypatch.setattr(rb, 'ros_bridge', fake, raising=False)
    from rs_app_bridge.app import create_app
    with TestClient(create_app()) as c:
        yield c


def test_login_then_maps_listed(client):
    r = client.post('/api/v1/auth/login', json={'username': 'admin', 'password': 'admin'})
    assert r.status_code == 200
    r = client.get('/api/v1/slam/maps')
    assert r.status_code == 200
    names = [m['name'] for m in r.json()['data']['maps']]
    assert set(names) == {'map_a', 'map_b', 'map_20261201_142030_000123', '工厂 一号'}
    for n in names:  # 真实命名（含时间戳/中文/空格）都必须能查详情
        assert client.get('/api/v1/slam/map/detail', params={'name': n}).status_code == 200, n


def test_detail_thumbnail_select_rename_delete(client):
    assert client.get('/api/v1/slam/map/detail', params={'name': 'map_a'}).json()['data']['resolution'] == 0.05
    t = client.get('/api/v1/slam/map/thumbnail', params={'name': 'map_a'})
    assert t.status_code == 200 and t.headers['content-type'] == 'image/png'
    assert client.get('/api/v1/slam/map/thumbnail', params={'name': '../x'}).status_code == 400
    assert client.get('/api/v1/slam/map/select', params={'name': 'map_a'}).status_code == 200
    assert client.get('/api/v1/slam/maps').json()['data']['selected'] == 'map_a'
    assert client.put('/api/v1/slam/map/rename', json={'name': 'map_a', 'new_name': 'factory'}).status_code == 200
    assert client.get('/api/v1/slam/maps').json()['data']['selected'] == 'factory'
    assert client.delete('/api/v1/slam/map', params={'name': 'map_b'}).status_code == 200
    assert client.get('/api/v1/slam/map/detail', params={'name': 'map_b'}).status_code == 404


def test_start_navigation_needs_map_and_is_exclusive_with_mapping(client):
    assert client.post('/api/v1/system/start', json={'mode': 'navigation'}).status_code == 400
    client.get('/api/v1/slam/map/select', params={'name': 'map_b'})
    r = client.post('/api/v1/system/start', json={'mode': 'navigation'})
    assert r.status_code == 200 and 'map_b.pcd' in r.json()['data']['output']
    assert client.get('/api/v1/system/status').json()['data']['mode'] == 'navigation'
    assert client.post('/api/v1/system/start', json={'mode': 'mapping'}).status_code == 409
    assert client.delete('/api/v1/slam/map', params={'name': 'map_b'}).status_code == 409
    assert client.post('/api/v1/system/stop', json={}).status_code == 200
    assert client.get('/api/v1/system/status').json()['data']['mode'] == 'idle'
    assert client.post('/api/v1/system/start', json={'mode': 'mapping'}).status_code == 200


def test_cannot_stop_bridge(client):
    assert client.post('/api/v1/system/stop', json={'modules': ['bridge']}).status_code == 409
