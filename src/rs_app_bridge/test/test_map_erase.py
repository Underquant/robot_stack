"""回归测试：POST /slam/map/erase 手动改图（擦除 / 补障）。

验证世界坐标→像素换算、PGM 备份与原子写、未知格开关、栅格缓存失效，
以及建图/保存地图中拒绝改图；nav 模块常驻（建图结束后自动拉起）不再拒绝。
"""
import base64
import os

import pytest

pytest.importorskip('fastapi')
from fastapi import FastAPI  # noqa: E402
from fastapi.testclient import TestClient  # noqa: E402
from PIL import Image  # noqa: E402


@pytest.fixture()
def client(tmp_path, monkeypatch):
    root = tmp_path / 'maps'
    d = root / 'm1'
    d.mkdir(parents=True)
    # 4x4，resolution=0.5，origin=[0,0]：col=floor(x/0.5)，row=floor((1.5-y)/0.5)
    pixels = bytes([
        254, 254, 254, 254,
        254, 0, 205, 254,
        254, 0, 0, 254,
        254, 254, 254, 254,
    ])
    Image.frombytes('L', (4, 4), pixels).save(d / 'm1.pgm', format='PPM')
    (d / 'm1.yaml').write_text(
        'image: m1.pgm\nresolution: 0.5\norigin: [0.0, 0.0, 0.0]\n', encoding='utf-8')
    (d / 'm1.pcd').write_bytes(b'PCD')

    monkeypatch.setenv('RS_MAPS_DIR', str(root))
    monkeypatch.setenv('WS', str(tmp_path))

    from rs_app_bridge import map_store as ms
    from rs_app_bridge.routes import mapping, system

    monkeypatch.setattr(system, 'running_modules', lambda: [])
    monkeypatch.setattr(mapping, 'is_mapping', lambda: False)
    ms._load_grid.cache_clear()

    app = FastAPI()
    from rs_app_bridge.routes import maps
    app.include_router(maps.router)
    return TestClient(app), d, ms


def _pixels(path):
    with Image.open(path) as image:
        return list(image.convert('L').getdata())


def test_erase_rect_and_backup(client):
    api, d, ms = client
    grid_before = base64.b64decode(ms.load_grid('m1')['data'])
    assert grid_before[1 * 4 + 1] == 100  # 障碍

    r = api.post('/api/v1/slam/map/erase', json={
        'name': 'm1',
        'shapes': [{'type': 'rect', 'x0': 0.5, 'y0': 0.5, 'x1': 1.0, 'y1': 1.0}],
    })
    assert r.status_code == 200, r.text
    body = r.json()['data']
    # rect 覆盖 (row,col)=(1,1),(1,2),(2,1),(2,2)，其中 3 个障碍、1 个未知格
    assert body['erased'] == 3
    assert body['painted'] == 0
    assert (body['width'], body['height']) == (4, 4)
    assert body['backup'].startswith('m1.pgm.bak_')
    assert body['name'] == 'm1'

    px = _pixels(d / 'm1.pgm')
    assert px[1 * 4 + 1] == 254 and px[2 * 4 + 1] == 254
    assert px[1 * 4 + 2] == 205  # 未知格默认不处理
    assert px[3 * 4 + 1] == 254  # 区域外空闲像素没动
    assert list((d).glob('m1.pgm.bak_*'))

    # 缓存必须失效：下一次 /slam/map/nav 拿到改后的栅格
    grid_after = base64.b64decode(ms.load_grid('m1')['data'])
    assert grid_after[1 * 4 + 1] == 0


def test_paint_rect_with_unknown_flag(client):
    api, d, _ms = client
    # 未知格(205)默认不动；erase_unknown=true 时补障涂黑
    r = api.post('/api/v1/slam/map/erase', json={
        'name': 'm1',
        'paint_rects': [{'x0': 1.0, 'y0': 1.0, 'x1': 1.0, 'y1': 1.0}],
    })
    assert r.json()['status'] == 'success'
    assert r.json()['data']['painted'] == 0
    assert _pixels(d / 'm1.pgm')[1 * 4 + 2] == 205

    r = api.post('/api/v1/slam/map/erase', json={
        'name': 'm1', 'erase_unknown': True,
        'paint_rects': [{'x0': 1.0, 'y0': 1.0, 'x1': 1.0, 'y1': 1.0}],
    })
    assert r.json()['data']['painted'] == 1
    assert _pixels(d / 'm1.pgm')[1 * 4 + 2] == 0


def test_circle_and_polygon_shapes(client):
    api, d, _ms = client
    r = api.post('/api/v1/slam/map/erase', json={
        'name': 'm1',
        'shapes': [
            {'type': 'circle', 'x': 0.75, 'y': 0.25, 'radius': 0.4},
            {'type': 'polygon', 'points': [[0.5, 0.5], [1.5, 0.5], [1.5, 1.0], [0.5, 1.0]]},
        ],
    })
    assert r.json()['status'] == 'success', r.text
    # 三处障碍：(row,col)=(1,1)、(2,1)、(2,2)；未知格 205 默认不动
    assert r.json()['data']['erased'] == 3
    px = _pixels(d / 'm1.pgm')
    assert px[1 * 4 + 1] == 254 and px[2 * 4 + 1] == 254 and px[2 * 4 + 2] == 254


@pytest.mark.parametrize('payload, message', [
    ({'name': 'm1'}, '缺少擦除或涂障区域'),
    ({'name': 'm1', 'shapes': {'type': 'rect'}}, '必须是列表'),
    ({'name': 'm1', 'shapes': [{'type': 'circle', 'x': 0, 'y': 0, 'radius': 0}]}, 'radius'),
    ({'name': 'm1', 'shapes': [{'type': 'star', 'x': 0, 'y': 0}]}, '不支持的形状类型'),
    ({'name': 'm1', 'shapes': [{'type': 'rect', 'x0': 0, 'y0': 0, 'x1': 'bad', 'y1': 1}]}, '有限'),
])
def test_invalid_payload_rejected_without_writing(client, payload, message):
    api, d, _ms = client
    before = _pixels(d / 'm1.pgm')
    r = api.post('/api/v1/slam/map/erase', json=payload)
    assert r.json()['status'] == 'error'
    assert message in r.json()['message']
    assert _pixels(d / 'm1.pgm') == before


def test_allowed_when_nav_module_running(client, monkeypatch):
    """建图结束后 nav 会自动拉起，但 App 已结束建图，此时应允许改图。"""
    api, d, _ms = client
    from rs_app_bridge.routes import system

    monkeypatch.setattr(system, 'running_modules', lambda: ['nav'])
    r = api.post('/api/v1/slam/map/erase', json={
        'name': 'm1', 'shapes': [{'type': 'rect', 'x0': 0, 'y0': 0, 'x1': 0.5, 'y1': 0.5}],
    })
    assert r.json()['status'] == 'success', r.text


def test_rejected_while_mapping(client, monkeypatch):
    api, d, _ms = client
    from rs_app_bridge.routes import mapping

    monkeypatch.setattr(mapping, 'is_mapping', lambda: True)
    before = _pixels(d / 'm1.pgm')
    r = api.post('/api/v1/slam/map/erase', json={
        'name': 'm1', 'shapes': [{'type': 'rect', 'x0': 0, 'y0': 0, 'x1': 0.5, 'y1': 0.5}],
    })
    assert r.json()['status'] == 'error'
    assert '建图' in r.json()['message']
    assert _pixels(d / 'm1.pgm') == before
