"""回归测试：删除被运行中栈占用的当前地图时，自动切到最新地图再删除。

只装配 map 路由 + 假的 running_modules，可在无 ROS 环境下运行。
"""
import os
import shutil
import time

import pytest

pytest.importorskip('fastapi')
from fastapi import FastAPI  # noqa: E402
from fastapi.testclient import TestClient  # noqa: E402


@pytest.fixture()
def client(tmp_path, monkeypatch):
    root = tmp_path / 'maps'
    old, new = root / 'map_old', root / 'map_new'
    for d in (old, new):
        d.mkdir(parents=True)
        (d / f'{d.name}.pcd').write_bytes(b'PCD')
    # 让 map_new 明确是"最新"的一张
    now = time.time()
    os.utime(old, (now - 3600, now - 3600))
    os.utime(new, (now, now))
    (root / '.selected').write_text('map_old', encoding='utf-8')
    monkeypatch.setenv('RS_MAPS_DIR', str(root))
    monkeypatch.setenv('WS', str(tmp_path))

    from rs_app_bridge.routes import maps, system
    monkeypatch.setattr(system, 'running_modules', lambda: ['loc'])
    app = FastAPI()
    app.include_router(maps.router)
    return TestClient(app)


def test_delete_selected_map_switches_to_latest(client, tmp_path):
    r = client.delete('/api/v1/slam/map?name=map_old')
    assert r.status_code == 200
    assert r.json()['data']['selected'] == 'map_new'
    assert (tmp_path / 'maps' / '.selected').read_text(encoding='utf-8') == 'map_new'
    assert not (tmp_path / 'maps' / 'map_old').exists()
    assert (tmp_path / 'maps' / 'map_new').is_dir()


def test_delete_last_selected_map_still_rejected(client, tmp_path):
    shutil.rmtree(tmp_path / 'maps' / 'map_new')  # 目录里只剩 map_old
    r = client.delete('/api/v1/slam/map?name=map_old')
    assert r.status_code == 409
    assert '没有其他地图可切换' in r.json()['message']
    assert (tmp_path / 'maps' / 'map_old').is_dir()
