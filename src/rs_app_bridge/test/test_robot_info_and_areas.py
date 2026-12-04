"""回归测试：App 的 /robot/info 与 /map/areas/{id} 兼容入口。

只装配不依赖 rclpy 的两个路由模块，可在无 ROS 环境下运行。
"""
import pytest

pytest.importorskip('fastapi')
pytest.importorskip('yaml')
from fastapi import FastAPI  # noqa: E402
from fastapi.testclient import TestClient  # noqa: E402


@pytest.fixture()
def client(tmp_path, monkeypatch):
    (tmp_path / 'maps' / 'm1').mkdir(parents=True)
    cfg = tmp_path / 'config.yaml'
    cfg.write_text('robot_type: robot_grinder_2h\nrobot_model: SB-GRINDER-001\n'
                   'robot_name: 研磨机器人\ndevice_id: car_001\n', encoding='utf-8')
    monkeypatch.setenv('RS_CONFIG_FILE', str(cfg))
    monkeypatch.setenv('RS_MAPS_DIR', str(tmp_path / 'maps'))
    monkeypatch.setenv('WS', str(tmp_path))
    monkeypatch.delenv('RS_SIMULATION', raising=False)
    from rs_app_bridge.routes import maps, robot
    app = FastAPI()
    app.include_router(robot.router)
    app.include_router(maps.router)
    return TestClient(app)


def test_robot_info_reads_config(client):
    r = client.get('/api/v1/robot/info')
    assert r.status_code == 200
    data = r.json()['data']
    assert data['robot_type'] == 'robot_grinder_2h'
    assert data['robot_model'] == 'SB-GRINDER-001'
    assert data['robot_name'] == '研磨机器人'
    assert data['simulation'] is False


def test_robot_info_missing_config_returns_empty(client, monkeypatch, tmp_path):
    monkeypatch.setenv('RS_CONFIG_FILE', str(tmp_path / 'missing.yaml'))
    r = client.get('/api/v1/robot/info')
    assert r.status_code == 200
    assert r.json()['data']['robot_type'] == ''


def test_areas_update_delete_by_path(client):
    created = client.post('/api/v1/map/areas?map_name=m1', json={
        'name': 'A', 'type': 'CUSTOM', 'points': [[0, 0], [1, 0], [1, 1]],
    })
    assert created.status_code == 200
    area_id = created.json()['data']['area']['id']

    updated = client.put(f'/api/v1/map/areas/{area_id}?map_name=m1', json={'name': 'B'})
    assert updated.status_code == 200
    assert updated.json()['data']['area']['name'] == 'B'

    deleted = client.delete(f'/api/v1/map/areas/{area_id}?map_name=m1')
    assert deleted.status_code == 200
    assert client.get('/api/v1/map/areas?map_name=m1').json()['data'] == []
