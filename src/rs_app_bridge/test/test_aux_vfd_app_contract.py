"""App 契约回归：灯光 / 磨盘转速 / 磨盘启停。

对应 api-usage.md §4.1、§4.2、§5.1、§5.3、§13.4：
HTTP 响应要带 aux 全量状态；WS ws_status 帧的 aux.light、vfd.target_speed_rpm、
vfd.cmd、vfd.status 必须跟最近一次下发保持一致。
"""
import types

import pytest

pytest.importorskip('fastapi')
from fastapi.testclient import TestClient  # noqa: E402


@pytest.fixture()
def client(tmp_path, monkeypatch):
    monkeypatch.setenv('RS_MAPS_DIR', str(tmp_path / 'maps'))
    monkeypatch.setenv('RS_LOG_ROOT', str(tmp_path / 'logs'))
    monkeypatch.setenv('RS_APP_BRIDGE_DB', str(tmp_path / 'u.db'))

    from rs_app_bridge import auth_store
    from rs_app_bridge.ros_bridge import ros_bridge
    from rs_app_bridge.routes import chassis, ws

    monkeypatch.setattr(auth_store, '_store', None)
    monkeypatch.setattr(ros_bridge, 'start', lambda: None)
    monkeypatch.setattr(ros_bridge, 'stop', lambda: None)

    sent = {'light': [], 'disc_speed': [], 'disc_switch': []}
    node = types.SimpleNamespace(
        get_latest=lambda *_args, **_kwargs: None,
        nav_status=lambda: {'state': 'idle'},
        mapping_online=lambda: False,
        full_path_points=lambda: [],
        selected_region=lambda: [],
        publish_light=lambda on: sent['light'].append(on),
        publish_disc_speed=lambda rpm: sent['disc_speed'].append(rpm),
        publish_disc_switch=lambda on: sent['disc_switch'].append(on),
        publish_disc_lift=lambda _v: None,
    )
    monkeypatch.setattr(ros_bridge, '_node', node)

    # 每个用例从干净的服务端状态开始，避免用例间互相污染。
    monkeypatch.setattr(chassis, '_AUX_STATE',
                        {'grind_lift': False, 'water': False, 'light': False, 'fan': False})
    monkeypatch.setattr(chassis, '_VFD_STATE', {'cmd': 'stop', 'target_rpm': 0})

    from rs_app_bridge.app import create_app
    with TestClient(create_app()) as c:
        c._sent = sent      # 测试内部传递，不影响接口
        c._ws = ws
        yield c


def test_aux_light_http_and_ws_echo(client):
    r = client.post('/api/v1/aux/control', json={'device': 'light', 'on': True})
    assert r.json()['status'] == 'success'
    aux = r.json()['data']['aux']
    assert aux == {'grind_lift': False, 'water': False, 'light': True, 'fan': False}
    assert client._sent['light'] == [True]
    assert client._ws._build_status()['aux']['light'] is True
    assert client.get('/api/v1/aux/status').json()['data']['aux'] == aux

    r = client.post('/api/v1/aux/control', json={'device': 'light', 'on': False})
    assert r.json()['data']['aux']['light'] is False
    assert client._sent['light'] == [True, False]
    assert client._ws._build_status()['aux']['light'] is False


def test_aux_rejects_unknown_device_without_changing_state(client):
    r = client.post('/api/v1/aux/control', json={'device': 'water', 'on': True})
    assert r.json()['status'] == 'error'
    assert client._ws._build_status()['aux']['water'] is False
    assert client._sent['light'] == []


def test_vfd_speed_range_and_target_echo(client):
    r = client.post('/api/v1/vfd/speed', json={'speed': 1200})
    assert r.json()['status'] == 'success'
    assert r.json()['data']['speed'] == 1200
    assert client._sent['disc_speed'] == [1200]
    assert client._ws._build_status()['vfd']['target_speed_rpm'] == 1200

    for bad in (1801, -1, 'abc'):
        r = client.post('/api/v1/vfd/speed', json={'speed': bad})
        assert r.json()['status'] == 'error', bad
    assert client._sent['disc_speed'] == [1200]  # 非法值没有下发
    assert client._ws._build_status()['vfd']['target_speed_rpm'] == 1200

    assert client.post('/api/v1/vfd/speed', json={'speed': 1800}).json()['status'] == 'success'
    assert client._sent['disc_speed'] == [1200, 1800]


def test_vfd_cmd_http_and_ws_echo(client):
    r = client.post('/api/v1/vfd/cmd', json={'cmd': 'fwd'})
    assert r.json()['data'] == {'cmd': 'fwd', 'status': 'running'}
    assert client._sent['disc_switch'] == [True]
    status = client._ws._build_status()['vfd']
    assert status['cmd'] == 'fwd' and status['status'] == 'running'

    r = client.post('/api/v1/vfd/cmd', json={'cmd': 'stop'})
    assert r.json()['data'] == {'cmd': 'stop', 'status': 'stopped'}
    assert client._sent['disc_switch'] == [True, False]
    status = client._ws._build_status()['vfd']
    assert status['cmd'] == 'stop' and status['status'] == 'stopped'

    assert client.post('/api/v1/vfd/cmd', json={'cmd': 'reverse'}).json()['status'] == 'error'
