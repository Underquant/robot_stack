"""无 ROS 环境下的集成测试：登录、地图库、进程管理（用假的 robot.sh）。
ros_bridge 用 monkeypatch 替成空实现，避免需要 rclpy。"""
import asyncio
import base64
import os
import stat
import threading
import time
import types
from array import array
from pathlib import Path

import pytest

pytest.importorskip('fastapi')
pytest.importorskip('PIL')
from fastapi.testclient import TestClient  # noqa: E402
from PIL import Image  # noqa: E402

FAKE_ROBOT = """#!/usr/bin/env bash
STATE=${FAKE_STATE:?}
# 记录每次 robot.sh 调用，便于断言建图/导航切换确实按规范名 lio 启停（而不是别名 lio_map）
[ -n "${FAKE_CMDS:-}" ] && echo "$*" >> "$FAKE_CMDS"
case "$1" in
  status) [ -f "$STATE" ] && cat "$STATE"; exit 0;;
  start|restart) shift; for m in "$@"; do grep -qx "$m" "$STATE" 2>/dev/null || echo "$m" >> "$STATE"; done; echo "PCD=$PCD"; exit 0;;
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
    monkeypatch.setenv('FAKE_CMDS', str(tmp_path / 'cmds'))
    monkeypatch.setenv('RS_LOG_ROOT', str(tmp_path / 'logs'))
    monkeypatch.setenv('RS_APP_BRIDGE_DB', str(tmp_path / 'u.db'))
    from rs_app_bridge import auth_store
    from rs_app_bridge.ros_bridge import ros_bridge

    monkeypatch.setattr(auth_store, '_store', None)
    monkeypatch.setattr(ros_bridge, 'start', lambda: None)
    monkeypatch.setattr(ros_bridge, 'stop', lambda: None)
    grid = types.SimpleNamespace(
        data=array('b', [-1, 0, 100, 0]),
        info=types.SimpleNamespace(width=2, height=2, resolution=0.05,
                                   origin=types.SimpleNamespace(position=types.SimpleNamespace(x=-2., y=1.))))
    job_history_calls = []

    def _clear_job_cache():
        job_history_calls.append('cache')
        return ['coverage/state', 'coverage/path', 'job_state']

    node = types.SimpleNamespace(
        clear_grid=lambda: None,
        clear_job_cache=_clear_job_cache,
        clear_selected_region=lambda: job_history_calls.append('region'),
        job_history_calls=job_history_calls,
        mapping_online=lambda: False,
        live_grid=lambda: (grid, 1.0),
        get_latest=lambda *_args, **_kwargs: None,
        nav_status=lambda: {'state': 'idle'},
        count_subscribers=lambda _topic: 1,
        cmd_vel_manual_pub=types.SimpleNamespace(publish=lambda _msg: None),
        initialpose_pub=types.SimpleNamespace(publish=lambda _msg: None),
        publish_motor_reset=lambda _value: None, publish_disc_speed=lambda _value: None,
        publish_disc_switch=lambda _value: None, publish_light=lambda _value: None,
        publish_disc_lift=lambda _value: None, call_trigger=lambda *_args: (True, 'ok'),
        publish_selected_region=lambda _points: (True, 'region accepted'),
        localization_readiness=lambda: (True, '定位已就绪'),
        send_nav_goal=lambda *_args: (True, 'ok'), cancel_nav_goal=lambda: (True, 'ok'),
    )
    monkeypatch.setattr(ros_bridge, '_node', node)
    from rs_app_bridge.app import create_app
    with TestClient(create_app()) as c:
        yield c


def _wait_mapping(client):
    """/slam/start 现在是受理即返回，断言副作用前先等后台任务跑到 MAPPING。"""
    for _ in range(200):
        data = client.get('/api/v1/slam/status').json()['data']
        if data['state'] == 'mapping':
            return data
        if data['state'] == 'failed':
            pytest.fail(f"建图启动失败: {data['error']}")
        time.sleep(0.02)
    pytest.fail('建图后台任务未在 4s 内进入 mapping 状态')


def test_slam_start_acknowledges_before_backend_finishes(client, monkeypatch):
    """受理即返回：后端被卡住时 HTTP 也不能等到 15s 超时。"""
    import asyncio

    from rs_app_bridge.routes import mapping

    gate = __import__('threading').Event()
    original = mapping._op

    async def blocked_op(*args, **kwargs):
        await asyncio.to_thread(gate.wait, 2.0)
        return await original(*args, **kwargs)

    monkeypatch.setattr(mapping, '_op', blocked_op)
    started = time.monotonic()
    r = client.post('/api/v1/slam/start')
    elapsed = time.monotonic() - started
    assert elapsed < 0.5, f'建图受理耗时 {elapsed:.2f}s'
    assert r.json()['data']['state'] == 'starting'
    assert r.json()['data']['cleared']              # 上一轮作业现场同步清掉
    assert r.json()['data']['clearing'] == ['coverage/stop', 'coverage/clear_region']
    assert client.get('/api/v1/slam/status').json()['data']['state'] == 'starting'
    gate.set()
    assert _wait_mapping(client)['is_mapping'] is True


def test_robot_sh_health_probe_follows_bind_host():
    root = Path(__file__).resolve().parents[3]
    script = root / 'scripts' / 'robot.sh'
    source = script.read_text(encoding='utf-8')
    assert '10.38.70.122' not in source            # 不再写死某个现场 IP
    assert source.count('${APP_BRIDGE_HOST:-192.168.90.1}') == 2  # 绑定与探测默认值一致
    assert 'APP_BRIDGE_HEALTH_HOST' in source
    assert 'http://${probe_host}:${bport}/health/live' in source
    assert '判定启动失败' in source                 # 探测耗尽必须判失败
    env = (root / 'scripts' / 'robot.env').read_text(encoding='utf-8')
    assert 'APP_BRIDGE_HOST="${APP_BRIDGE_HOST-192.168.90.1}"' in env
    main = (root / 'src' / 'rs_app_bridge' / 'rs_app_bridge' / 'main.py').read_text(encoding='utf-8')
    assert "default='192.168.90.1'" in main


def test_login_then_maps_listed(client):
    r = client.post('/api/v1/auth/login', json={'username': 'admin', 'password': 'admin'})
    assert r.status_code == 200
    assert not Path(os.environ['FAKE_STATE']).exists()
    r = client.get('/api/v1/slam/maps')
    assert r.status_code == 200
    names = [m['name'] for m in r.json()['data']['maps']]
    assert set(names) == {'map_a', 'map_b', 'map_20261201_142030_000123', '工厂 一号'}
    for n in names:  # 真实命名（含时间戳/中文/空格）都必须能查详情
        assert client.get('/api/v1/slam/map/detail', params={'name': n}).status_code == 200, n


def test_region_selected_accepts_app_rectangle(client, monkeypatch):
    from rs_app_bridge.ros_bridge import ros_bridge

    received = []
    monkeypatch.setattr(ros_bridge.node, 'publish_selected_region',
                        lambda points: (received.append(points) is None, 'region accepted'))
    points = [[0, 0], [2, 0], [2, 1], [0, 1]]
    response = client.post('/api/v1/region/selected', json={'frame_id': 'map', 'points': points})
    assert response.json()['status'] == 'success'
    assert received == [points]


def test_region_and_navigation_are_gated_until_localization(client, monkeypatch):
    from rs_app_bridge.ros_bridge import ros_bridge

    monkeypatch.setattr(ros_bridge.node, 'localization_readiness',
                        lambda: (False, '定位未就绪'))
    payload = {'frame_id': 'map', 'points': [[0, 0], [2, 0], [2, 1], [0, 1]]}
    assert client.post('/api/v1/region/selected', json=payload).json()['message'] == '定位未就绪'
    assert client.post('/api/v1/region/start').json()['message'] == '定位未就绪'
    assert client.post('/api/v1/nav/goal', json={'x': 1, 'y': 2}).json()['message'] == '定位未就绪'


def test_detail_thumbnail_select_rename_delete(client):
    assert client.get('/api/v1/slam/map/detail', params={'name': 'map_a'}).json()['data']['resolution'] == 0.05
    t = client.get('/api/v1/slam/map/thumbnail', params={'name': 'map_a'})
    assert t.status_code == 200 and t.headers['content-type'] == 'image/png'
    assert client.get('/api/v1/slam/map/thumbnail', params={'name': '../x'}).status_code == 400
    selected = client.get('/api/v1/slam/map/select', params={'name': 'map_a'})
    assert selected.status_code == 200
    # 切图必须带清历史作业回显，否则 App 仍显示旧图上的 DONE/100%（2026-12-19）。
    assert selected.json()['data']['cleared']
    assert selected.json()['data']['clearing'] == ['coverage/stop', 'coverage/clear_region']
    assert client.get('/api/v1/slam/maps').json()['data']['selected'] == 'map_a'
    assert client.put('/api/v1/slam/map/rename', json={'name': 'map_a', 'new_name': 'factory'}).status_code == 200
    assert client.get('/api/v1/slam/maps').json()['data']['selected'] == 'factory'
    assert client.delete('/api/v1/slam/map', params={'name': 'map_b'}).status_code == 200
    assert client.get('/api/v1/slam/map/detail', params={'name': 'map_b'}).status_code == 404


def test_start_navigation_needs_map_and_mapping_session_clears_state(client):
    assert client.post('/api/v1/system/start', json={'mode': 'navigation'}).status_code == 400
    client.get('/api/v1/slam/map/select', params={'name': 'map_b'})
    r = client.post('/api/v1/system/start', json={'mode': 'navigation'})
    assert r.status_code == 200 and 'map_b.pcd' in r.json()['data']['output']
    assert client.get('/api/v1/system/status').json()['data']['mode'] == 'navigation'
    # 请求建图：停 loc/nav + 重启 lio 清零点云，不再以 409 拒绝（旧逻辑永远只打印"已在运行"）
    r = client.post('/api/v1/system/start', json={'mode': 'mapping'})
    assert r.status_code == 200 and r.json()['data']['is_mapping'] is True
    assert 'loc' in _wait_mapping(client)['stopped']
    assert client.get('/api/v1/system/status').json()['data']['mode'] == 'mapping'
    assert client.get('/api/v1/slam/status').json()['data']['is_mapping'] is True
    assert client.get('/api/v1/mode').json()['data']['mode'] == 'mapping'
    assert client.delete('/api/v1/slam/map', params={'name': 'map_b'}).status_code == 409
    # 重复请求建图是幂等的，不会二次重启 lio
    assert client.post('/api/v1/slam/start').json()['message'] == '已在建图模式'
    # 取消建图：丢弃本次点云，回到导航形态
    assert client.post('/api/v1/slam/cancel').json()['data']['is_mapping'] is False
    assert client.get('/api/v1/system/status').json()['data']['mode'] == 'navigation'
    assert client.get('/api/v1/mode').json()['data']['mode'] != 'mapping'
    assert client.post('/api/v1/system/stop', json={}).status_code == 200
    assert client.get('/api/v1/system/status').json()['data']['mode'] == 'idle'
    assert client.post('/api/v1/system/start', json={'mode': 'mapping'}).status_code == 200


def test_system_stop_without_modules_stops_the_complete_stack(client):
    state = Path(os.environ['FAKE_STATE'])
    assert client.post('/api/v1/system/start', json={'modules': ['app']}).status_code == 200
    response = client.post('/api/v1/system/stop', json={})
    assert response.status_code == 200
    assert response.json()['data']['stopping'] == 'all'
    assert not state.exists()


def test_stopping_bridge_module_stops_the_complete_stack(client):
    state = Path(os.environ['FAKE_STATE'])
    assert client.post('/api/v1/system/start', json={'modules': ['app']}).status_code == 200
    response = client.post('/api/v1/system/stop', json={'modules': ['bridge']})
    assert response.status_code == 200
    assert not state.exists()


def test_app_grid_wire_format_and_websocket(client):
    fixture_image = Image.new('L', (2, 2))
    fixture_image.putdata((0, 254, 205, 254))
    listing = client.get('/api/v1/slam/maps').json()['data']
    fixture_image.save(Path(listing['maps_dir']) / 'map_a/map_a.pgm')

    for route, params in (('map', {}), ('map/nav', {'name': 'map_a'})):
        response = client.get(f'/api/v1/slam/{route}', params=params)
        grid = response.json()['data']
        assert (grid['width'], grid['height']) == (2, 2)
        assert base64.b64decode(grid['data']) == bytes((100, 0, 255, 0))
    with client.websocket_connect('/ws') as ws:
        status = ws.receive_json()
        assert status['action'] == 'ws_status'
        assert status['map_diff']['full'] and status['map_diff']['changed'] == []
        assert ws.receive_json()['action'] == 'upgrade_status'


def test_repeat_start_and_invalid_module_lists(client):
    url = '/api/v1/system'
    for _ in range(2):
        assert client.post(url + '/start', json={'modules': ['tf', 'tf']}).status_code == 200
    assert client.get(url + '/status').json()['data']['running'] == ['tf']
    # lio_map 是 lio 的历史别名：归一去重后只按规范名 lio 起一次，不再出现"同一模块"互跳。
    cmds = Path(os.environ['FAKE_CMDS'])
    cmds.write_text('')
    assert client.post(url + '/start', json={'modules': ['lio_map', 'lio']}).status_code == 200
    history = cmds.read_text().splitlines()
    assert 'start lio' in history, history
    assert not any('lio_map' in line for line in history), history
    running = client.get(url + '/status').json()['data']['running']
    assert running.count('lio') == 1 and 'lio_map' not in running
    for fields in (['unknown'], [{'module': 'tf'}], 'tf', []):
        assert client.post(url + '/start', json={'modules': fields}).status_code in (400, 409)


def test_android_account_session(client):
    login = client.post('/api/v1/auth/login', json={'username': 'admin', 'password': 'admin'})
    headers = {'Authorization': 'Bearer ' + login.json()['data']['token']}
    assert client.get('/api/v1/auth/me', headers=headers).json()['data']['user']['id'] > 0
    assert client.put('/api/v1/auth/password', headers=headers,
                      json={'old_password': 'admin', 'new_password': 'new'}).status_code == 200
    assert client.post('/api/v1/auth/logout', headers=headers).status_code == 200
    assert client.get('/api/v1/auth/me', headers=headers).status_code == 401


def test_end_mapping_saves_map_then_returns_to_navigation(client, monkeypatch):
    """结束建图 = 保存 → 选中新图 → 重启 lio 让出 /map → loc 加载新图 → 恢复 nav。"""
    import time

    from rs_app_bridge.ros_bridge import ros_bridge

    maps = Path(os.environ['RS_MAPS_DIR'])
    node = ros_bridge.node
    monkeypatch.setattr(node, 'mapping_online', lambda: True)

    def fake_save(_request, _timeout=5.0):
        name = 'map_20261203_101500_000001'
        directory = maps / name
        directory.mkdir()
        (directory / f'{name}.pcd').write_bytes(b'PCD')
        (directory / f'{name}.yaml').write_text('image: x.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n')
        return True, str(directory / f'{name}.yaml')

    monkeypatch.setattr(node, 'call_trigger', fake_save)
    state = Path(os.environ['FAKE_STATE'])
    client.get('/api/v1/slam/map/select', params={'name': 'map_a'})
    assert client.post('/api/v1/system/start', json={'modules': ['lio', 'loc', 'nav']}).status_code == 200
    assert client.post('/api/v1/slam/start').json()['data']['is_mapping'] is True
    _wait_mapping(client)
    assert 'loc' not in state.read_text().split()   # 建图时旧图定位必须停掉

    assert client.post('/api/v1/slam/stop?save=true').status_code == 200
    for _ in range(100):                            # 保存是后台任务
        status = client.get('/api/v1/slam/save/status').json()['data']
        if status['saved'] or status['failed']:
            break
        time.sleep(0.1)
    assert status['saved'] and not status['failed'], status
    assert client.get('/api/v1/slam/maps').json()['data']['selected'] == 'map_20261203_101500_000001'
    assert client.get('/api/v1/system/status').json()['data']['mode'] == 'navigation'
    assert client.get('/api/v1/slam/status').json()['data']['is_mapping'] is False
    running = client.get('/api/v1/system/status').json()['data']['running']
    assert {'lio', 'loc', 'nav'} <= set(running)


def test_save_status_has_no_false_gap_during_returning(client, monkeypatch):
    """保存后切回导航期间，/save/status 不能出现 saved=false/map_name='' 空窗。"""
    import time

    from rs_app_bridge.ros_bridge import ros_bridge
    from rs_app_bridge.routes import mapping

    maps = Path(os.environ['RS_MAPS_DIR'])
    node = ros_bridge.node
    monkeypatch.setattr(node, 'mapping_online', lambda: True)

    def fake_save(_request, _timeout=5.0):
        name = 'map_no_gap_001'
        directory = maps / name
        directory.mkdir(exist_ok=True)
        (directory / f'{name}.pcd').write_bytes(b'PCD')
        (directory / f'{name}.yaml').write_text('image: x.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n')
        return True, str(directory / f'{name}.yaml')

    monkeypatch.setattr(node, 'call_trigger', fake_save)

    entered = threading.Event()
    release = threading.Event()
    original = mapping._to_navigation

    async def gated_returning():
        entered.set()
        await asyncio.to_thread(release.wait, 3.0)
        return await original()

    monkeypatch.setattr(mapping, '_to_navigation', gated_returning)

    client.get('/api/v1/slam/map/select', params={'name': 'map_a'})
    assert client.post('/api/v1/system/start', json={'modules': ['lio', 'loc', 'nav']}).status_code == 200
    assert client.post('/api/v1/slam/start').json()['data']['is_mapping'] is True
    _wait_mapping(client)
    assert client.post('/api/v1/slam/stop?save=true').status_code == 200

    assert entered.wait(3.0), '后台保存没有进入切回导航阶段'
    mid = client.get('/api/v1/slam/save/status').json()['data']
    assert mid['saving'] is True, mid
    assert mid['map_name'] == 'map_no_gap_001', mid
    assert mid['saved'] is False, mid
    release.set()

    for _ in range(100):
        status = client.get('/api/v1/slam/save/status').json()['data']
        if status['saved'] or status['failed']:
            break
        time.sleep(0.1)
    assert status['saved'] and not status['failed'], status
    assert status['map_name'] == 'map_no_gap_001', status


def test_mapping_switches_modules_by_canonical_lio(client, monkeypatch):
    """建图/导航切换全程用规范名 lio：建图 restart 清点云，结束自动切回导航。"""
    import time

    from rs_app_bridge.ros_bridge import ros_bridge

    maps = Path(os.environ['RS_MAPS_DIR'])
    node = ros_bridge.node
    monkeypatch.setattr(node, 'mapping_online', lambda: True)

    def fake_save(_request, _timeout=5.0):
        name = 'map_switch_001'
        directory = maps / name
        directory.mkdir(exist_ok=True)
        (directory / f'{name}.pcd').write_bytes(b'PCD')
        (directory / f'{name}.yaml').write_text('image: x.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n')
        return True, str(directory / f'{name}.yaml')

    monkeypatch.setattr(node, 'call_trigger', fake_save)
    cmds = Path(os.environ['FAKE_CMDS'])

    client.get('/api/v1/slam/map/select', params={'name': 'map_a'})
    assert client.post('/api/v1/system/start', json={'modules': ['lio', 'loc', 'nav']}).status_code == 200
    cmds.write_text('')

    # 导航 → 建图：停 loc/nav + 按规范名 lio 重启清点云
    assert client.post('/api/v1/slam/start').json()['data']['is_mapping'] is True
    _wait_mapping(client)
    history = cmds.read_text().splitlines()
    assert any(line.startswith('stop ') and {'nav', 'loc'} <= set(line.split()[1:])
               for line in history), history
    assert 'restart lio' in history, history
    assert not any('lio_map' in line for line in history), history

    cmds.write_text('')
    # 建图 → 导航：保存后先停 lio，按"带 loc"的配置重启，再自动拉起 nav
    assert client.post('/api/v1/slam/stop?save=true').status_code == 200
    for _ in range(100):                            # 保存是后台任务
        status = client.get('/api/v1/slam/save/status').json()['data']
        if status['saved'] or status['failed']:
            break
        time.sleep(0.1)
    assert status['saved'] and not status['failed'], status
    history = cmds.read_text().splitlines()
    assert 'stop lio' in history, history
    assert 'start lio loc' in history, history
    assert 'start nav' in history, history
    assert not any('lio_map' in line for line in history), history
    final = client.get('/api/v1/system/status').json()['data']
    assert final['mode'] == 'navigation'
    assert {'lio', 'loc', 'nav'} <= set(final['running'])


def test_every_registered_http_operation(client, monkeypatch):
    from collections import Counter

    from rs_app_bridge.routes import calib

    monkeypatch.setattr(calib._job, 'start', lambda _path: (True, 'started'))
    monkeypatch.setattr(calib._job, 'abort', lambda: (True, 'stopped'))
    cases = [
        ('GET', '/health/live', 200),
        ('GET', '/health/ready', 200),
        ('GET', '/api/v1/health/live', 200),
        ('GET', '/api/v1/health/ready', 200),
        ('POST', '/api/v1/auth/login', 401, {'username': 'unknown', 'password': 'wrong'}),
        ('GET', '/api/v1/auth/me', 401),
        ('POST', '/api/v1/auth/logout', 200),
        ('PUT', '/api/v1/auth/password', 401, {}),
        ('GET', '/api/v1/system/status', 200),
        ('GET', '/api/v1/system/log?module=loc', 404),
        ('POST', '/api/v1/system/start', 200, {'modules': ['tf']}),
        ('POST', '/api/v1/system/restart', 200, {'modules': ['tf']}),
        ('POST', '/api/v1/system/stop', 200, {}),
        ('POST', '/api/v1/slam/start', 200),
        ('POST', '/api/v1/slam/stop', 200),
        ('POST', '/api/v1/slam/cancel', 200),
        ('POST', '/api/v1/slam/save', 409),
        ('GET', '/api/v1/slam/save/status', 200),
        ('GET', '/api/v1/slam/status', 200),
        ('GET', '/api/v1/slam/map', 200),
        ('GET', '/api/v1/slam/maps', 200),
        ('GET', '/api/v1/slam/map/detail?name=map_a', 200),
        ('GET', '/api/v1/slam/map/nav?name=map_a', 200),
        ('GET', '/api/v1/slam/map/thumbnail?name=map_a', 200),
        ('GET', '/api/v1/slam/map/pointcloud?name=map_a', 200),
        ('GET', '/api/v1/slam/map/select?name=map_a', 200),
        ('POST', '/api/v1/slam/map/select', 200, {'name': 'map_b'}),
        ('PUT', '/api/v1/slam/map/rename?old_name=map_a&new_name=renamed', 200),
        ('DELETE', '/api/v1/slam/map?name=renamed', 200),
        ('POST', '/api/v1/slam/map/generate-all-thumbnails', 200),
        ('POST', '/api/v1/slam/map/auto-gen', 501),
        ('POST', '/api/v1/slam/map/add-start-end', 501),
        ('POST', '/api/v1/slam/map/erase', 200,
         {'name': 'map_b', 'shapes': [
             {'type': 'rect', 'x0': 0, 'y0': 0, 'x1': 0.05, 'y1': 0.05}]}),
        ('GET', '/api/v1/slam/map/boundary', 501),
        ('POST', '/api/v1/slam/origin', 200, {'x': 1, 'y': 2, 'theta': 0}),
        ('POST', '/api/v1/slam/origin/auto', 200),
        ('GET', '/api/v1/slam/tf_pose', 200),
        ('GET', '/api/v1/slam/scan', 200),
        ('GET', '/api/v1/nav/status', 200),
        ('POST', '/api/v1/nav/goal', 200, {'x': 1, 'y': 2, 'theta': 0}),
        ('POST', '/api/v1/nav/cancel', 200),
        ('GET', '/api/v1/region/current', 200),
        ('POST', '/api/v1/region/selected', 200, {}),
        ('DELETE', '/api/v1/region/selected', 200),
        ('POST', '/api/v1/region/start', 200),
        ('POST', '/api/v1/region/stop', 200),
        ('POST', '/api/v1/region/abort', 200),
        ('POST', '/api/v1/region/obstacle-mode', 200, {}),
        ('POST', '/api/v1/region/servo-mode', 200, {}),
        ('GET', '/api/v1/region/checkpoint', 200),
        ('POST', '/api/v1/region/resume', 200),
        ('GET', '/api/v1/path/variants', 200),
        ('GET', '/api/v1/segment_progress', 200),
        ('GET', '/api/v1/status', 200),
        ('GET', '/api/v1/mode', 200),
        ('POST', '/api/v1/mode', 200),
        ('POST', '/api/v1/move', 200, {'linear_x': 0, 'angular_z': 0}),
        ('POST', '/api/v1/stop', 200),
        ('POST', '/api/v1/motor/reset', 200, {'side': 'both'}),
        ('POST', '/api/v1/vfd/cmd', 200, {'cmd': 'stop'}),
        ('POST', '/api/v1/vfd/speed', 200, {'speed': 0}),
        ('POST', '/api/v1/vfd/freq', 200),
        ('GET', '/api/v1/vfd/status', 200),
        ('GET', '/api/v1/lift/status', 200),
        ('POST', '/api/v1/lift/control', 200),
        ('POST', '/api/v1/aux/control', 200, {'device': 'light', 'on': False}),
        ('GET', '/api/v1/aux/status', 200),
        ('POST', '/api/v1/robot/lidar-offset-calib/start', 200),
        ('GET', '/api/v1/robot/lidar-offset-calib/status', 200),
        ('POST', '/api/v1/robot/lidar-offset-calib/abort', 200),
        ('GET', '/api/v1/map/areas?map_name=map_b', 200),
        ('POST', '/api/v1/map/areas?map_name=map_b', 200,
         {'id': 'area-smoke', 'name': 'A', 'type': 'WORKING',
          'points': [[0, 0], [1, 0], [1, 1]]}),
        ('PUT', '/api/v1/map/areas?map_name=map_b', 200,
         {'id': 'area-smoke', 'name': 'A2'}),
        ('DELETE', '/api/v1/map/areas?map_name=map_b', 200,
         {'id': 'area-smoke'}),
        *[(method, f'/api/v1/map/{resource}', 501)
          for resource in ('landmarks',) for method in ('GET', 'POST', 'PUT', 'DELETE')],
    ]
    for method, url, expected, *body in cases:
        response = client.request(method, url, json=body[0] if body else None)
        assert response.status_code == expected, (method, url, response.text)
    openapi = client.get('/openapi.json').json()
    registered = Counter((method.upper(), path) for path, operations in openapi['paths'].items()
                         for method in operations)
    exercised = Counter((method, url.partition('?')[0]) for method, url, *_ in cases)
    assert exercised == registered


def test_large_grid_preserves_thin_obstacles_and_top_row_origin(monkeypatch):
    from rs_app_bridge import grid_map

    monkeypatch.setattr(grid_map, '_MAX_CELLS', 4)
    grid = grid_map.encode_grid(bytes((0, 100, 255, 0, 0, 255, 255, 255, 255, 0, 0, 255)),
                                3, 4, 0.05, 1.0, 2.0)
    assert (grid['width'], grid['height'], grid['resolution']) == (2, 2, 0.1)
    assert grid['origin_y'] == pytest.approx(2.05)
    assert base64.b64decode(grid['data']) == bytes((100, 255, 0, 255))


def test_saved_map_supports_legacy_filenames(client):
    root = Path(client.get('/api/v1/slam/maps').json()['data']['maps_dir'])
    directory = root / 'legacy'
    directory.mkdir()
    (directory / 'map.pcd').write_bytes(b'PCD')
    (directory / 'map.yaml').write_text('image: map.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n')
    Image.new('L', (3, 2), 254).save(directory / 'map.pgm')

    saved = client.get('/api/v1/slam/map/nav', params={'name': 'legacy'}).json()['data']
    assert (saved['width'], saved['height']) == (3, 2)
    assert base64.b64decode(saved['data']) == bytes(6)
    assert client.get('/api/v1/slam/map/pointcloud', params={'name': 'legacy'}).content == b'PCD'
