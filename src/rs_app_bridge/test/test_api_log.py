"""回归：bridge 请求/响应日志中间件。

要求：普通接口显示传入参数与返回值；地图类接口不记录请求参数，
地图文件类接口也不打印响应体（只记大小）。
纯 FastAPI，无需 rclpy；用 caplog 抓 logger 记录验证格式。
"""
import logging

import pytest

pytest.importorskip('fastapi')
from fastapi import FastAPI  # noqa: E402
from fastapi.responses import JSONResponse, Response  # noqa: E402
from fastapi.testclient import TestClient  # noqa: E402

from rs_app_bridge.api_log import LOG, install_api_logging  # noqa: E402


@pytest.fixture()
def app(monkeypatch):
    application = FastAPI()

    @application.post('/api/v1/working/params')
    async def working(data: dict):
        return JSONResponse({'status': 'success', 'message': '作业参数已下发', 'data': data})

    @application.get('/api/v1/slam/map/nav')
    async def nav(name: str):
        return Response(content=b'BASE64GRID' * 500, media_type='application/json')

    @application.post('/api/v1/slam/map/erase')
    async def erase(data: dict):
        return JSONResponse({'status': 'success', 'data': {'erased': 1, 'painted': 0}})

    @application.get('/api/v1/slam/scan')
    async def scan(max_points: int = 1000):
        return JSONResponse({'status': 'success', 'data': {
            'available': True, 'points': [[1.0, 2.0]] * max_points}})

    install_api_logging(application)
    # 生产环境 logger 不向上传递；测试里在 install 之后打开以便 caplog 捕获
    monkeypatch.setattr(LOG, 'propagate', True)
    return application


def _lines(caplog):
    return [rec.message for rec in caplog.records if rec.name == LOG.name]


def test_logs_params_and_return(app, caplog):
    with caplog.at_level(logging.INFO, logger=LOG.name):
        r = TestClient(app).post('/api/v1/working/params', json={'work_speed': 0.07, 'turn_speed': 0.12})

    assert r.status_code == 200
    lines = _lines(caplog)
    assert len(lines) == 1
    line = lines[0]
    assert 'POST /api/v1/working/params' in line
    assert '"body": {"work_speed": 0.07, "turn_speed": 0.12}' in line
    assert 'ret={"status":"success"' in line
    assert '-> 200' in line


def test_map_file_response_omitted(app, caplog):
    with caplog.at_level(logging.INFO, logger=LOG.name):
        r = TestClient(app).get('/api/v1/slam/map/nav', params={'name': 'm1'})

    assert r.status_code == 200
    lines = _lines(caplog)
    assert len(lines) == 1
    line = lines[0]
    assert 'GET /api/v1/slam/map/nav' in line
    assert 'params=<map params omitted>' in line
    assert '"query"' not in line and '"name"' not in line  # 地图参数不记日志
    assert '<map file omitted, 5000 bytes>' in line
    assert 'BASE64GRID' not in line  # 关键：响应体没进日志


def test_map_request_params_omitted(app, caplog):
    with caplog.at_level(logging.INFO, logger=LOG.name):
        r = TestClient(app).post('/api/v1/slam/map/erase', json={
            'name': 'm1', 'shapes': [{'type': 'rect', 'x0': 0, 'y0': 0, 'x1': 1, 'y1': 1}],
        })
    assert r.status_code == 200
    lines = _lines(caplog)
    assert len(lines) == 1
    line = lines[0]
    assert 'params=<map params omitted>' in line
    assert '"shapes"' not in line and '"name"' not in line
    # 返回值仍在（非文件类接口），只是入参不记录
    assert 'ret={"status":"success"' in line


def test_scan_params_and_points_omitted(app, caplog):
    # 现场要求「点云参数不要写入 log」：max_points 入参与上千个点都不得进 bridge.log
    with caplog.at_level(logging.INFO, logger=LOG.name):
        r = TestClient(app).get('/api/v1/slam/scan', params={'max_points': 1000})

    assert r.status_code == 200
    lines = _lines(caplog)
    assert len(lines) == 1
    line = lines[0]
    assert 'GET /api/v1/slam/scan' in line
    assert 'params=<scan params omitted>' in line
    assert 'max_points' not in line
    assert '<scan points omitted,' in line
    assert '2.0' not in line and '"points"' not in line


def test_client_still_gets_full_body(app):
    # 中间件消费了响应体再重建，客户端必须拿到完整内容（不能截断）
    r = TestClient(app).get('/api/v1/slam/map/nav', params={'name': 'm1'})
    assert r.content == b'BASE64GRID' * 500
    # scan 同理：日志省略但 App 拿到的点数不变
    r = TestClient(app).get('/api/v1/slam/scan', params={'max_points': 12})
    assert len(r.json()['data']['points']) == 12
