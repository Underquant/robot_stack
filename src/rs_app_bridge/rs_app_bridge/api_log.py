"""HTTP 接口日志中间件：把每次调用「传入参数 + 返回值」写进 bridge.log。

背景（2026-12-13）：排查 App 下发作业速度被车机改写的问题时，需要看到
App 实际 POST 了什么参数、bridge 实际返回了什么，而不是只有访问日志里
一行 `POST /working/params 200 OK`。

排除项（2026-12-14）：
  - 所有地图类接口（/slam/map*、/map/*）不记录请求参数：map 相关请求体可能是
    整张栅格 / 大批量 shapes，记下来既刷屏又无排查价值；统一记「已省略」。
  - 地图文件类接口的响应体是 PNG / PCD / base64 栅格，动辄几十 KB~几 MB，
    全量写进日志会把 bridge.log 冲爆。这些接口只记「已省略 + 字节数」。

日志走 stderr（robot.sh 把 bridge 的 stdout/stderr 收进 current/bridge.log），
用独立 logger，不依赖 uvicorn 的日志配置，保证 CAR 上一定落盘。
"""
import json
import logging
import sys
import time

from fastapi import FastAPI, Request
from starlette.responses import Response

LOG_NAME = 'rs_app_bridge.api_log'
LOG = logging.getLogger(LOG_NAME)

# 响应体是地图文件/大块栅格，日志里不打印内容，只记大小。
_MAP_FILE_PATHS = frozenset({
    '/api/v1/slam/map/thumbnail',     # PNG 缩略图
    '/api/v1/slam/map/nav',           # base64 占据栅格
    '/api/v1/slam/map/pointcloud',    # PCD 文件
    '/api/v1/mapping/map',            # 实时栅格
})

# 地图类接口一律不记录请求参数（query / body 都不记）。
_MAP_PARAM_PREFIXES = (
    '/api/v1/slam/map',   # 含 /slam/maps、/slam/map/*（detail/select/rename/erase/areas/...）
    '/api/v1/map/',       # /map/areas、/map/landmarks
    '/api/v1/mapping/map',
)

_MAX_CHARS = 2000  # 单次日志里字符串上限，防止异常大响应刷屏


def _logger() -> logging.Logger:
    if not LOG.handlers:
        handler = logging.StreamHandler(sys.stderr)
        handler.setFormatter(logging.Formatter('%(asctime)s %(levelname)s %(name)s: %(message)s'))
        LOG.addHandler(handler)
    LOG.setLevel(logging.INFO)
    LOG.propagate = False
    return LOG


def _brief(data: bytes) -> str:
    text = data.decode('utf-8', 'replace')
    if len(text) > _MAX_CHARS:
        return text[:_MAX_CHARS] + f'...<{len(text)} chars>'
    return text


def install_api_logging(app: FastAPI) -> None:
    """给 app 装上请求/响应日志中间件。纯 FastAPI，不依赖 rclpy。"""
    log = _logger()

    @app.middleware('http')
    async def _api_log(request: Request, call_next):
        path = request.url.path
        # 仍然要读 body 让 starlette 缓存，下游才能正常解析；只是不写进日志。
        body = await request.body()
        if path.startswith(_MAP_PARAM_PREFIXES):
            params_text = '<map params omitted>'
        else:
            params = {}
            if request.query_params:
                params['query'] = dict(request.query_params)
            if body:
                try:
                    params['body'] = json.loads(body)
                except (ValueError, UnicodeDecodeError):
                    params['body'] = _brief(body)
            params_text = json.dumps(params, ensure_ascii=False, default=str)

        started = time.monotonic()
        response = await call_next(request)
        payload = b''.join([
            (chunk.encode('utf-8') if isinstance(chunk, str) else chunk)
            async for chunk in response.body_iterator
        ])

        if path in _MAP_FILE_PATHS:
            ret = f'<map file omitted, {len(payload)} bytes>'
        else:
            ret = _brief(payload)

        log.info('%s %s params=%s -> %s ret=%s (%.0fms)',
                 request.method, path, params_text,
                 response.status_code, ret, (time.monotonic() - started) * 1000)

        # 用重建的 Response 把消费掉的 body 还回去，客户端看到的内容不变。
        return Response(content=payload, status_code=response.status_code,
                        headers=dict(response.headers), media_type=response.media_type)
