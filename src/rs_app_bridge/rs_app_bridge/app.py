"""FastAPI 应用入口：生命周期里启动/停止 ROS 桥接节点，挂载各业务模块的路由。

装配：登录（auth）、地图库（maps）、进程管理（system，包装 robot.sh）、
机器人基本信息（robot，读 config/config.yaml）以及驱动 ROS 的各路由。
tasks/statistics/log/camera/wifi 等纯业务模块仍不在本包。
"""
from contextlib import asynccontextmanager

from fastapi import FastAPI, Request
from fastapi.exceptions import RequestValidationError
from fastapi.responses import JSONResponse
from starlette.exceptions import HTTPException as StarletteHTTPException

from .response import err_result, ok_result
from .api_log import install_api_logging

from .auth_store import store
from .ros_bridge import ros_bridge
from .routes import (auth, calib, chassis, maps, mapping, localization, navigation, region,
                     robot, status, system, working, ws)


@asynccontextmanager
async def lifespan(_app: FastAPI):
    store()  # 初始化账户库，首次启动自动创建 admin/admin123
    ros_bridge.start()
    try:
        yield
    finally:
        ros_bridge.stop()


def create_app() -> FastAPI:
    app = FastAPI(title='robot_stack App Bridge', version='0.1.0', lifespan=lifespan)
    for module in (auth, maps, system, mapping, localization, navigation, region, status, ws,
                   chassis, calib, robot, working):
        app.include_router(module.router)

    # 错误统一成 {"status":"error","message":...}（乙方 GlobalExceptionHandler 同口径），
    # 否则 FastAPI 默认返回 {"detail":...}，App 解析不到 message。
    @app.exception_handler(StarletteHTTPException)
    async def _http_exc(_req: Request, exc: StarletteHTTPException):
        return JSONResponse(status_code=exc.status_code, content=err_result(str(exc.detail)))

    @app.exception_handler(RequestValidationError)
    async def _val_exc(_req: Request, exc: RequestValidationError):
        return JSONResponse(status_code=422, content=err_result(f'参数错误: {exc.errors()}'))

    @app.exception_handler(Exception)
    async def _any_exc(_req: Request, exc: Exception):
        return JSONResponse(status_code=500, content=err_result(f'服务器内部错误: {exc}'))

    # 乙方的健康检查（App/运维可能探测）
    for prefix in ('', '/api/v1'):
        app.add_api_route(prefix + '/health/live', lambda: ok_result({'live': True}), methods=['GET'])
        app.add_api_route(prefix + '/health/ready', lambda: ok_result({'ready': True}), methods=['GET'])

    # 请求参数 + 返回值写进 bridge.log（地图文件响应只记大小，避免刷屏）
    install_api_logging(app)
    return app


app = create_app()
