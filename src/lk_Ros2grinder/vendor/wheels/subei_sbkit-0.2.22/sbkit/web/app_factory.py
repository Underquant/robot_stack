"""应用工厂 —— `create_app()` 返回装配好中间件与异常处理的 FastAPI 实例

原 `Ros2/robot-controller/app/__init__.py` 是**模块级副作用**（建目录 / 装崩溃上报 /
注册中间件 / 绑 lifespan），本库把这些全部移入工厂：`import sbkit.web` 不建目录、
不改全局钩子、不读配置。

关键约定：
- `install_crash_reporter` 默认 `False`：崩溃上报会改全局钩子，属部署策略，由上层显式开启。
- 目录初始化「按需」：仅在 `enable_db` 为真时创建数据 / 地图 / 日志目录。
- lifespan 由 `enable_ros` / `enable_mqtt` / `enable_db` 三个开关决定启停哪些子系统。
- 库内不含业务路由：业务路由由上层经 `register_routers()` 注入。
"""

import os
from typing import Optional

from fastapi import FastAPI, HTTPException, Request
from fastapi.exceptions import RequestValidationError

from ..common.api.response import unify_response_middleware
from .api import install_index_route, install_redirect_middleware, router
from .exceptions import GlobalExceptionHandler
from .lifespan import make_lifespan
from .observability import create_observability_router
from .readiness import (
    ReadinessRegistry,
    create_health_router,
    install_runtime_probes,
)
from .settings import WebSettings
from .ws import register_ws


def create_app(*, settings: Optional[WebSettings] = None, enable_ros: bool = True,
               enable_mqtt: bool = True, enable_db: bool = True,
               install_crash_reporter: bool = False,
               readiness: Optional[ReadinessRegistry] = None) -> FastAPI:
    """构建 FastAPI 应用实例。

    Args:
        settings: Web 骨架设置（`host` / `port` / `title` / `version` / `cors_origins`）；
            为 `None` 时用 `WebSettings()` 的默认值。
        enable_ros: lifespan 中是否启动 ROS（executor / 节点守护 / 状态广播）。
        enable_mqtt: lifespan 中是否启停 MQTT 服务。
        enable_db: lifespan 中是否初始化数据库，并创建数据 / 地图 / 日志目录。
        install_crash_reporter: 是否安装崩溃上报全局钩子（默认 `False`）。
    """
    settings = settings or WebSettings()

    app = FastAPI(title=settings.title, version=settings.version)
    readiness = readiness or ReadinessRegistry(version=settings.version)
    install_runtime_probes(
        readiness,
        enable_ros=enable_ros,
        enable_mqtt=enable_mqtt,
        enable_db=enable_db,
    )
    app.state.readiness = readiness

    # ── 目录初始化（按需；导入期不做）──
    if enable_db:
        from ..ros.config import DATA_DIR, LOG_DIR, MAP_SAVE_DIR, ROS_LOG_DIR

        for _dir in (DATA_DIR, MAP_SAVE_DIR, LOG_DIR, ROS_LOG_DIR):
            os.makedirs(_dir, exist_ok=True)
            try:
                os.chmod(_dir, 0o2777)
            except OSError:
                pass

    # ── 崩溃 / 未处理错误上报（部署策略，默认关闭）──
    if install_crash_reporter:
        from .crash_reporter import crash_reporter

        crash_reporter.install()

    # ── 全局异常处理器 — 委托 GlobalExceptionHandler 处理 ──
    @app.exception_handler(RequestValidationError)
    async def _validation_handler(request: Request, exc: RequestValidationError):
        return await GlobalExceptionHandler.handle(request, exc)

    @app.exception_handler(HTTPException)
    async def _http_handler(request: Request, exc: HTTPException):
        return await GlobalExceptionHandler.handle(request, exc)

    @app.exception_handler(Exception)
    async def _global_handler(request: Request, exc: Exception):
        return await GlobalExceptionHandler.handle(request, exc)

    # ── 中间件 ──
    app.middleware("http")(unify_response_middleware)
    install_redirect_middleware(app)

    # ── 路由：骨架自检端点 + 根路由 + WebSocket ──
    app.include_router(router)
    app.include_router(create_health_router(readiness))
    app.include_router(create_observability_router(readiness))
    install_index_route(app, settings.title)
    register_ws(app)

    # ── 注册 lifespan（ROS / MQTT / DB 启停）──
    app.router.lifespan_context = make_lifespan(
        enable_ros=enable_ros, enable_mqtt=enable_mqtt, enable_db=enable_db,
    )

    return app
