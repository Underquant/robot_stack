"""API 路由注册入口 —— 307 旧路径重定向 + 骨架自检端点 + 根路由

源：`Ros2/robot-controller/app/routes/api.py`。

差异：
- 原文件在模块级 import 全部业务路由（27 个）并 `app.include_router(...)`，且直接
  引用模块级 `app` 单例。本库不含任何业务路由，注册动作全部改为函数，由
  `create_app()` 在装配阶段调用；业务路由由上层经 `register_routers()` 传入。
- 原 `/api/v1/ros/status`、`/api/v1/ros/restart` 依赖 ROS 生命周期与登录态，属业务，出库。
- 新增骨架自检端点 `/api/v1/health`（验收 A2），不依赖 ROS / MQTT / DB。
"""

from fastapi import APIRouter, FastAPI, Request
from fastapi.responses import RedirectResponse

from ..common import ok_result
from ..ros import APP_VERSION

router = APIRouter(prefix="/api/v1")


# ── 旧路径兼容重定向 ──────────────────────────────────────────────
# 使用 middleware 而非通配路由，避免重定向目的地 /api/v1/... 被再次捕获，
# 从而导致无限重定向循环。同时使用 307 保留原始 HTTP 方法（如 POST）。


def install_redirect_middleware(app: FastAPI,
                                old_prefix: str = "/api/",
                                new_prefix: str = "/api/v1/") -> None:
    """注册旧路径兼容重定向（307 保留原始方法）"""

    @app.middleware("http")
    async def api_old_path_redirect(request: Request, call_next):
        path = request.url.path
        # 仅重定向 /api/xxx 但排除 /api/v1/xxx 和 /api/ws/xxx
        if path.startswith(old_prefix) and not path.startswith(new_prefix) and not path.startswith("/api/ws/"):
            new_path = new_prefix + path[len(old_prefix):]
            query = request.url.query
            url = f"{new_path}?{query}" if query else new_path
            return RedirectResponse(url=url, status_code=307)  # 307 保留 POST 等方法
        return await call_next(request)


def install_index_route(app: FastAPI, title: str) -> None:
    """注册根路由（服务标识），标题由调用方注入的 `WebSettings.title` 决定"""

    @app.get("/")
    async def get_index():
        return {"service": title, "api": "/api/v1", "docs": "/docs"}


@router.get("/health")
async def health():
    """骨架健康检查 —— 不依赖 ROS / MQTT / DB，用于 A2 验收与容器探针。"""
    return ok_result({"status": "ok", "version": APP_VERSION})


def register_routers(app: FastAPI, routers: list) -> None:
    """注册上层工程传入的业务路由列表。

    库内不含任何业务路由；调用方在拿到 `create_app()` 的应用实例后，
    传入自己的路由列表（`app.include_router(...)` 语义）即可完成业务装配。
    """
    for r in routers:
        app.include_router(r)
