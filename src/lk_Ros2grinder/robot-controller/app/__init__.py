import os
from fastapi import FastAPI, Request, HTTPException
from fastapi.exceptions import RequestValidationError

# 集中配置从 config.py 读取
from app.config import SERVER_PORT, SERVER_HOST
from sbkit.ros import APP_VERSION, DATA_DIR, MAP_SAVE_DIR, LOG_DIR, ROS_LOG_DIR
from sbkit.web import (
    ReadinessRegistry,
    create_health_router,
    create_observability_router,
    install_runtime_probes,
)

# lifespan 在 app/lifespan.py 中定义
app = FastAPI(title="ROS2 Robot Controller", version="1.0.0")
readiness = ReadinessRegistry(version=APP_VERSION)
install_runtime_probes(
    readiness,
    enable_ros=True,
    enable_mqtt=False,
    enable_db=True,
)
app.state.readiness = readiness

# ── 目录初始化（优先用环境变量，否则用 config.yaml 的默认值）──
PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

os.makedirs(DATA_DIR, exist_ok=True)
os.makedirs(MAP_SAVE_DIR, exist_ok=True)
os.makedirs(LOG_DIR, exist_ok=True)
os.makedirs(ROS_LOG_DIR, exist_ok=True)

for _dir in [DATA_DIR, MAP_SAVE_DIR, LOG_DIR, ROS_LOG_DIR]:
    try:
        os.chmod(_dir, 0o2777)
    except OSError:
        pass


# 注: ROS 环境 (ROS_DISTRO / 各 setup.bash) 由 start.sh 在 shell 侧导出,
# 后端进程不再重复定义这些常量 (原 ROS_SETUP/WORKSPACE_SETUP/CHASSIS_SETUP 零引用且路径已过时)


# ══════════════════════════════════════════════════════════
#  崩溃 / 未处理错误上报 — 尽早安装，覆盖后续导入与 lifespan 启动期的异常
#  钩子: 主线程 / 子线程 / unraisable / asyncio(在 lifespan 绑定循环) / 硬崩溃 faulthandler
# ══════════════════════════════════════════════════════════
from sbkit.web.crash_reporter import crash_reporter as _crash_reporter

_crash_reporter.install()


# ══════════════════════════════════════════════════════════
#  全局异常处理器 — 委托 GlobalExceptionHandler 处理
# ══════════════════════════════════════════════════════════
from app.utils import GlobalExceptionHandler as _exc_handler

@app.exception_handler(RequestValidationError)
async def _validation_handler(request: Request, exc: RequestValidationError):
    return await _exc_handler.handle(request, exc)

@app.exception_handler(HTTPException)
async def _http_handler(request: Request, exc: HTTPException):
    return await _exc_handler.handle(request, exc)

@app.exception_handler(Exception)
async def _global_handler(request: Request, exc: Exception):
    return await _exc_handler.handle(request, exc)


# ══════════════════════════════════════════════════════════
#  中间件
# ══════════════════════════════════════════════════════════
from app.utils import unify_response_middleware


# ── 注册中间件 ──
app.middleware("http")(unify_response_middleware)
app.include_router(create_health_router(readiness))
app.include_router(create_observability_router(readiness))

# ── 注册 lifespan（ROS/DB/MQTT 启停） ──
from app.lifespan import lifespan as _lifespan
app.router.lifespan_context = _lifespan
