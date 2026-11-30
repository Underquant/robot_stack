"""sbkit.web — FastAPI 工程骨架

职责 / 对外接口 / 依赖 / 同源 / 已知差异 见同目录 `README.md`。

`import sbkit.web` 无任何文件系统或全局钩子副作用：建目录、装崩溃上报、注册中间件
与 lifespan 全部发生在 `create_app()` 被调用时。
"""

from .api import (
    install_index_route,
    install_redirect_middleware,
    register_routers,
)
from .app_factory import create_app
from .crash_reporter import CrashReporter, crash_reporter
from .exceptions import AppError, AppErrorCode, GlobalExceptionHandler
from .lifespan import lifespan, make_lifespan
from .operation_log import (
    OperationLogger,
    log_error,
    log_error_async,
    log_operation,
    log_operation_async,
)
from .observability import (
    collect_runtime_metrics,
    create_observability_router,
    render_prometheus,
)
from .readiness import (
    ProbeResult,
    ReadinessReport,
    ReadinessRegistry,
    create_health_router,
    install_runtime_probes,
)
from .selfcheck import (
    clear_selfcheck_extensions,
    register_sensor_nodes,
    run_selfcheck,
    set_chassis_serial_check,
    set_lidar_iface_provider,
    set_selfcheck_state_sink,
    set_task_id_provider,
)
from .selfcheck_repair import run_repair
from .settings import WebSettings, from_config
from .ws import (
    WsAction,
    WsResponder,
    broadcast_status,
    clear_task_provider,
    collect_task,
    dispatch,
    register_ws,
    set_task_provider,
)

__all__ = [
    # 工厂与设置
    'create_app', 'WebSettings', 'from_config',
    # 异常与日志
    'GlobalExceptionHandler', 'AppError', 'AppErrorCode',
    'OperationLogger', 'log_operation', 'log_operation_async',
    'log_error', 'log_error_async',
    # 路由装配
    'register_routers', 'install_redirect_middleware', 'install_index_route',
    # WebSocket
    'register_ws', 'WsAction', 'WsResponder', 'dispatch', 'broadcast_status',
    'set_task_provider', 'clear_task_provider', 'collect_task',
    # 自检 / 生命周期 / 崩溃上报
    'run_selfcheck', 'run_repair', 'make_lifespan', 'lifespan',
    'register_sensor_nodes', 'set_chassis_serial_check',
    'set_lidar_iface_provider', 'set_task_id_provider',
    'set_selfcheck_state_sink', 'clear_selfcheck_extensions',
    'CrashReporter', 'crash_reporter',
    'ProbeResult', 'ReadinessReport', 'ReadinessRegistry',
    'create_health_router', 'install_runtime_probes',
    'collect_runtime_metrics', 'create_observability_router',
    'render_prometheus', 'create_diagnostic_bundle', 'redact', 'redact_text',
]

_BUNDLE_EXPORTS = {
    'create_diagnostic_bundle',
    'redact',
    'redact_text',
}


def __getattr__(name):
    if name in _BUNDLE_EXPORTS:
        from . import diagnostics_bundle

        value = getattr(diagnostics_bundle, name)
        globals()[name] = value
        return value
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
