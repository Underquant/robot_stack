"""速贝通用工具包 — 日志、认证、响应格式、配置工具、JSON / 时间 / 后台任务工具

导入代价约定：本包**不得**在顶层 import 重型第三方（fastapi / paho / openai 等）。
`auth` 依赖 fastapi 的 `Depends` / `HTTPBearer`（默认值在运行期求值，必须真实导入），
故改为模块级 `__getattr__` 惰性加载 —— 只用 `log` / `get_config` 的脚本（deploy 工具、
车机小工具、单测）不会被拖着拉起整个 FastAPI 栈。
"""

from . import api as _api
from . import config as _config
from . import io as _io
from . import network as _network
from . import resilience as _resilience
from . import runtime as _runtime
from . import schema as _schema

_COMMON_DOMAINS = (
    _api,
    _config,
    _io,
    _network,
    _resilience,
    _runtime,
    _schema,
)

__all__ = [name for domain in _COMMON_DOMAINS for name in domain.__all__]


def __getattr__(name: str):
    """Delegate optional exports to the domain package that owns them."""

    for domain in _COMMON_DOMAINS:
        if name not in domain.__all__:
            continue
        value = getattr(domain, name)
        globals()[name] = value
        return value
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


def __dir__():
    return sorted(set(globals()) | set(__all__))
