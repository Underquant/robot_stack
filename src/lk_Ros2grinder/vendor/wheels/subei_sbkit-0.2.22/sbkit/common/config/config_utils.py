"""配置读取工具 — 优先读取 config.yaml，环境变量可覆盖。

配置文件可以按默认目录发现，也可以由调用方通过 ``set_config_file()`` 或
``SBKIT_CONFIG_FILE`` 显式指定。读取结果按进程缓存；``reload_config()``
用于热更新。YAML 语法错误或根节点不是映射时直接抛 ``ConfigError``，避免
配置写坏后悄悄回落默认值。
"""

from __future__ import annotations

import math
import os
import threading
import typing as t
from collections.abc import Mapping

try:
    import yaml
except ImportError:
    yaml = None

_CONFIG: dict | None = None
_CONFIG_PATH: str | None = None
_CONFIG_FILE_OVERRIDE: str | None = None
_CONFIG_LOCK = threading.RLock()
CONFIG_FILE_ENV = "SBKIT_CONFIG_FILE"

# ── 工程根：可由调用方注入（库内不做目录自举，避免进驻上层工程后路径错位）──
_PROJECT_ROOT_OVERRIDE: str | None = None


class ConfigError(ValueError):
    """配置文件无法解析或结构不合法。"""


def reset_config_cache() -> None:
    """清空进程内配置缓存；不会清除显式配置文件路径。"""

    global _CONFIG, _CONFIG_PATH
    with _CONFIG_LOCK:
        _CONFIG = None
        _CONFIG_PATH = None


def set_config_file(path: str | None) -> None:
    """显式指定配置文件，并清空旧缓存。

    相对路径按调用时的当前工作目录解析。传 ``None`` 或空串恢复自动发现。
    """

    global _CONFIG_FILE_OVERRIDE
    with _CONFIG_LOCK:
        _CONFIG_FILE_OVERRIDE = os.path.abspath(path) if path else None
        reset_config_cache()


def current_config_path() -> str | None:
    """返回当前已加载的配置文件路径；未加载或未找到配置时返回 ``None``。"""

    with _CONFIG_LOCK:
        return _CONFIG_PATH


def set_project_root(path: str) -> None:
    """由调用方注入工程根目录（用于解析 config.yaml 与相对路径配置）。"""

    global _PROJECT_ROOT_OVERRIDE
    normalized = os.path.abspath(path) if path else None
    with _CONFIG_LOCK:
        if normalized != _PROJECT_ROOT_OVERRIDE:
            _PROJECT_ROOT_OVERRIDE = normalized
            reset_config_cache()


def get_project_root() -> str:
    """取工程根：优先用注入值；未注入时回退到本文件向上 3 层（库内自测用）。"""

    if _PROJECT_ROOT_OVERRIDE:
        return _PROJECT_ROOT_OVERRIDE
    return os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def _find_config_path() -> str | None:
    """查找配置文件路径（项目 config/ 目录下的 config.yaml）。"""

    if _CONFIG_FILE_OVERRIDE:
        return _CONFIG_FILE_OVERRIDE

    env_path = os.environ.get(CONFIG_FILE_ENV, "").strip()
    if env_path:
        return os.path.abspath(env_path)

    root = get_project_root()
    candidates = [
        os.path.join(root, "config", "config.yaml"),
        os.path.join(os.path.dirname(root), "config", "config.yaml"),
        "./config/config.yaml",
        "../config/config.yaml",
    ]
    for path in candidates:
        if os.path.isfile(path):
            return os.path.abspath(path)
    return None


def read_config_file(path: str) -> dict:
    """严格读取一个 YAML 配置文件，不修改进程缓存。

    文件不存在、无读取权限等 I/O 错误按原异常上抛；YAML 解析失败或根节点
    不是映射时抛 ``ConfigError``。
    """

    if yaml is None:
        raise ConfigError("PyYAML is required to read configuration files")
    try:
        with open(path, "r", encoding="utf-8") as handle:
            data = yaml.safe_load(handle)
    except yaml.YAMLError as exc:
        raise ConfigError(f"invalid YAML configuration: {path}") from exc

    if data is None:
        return {}
    if not isinstance(data, Mapping):
        raise ConfigError(
            f"configuration root must be a mapping: {path} "
            f"(got {type(data).__name__})"
        )
    return dict(data)


def _load_config() -> dict:
    """加载配置；成功结果在进程内缓存，读取失败不会替换旧缓存。"""

    global _CONFIG, _CONFIG_PATH
    with _CONFIG_LOCK:
        if _CONFIG is not None:
            return _CONFIG

        path = _find_config_path()
        if path is None:
            _CONFIG = {}
            _CONFIG_PATH = None
            return _CONFIG

        data = read_config_file(path)
        _CONFIG = data
        _CONFIG_PATH = path
        return _CONFIG


def reload_config() -> dict:
    """重新读取当前配置文件并更新缓存。

    解析失败时异常上抛，且保留上一次成功的缓存，调用方可在修复文件后再次重载。
    """

    global _CONFIG, _CONFIG_PATH
    with _CONFIG_LOCK:
        previous = _CONFIG
        previous_path = _CONFIG_PATH
        reset_config_cache()
        try:
            return _load_config()
        except Exception:
            _CONFIG = previous
            _CONFIG_PATH = previous_path
            raise


def _lookup_config(config: Mapping, key: str) -> tuple[bool, t.Any]:
    """先按字面键查找（兼容键名本身带点），再按点分路径查嵌套映射。"""

    if key in config:
        return True, config[key]
    if "." not in key:
        return False, None

    current: t.Any = config
    for part in key.split("."):
        if not isinstance(current, Mapping) or part not in current:
            return False, None
        current = current[part]
    return True, current


def _get_config_value(key: str, default: t.Any = None, env_var: str | None = None) -> t.Any:
    if env_var and env_var in os.environ:
        return os.environ[env_var]
    config = _load_config()
    found, value = _lookup_config(config, key)
    return value if found else default


def get_config(key: str, default=None, env_var: str | None = None) -> t.Any:
    """获取配置值。

    优先级：环境变量 > config.yaml > 默认值。``key`` 支持 ``section.item``
    形式的嵌套路径；若配置中存在同名点号字面键，则优先返回字面键。
    """

    return _get_config_value(key, default, env_var)


def get_config_int(key: str, default: int = 0, env_var: str | None = None) -> int:
    """获取整数配置；非法值回落默认值。"""

    value = get_config(key, default, env_var)
    try:
        return int(value)
    except (ValueError, TypeError, OverflowError):
        return default


def get_config_float(
    key: str,
    default: float = 0.0,
    env_var: str | None = None,
) -> float:
    """获取浮点配置；非法值回落默认值。"""

    value = get_config(key, default, env_var)
    try:
        number = float(value)
    except (ValueError, TypeError, OverflowError):
        return default
    return number if math.isfinite(number) else default


def get_config_path(key: str, default: str = "", env_var: str | None = None) -> str:
    """获取路径配置（处理相对路径）"""

    value = get_config(key, default, env_var)
    if not value:
        value = default
    if value and not os.path.isabs(value):
        return os.path.join(get_project_root(), value)
    # Windows 开发机：配置文件里的 Linux 绝对路径（/home/... /opt/...）不可用，
    # 回退到项目本地默认目录，避免在盘符根目录乱建目录（机器人 Linux 不受影响）
    if os.name == "nt" and value and value.startswith("/") and not value.startswith("//"):
        if value != os.path.abspath(value):
            return os.path.join(get_project_root(), default) if default else value
    return value


def get_config_path_relative(
    key: str,
    base_path: str,
    default: str = "",
    env_var: str | None = None,
) -> str:
    """获取路径配置（相对于指定基准路径）"""

    value = get_config(key, default, env_var)
    if value and not os.path.isabs(value):
        return os.path.join(base_path, value)
    return value


def get_config_bool(
    key: str,
    default: bool = False,
    env_var: str | None = None,
) -> bool:
    """获取布尔配置。

    支持的真值：true/True/1/yes/on；假值：false/False/0/no/off。
    """

    raw = get_config(key, default, env_var)
    if isinstance(raw, bool):
        return raw
    if isinstance(raw, int):
        return raw != 0
    if isinstance(raw, float):
        return math.isfinite(raw) and raw != 0
    if isinstance(raw, str):
        normalized = raw.strip().lower()
        if normalized in ("true", "1", "yes", "on"):
            return True
        if normalized in ("false", "0", "no", "off"):
            return False
    return default


__all__ = [
    "CONFIG_FILE_ENV",
    "ConfigError",
    "current_config_path",
    "get_config",
    "get_config_bool",
    "get_config_float",
    "get_config_int",
    "get_config_path",
    "get_config_path_relative",
    "get_project_root",
    "read_config_file",
    "reload_config",
    "reset_config_cache",
    "set_config_file",
    "set_project_root",
]
