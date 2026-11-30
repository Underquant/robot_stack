"""业务模块插件注册表 —— 机型差异的第二个出口（与 config 相对）。

库内不注册任何模块；由上层工程在启动时 register_module(name, impl)。
"""

from typing import Any, Callable, Dict, List

_modules: Dict[str, Any] = {}


def register_module(name: str, impl: Any) -> None:
    """注册一个业务模块实现。同名重复注册直接抛错（fail-fast）。"""
    key = str(name).strip().lower()
    if not key:
        raise ValueError("模块名不能为空")
    if key in _modules:
        raise RuntimeError(f"模块重复注册：{key}")
    _modules[key] = impl


def get_module(name: str) -> Any:
    """取模块实现；未注册返回 None。"""
    return _modules.get(str(name).strip().lower())


def enabled_modules() -> List[str]:
    """已注册模块名（稳定排序，便于比对与日志）。"""
    return sorted(_modules)


def all_modules() -> Dict[str, Any]:
    """已注册模块的浅拷贝快照。"""
    return dict(_modules)


def clear_modules() -> None:
    """清空注册表（测试与热切换回滚用）。"""
    _modules.clear()
