"""RRPC 注册表 —— 云端指令的唯一入口分派。

库内不注册任何业务 handler；由上层工程在启动时 register(name, handler)。
同名重复注册直接抛错（fail-fast：同名 action 会让分派结果不可预期）。
"""

from typing import Any, Callable, Dict, List

_handlers: Dict[str, Callable] = {}


def register(name: str, handler: Callable) -> None:
    """注册一个 RRPC handler。`name` 为协议 action 名。"""
    key = str(name).strip()
    if not key:
        raise ValueError("RRPC action 名不能为空")
    if key in _handlers:
        raise RuntimeError(f"RRPC action 重复注册：{key}")
    _handlers[key] = handler


def get(name: str) -> Callable:
    """取 handler；未注册返回 None（由 dispatch 决定如何应答）。"""
    return _handlers.get(str(name).strip())


def names() -> List[str]:
    """已注册 action 名（稳定排序）。"""
    return sorted(_handlers)


def snapshot() -> Dict[str, Any]:
    """当前注册表的浅拷贝（供 subscribeList 能力清单派生）。"""
    return dict(_handlers)


def clear() -> None:
    """清空注册表（测试用）。"""
    _handlers.clear()
