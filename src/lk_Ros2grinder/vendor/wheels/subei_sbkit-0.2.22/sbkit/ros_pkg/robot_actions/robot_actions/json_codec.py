"""ROS2 包内共用的 JSON 编解码工具。"""

from __future__ import annotations

import json
from typing import Any


def loads_object(raw: Any, default: dict | None = None) -> dict:
    """解析 JSON 对象；空值、非法内容或非对象结果返回默认字典。"""

    fallback = {} if default is None else default
    if isinstance(raw, dict):
        return raw
    if raw is None:
        return fallback
    try:
        value = json.loads(str(raw or "{}"))
    except (TypeError, ValueError, UnicodeError):
        return fallback
    return value if isinstance(value, dict) else fallback


def read_json_file(path: str, default: Any = None) -> Any:
    """读取 JSON 文件；文件缺失、权限错误或内容非法时返回默认值。"""

    try:
        with open(path, "r", encoding="utf-8") as handle:
            return json.load(handle)
    except (OSError, TypeError, ValueError, UnicodeError):
        return default


def dumps_json(value: Any, *, indent: int | None = None) -> str:
    """统一 JSON 序列化口径。"""

    return json.dumps(value, ensure_ascii=False, indent=indent)


__all__ = ["dumps_json", "loads_object", "read_json_file"]
