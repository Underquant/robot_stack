"""序列化模块 - 提供数据库值的序列化和反序列化"""

import json
from datetime import datetime
from typing import Any, Dict


def serialize_value(value: Any, col_info: dict) -> Any:
    """序列化值 - 将 Python 对象转换为数据库存储格式"""
    if value is None:
        return None

    col_type = col_info['column_type'].upper()

    if col_type == "TEXT":
        if isinstance(value, (dict, list)):
            return json.dumps(value, ensure_ascii=False)
        return str(value)
    elif col_type in ("INTEGER", "BIGINT"):
        return int(value)
    elif col_type == "REAL":
        return float(value)
    elif "TIMESTAMP" in col_type:
        if isinstance(value, datetime):
            return value.strftime('%Y-%m-%d %H:%M:%S')
        return value

    return value


def deserialize_value(value: Any, col_info: dict) -> Any:
    """反序列化值 - 将数据库值转换为 Python 对象（与 serialize_value 对称）"""
    if value is None:
        return None

    col_type = col_info['column_type'].upper()

    if col_type in ("INTEGER", "BIGINT"):
        return int(value)
    elif col_type == "REAL":
        return float(value)
    elif col_type == "TEXT":
        if isinstance(value, str):
            stripped = value.strip()
            if stripped.startswith(('{', '[')):
                try:
                    return json.loads(value)
                except json.JSONDecodeError:
                    return value
        return value
    elif "TIMESTAMP" in col_type:
        if isinstance(value, str):
            try:
                return datetime.strptime(value, '%Y-%m-%d %H:%M:%S')
            except (ValueError, TypeError):
                return value
        return value

    return value


def row_to_entity(row: Dict[str, Any], entity_class, columns: Dict[str, dict]) -> Any:
    """将行数据转换为实体对象"""
    entity = entity_class()
    for field_name, col_info in columns.items():
        col_name = col_info['column_name']
        if col_name in row:
            value = deserialize_value(row[col_name], col_info)
            setattr(entity, field_name, value)
    return entity