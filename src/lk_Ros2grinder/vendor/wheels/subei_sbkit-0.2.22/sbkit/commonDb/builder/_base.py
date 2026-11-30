"""构建器公共基类 — 消除 _resolve_field / _resolve_db / _get_column_name 重复"""

from typing import Type, Dict, Any, Optional, List


class BaseBuilder:
    """所有构建器的公共基类

    提供:
        - _resolve_db(db_instance)     → 解析 db() 实例
        - _resolve_field(field_expr)   → Lambda → Python 字段名
        - _get_column_name(field_name) → Python 字段名 → 数据库列名
        - _resolve_group_item(expr)    → GroupBy 项 → SQL 片段
    """

    def __init__(self, entity_class: Type = None, db_instance=None):
        self._entity_class = entity_class
        self._db = db_instance
        self._columns: Dict[str, dict] = {}

    def _resolve_db(self, db_instance):
        """解析 db() 实例：优先使用传入的，否则用构造时保存的"""
        return db_instance if db_instance is not None else self._db

    def _get_column_name(self, field_name: str) -> str:
        """Python 字段名 → 数据库列名（无映射时原样返回）"""
        if field_name and self._columns and field_name in self._columns:
            return self._columns[field_name]['column_name']
        return field_name

    def _resolve_field(self, field_expr) -> Optional[str]:
        """解析 Lambda 表达式 → Python 字段名（使用 FakeEntity）

        支持:
            - lambda e: e.username     → "username"
            - lambda e: "field_name"   → "field_name"
            - "plain_string"           → "plain_string"
            - None                     → None
        """
        if field_expr is None:
            return None
        if not callable(field_expr):
            return str(field_expr) if field_expr else None
        if not self._entity_class:
            return None
        from .where_builder import FakeEntity, ColumnProxy
        fake = FakeEntity(self._entity_class)
        try:
            result = field_expr(fake)
        except Exception:
            return None
        if isinstance(result, ColumnProxy):
            return result._field_name
        if isinstance(result, str):
            return result
        return None

    def _resolve_group_item(self, expr) -> Optional[str]:
        """解析 GroupBy 项 → SQL 片段（字段名或 SQL 函数）"""
        if expr is None:
            return None
        if not callable(expr):
            return self._get_column_name(str(expr))
        if not self._entity_class:
            return None
        from .where_builder import FakeEntity, ColumnProxy
        from .query.sql_func import SqlFuncResult
        fake = FakeEntity(self._entity_class)
        try:
            result = expr(fake)
        except Exception:
            return None
        if isinstance(result, SqlFuncResult):
            return result.sql_fragment
        if isinstance(result, ColumnProxy):
            return self._get_column_name(result._field_name)
        if isinstance(result, str):
            return self._get_column_name(result)
        return None

    def _load_columns(self):
        """延迟加载字段元数据"""
        if not self._columns and self._entity_class:
            from ..core.base import get_entity_columns
            self._columns = get_entity_columns(self._entity_class)
