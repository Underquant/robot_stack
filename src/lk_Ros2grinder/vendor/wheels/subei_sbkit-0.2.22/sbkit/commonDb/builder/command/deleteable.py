"""删除构建器 — 参考 SqlSugar 风格，支持条件删除和批量删除

用法:
    # 条件删除
    db().Deleteable(UserEntity).Where(lambda e: e.status == 0).ExecuteCommand()

    # 按主键删除
    db().Deleteable(UserEntity).In(1, 2, 3).ExecuteCommand()

    # 组合条件
    db().Deleteable(UserEntity)\\
        .Where(lambda e: e.role == 0)\\
        .WhereLike(lambda e: e.nickname, '%test%')\\
        .ExecuteCommand()

    # 判断是否删除成功
    db().Deleteable(UserEntity).Where(...).ExecuteCommandHasChange()
"""

import logging
from typing import Type, Dict, Any, Optional, List, Callable, Union

logger = logging.getLogger(__name__)

from ..where_builder import WhereBuilder
from .._base import BaseBuilder


class Deleteable(BaseBuilder):
    def __init__(self, entity_class: Type = None, db_instance=None):
        super().__init__(entity_class, db_instance)
        self._table_name = None
        self._data = None
        self._where_builder = WhereBuilder(entity_class)
        self._where_columns = []
        self._in_values = []

    @property
    def _where_clauses(self):
        return self._where_builder.where_clauses

    @property
    def _where_values(self):
        return self._where_builder.where_values

    def AS(self, table_name: str) -> 'Deleteable':
        """设置表别名"""
        self._table_name = table_name
        return self

    def Where(self, condition: Union[Callable, dict]) -> 'Deleteable':
        """删除条件 — 支持 Lambda 和字典"""
        self._where_builder.Where(condition)
        return self

    def WhereLike(self, field_expr: Callable, pattern: str) -> 'Deleteable':
        self._where_builder.WhereLike(field_expr, pattern)
        return self

    def WhereNotLike(self, field_expr: Callable, pattern: str) -> 'Deleteable':
        self._where_builder.WhereNotLike(field_expr, pattern)
        return self

    def WhereIn(self, field_expr: Callable, values: List[Any]) -> 'Deleteable':
        self._where_builder.WhereIn(field_expr, values)
        return self

    def WhereNotIn(self, field_expr: Callable, values: List[Any]) -> 'Deleteable':
        self._where_builder.WhereNotIn(field_expr, values)
        return self

    def WhereBetween(self, field_expr: Callable, start: Any, end: Any) -> 'Deleteable':
        self._where_builder.WhereBetween(field_expr, start, end)
        return self

    def WhereIsNull(self, field_expr: Callable) -> 'Deleteable':
        self._where_builder.WhereIsNull(field_expr)
        return self

    def WhereIsNotNull(self, field_expr: Callable) -> 'Deleteable':
        self._where_builder.WhereIsNotNull(field_expr)
        return self

    def OrWhere(self, *conditions: Callable) -> 'Deleteable':
        self._where_builder.OrWhere(*conditions)
        return self

    def WhereColumns(self, *columns) -> 'Deleteable':
        """指定作为条件的字段名"""
        self._where_columns.extend(columns)
        return self

    def In(self, *values) -> 'Deleteable':
        """按主键批量删除 — 等价于 WHERE pk IN (...)"""
        for v in values:
            if isinstance(v, (list, tuple)):
                self._in_values.extend(v)
            else:
                self._in_values.append(v)
        return self

    def ExecuteCommand(self, db_instance=None) -> int:
        """执行删除 — 返回影响行数"""
        _db = self._resolve_db(db_instance)
        from ...core.base import get_entity_columns

        if not self._entity_class:
            return 0

        table_name = self._table_name or getattr(self._entity_class, '_table_name', self._entity_class.__name__)
        columns = get_entity_columns(self._entity_class)
        self._where_builder._columns = columns

        pk_col = None
        for field_name, col_info in columns.items():
            if col_info['primary_key']:
                pk_col = col_info['column_name']
                break

        if not pk_col and self._where_columns:
            for col in self._where_columns:
                if col in columns:
                    pk_col = columns[col]['column_name']
                    break

        sql = f"DELETE FROM {table_name}"

        if self._in_values:
            if pk_col:
                placeholders = ', '.join(['?'] * len(self._in_values))
                sql += f" WHERE {pk_col} IN ({placeholders})"
                values = self._in_values
            else:
                return 0
        elif self._where_clauses:
            sql += " WHERE " + " AND ".join(self._where_clauses)
            values = self._where_values
        else:
            return 0

        try:
            with _db.db_lock:
                cursor = _db._conn.cursor()
                cursor.execute(sql, values)
                _db._conn.commit()
                return cursor.rowcount
        except Exception as e:
            logger.error(f"Delete error: {e}")
            _db._conn.rollback()
            return 0

    def ExecuteCommandHasChange(self, db_instance=None) -> bool:
        """执行删除 — 返回是否影响行数 > 0"""
        return self.ExecuteCommand(db_instance) > 0

    def _get_columns(self) -> Dict[str, dict]:
        from ...core.base import get_entity_columns
        if self._entity_class:
            return get_entity_columns(self._entity_class)
        return {}


def DeleteableBuilder(entity_class: Type = None, db_instance=None) -> Deleteable:
    return Deleteable(entity_class, db_instance)
