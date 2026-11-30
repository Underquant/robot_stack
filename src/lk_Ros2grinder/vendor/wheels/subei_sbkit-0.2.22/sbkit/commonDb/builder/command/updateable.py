"""更新构建器 — 参考 SqlSugar 风格，支持单条更新和批量更新

用法:
    # 实体更新（自动按主键）
    user.nickname = '新昵称'
    db().Updateable(user).ExecuteCommand()

    # 条件更新
    db().Updateable(UserEntity).Where(lambda e: e.status == 1).SetColumns(
        status=0
    ).ExecuteCommand()

    # 限制字段（Lambda 方式，IDE 可检查字段名）
    db().Updateable(user).UpdateColumns(lambda e: e.nickname).ExecuteCommand()
    db().Updateable(user).IgnoreColumns(lambda e: e.password_hash).ExecuteCommand()
"""

import logging
from typing import Type, Dict, Any, Optional, List, Callable, Union

logger = logging.getLogger(__name__)

from ..where_builder import WhereBuilder
from .._base import BaseBuilder


class Updateable(BaseBuilder):
    def __init__(self, data, entity_class: Type = None, db_instance=None):
        super().__init__(entity_class, db_instance)
        self._data = data
        self._table_name = None
        self._ignore_columns = []
        self._update_columns = []
        self._ignore_null = False
        self._where_builder = WhereBuilder(entity_class)
        self._where_columns = []
        self._set_columns = {}  # {column_name: value} 来自 SetColumns

    @property
    def _where_clauses(self):
        return self._where_builder.where_clauses

    @property
    def _where_values(self):
        return self._where_builder.where_values

    def AS(self, table_name: str) -> 'Updateable':
        self._table_name = table_name
        return self

    def IgnoreColumns(self, *columns, ignoreAllNullColumns: bool = False) -> 'Updateable':
        for col in columns:
            self._ignore_columns.append(self._resolve_field(col))
        self._ignore_null = ignoreAllNullColumns
        return self

    def UpdateColumns(self, *columns) -> 'Updateable':
        # _entity_class 可能为 None（来自 db().Updateable(data)），从 data 推导
        if not self._entity_class and hasattr(self._data, '__class__'):
            self._entity_class = self._data.__class__
        for col in columns:
            self._update_columns.append(self._resolve_field(col))
        return self

    def Where(self, condition: Union[Callable, dict]) -> 'Updateable':
        self._where_builder.Where(condition)
        return self

    def WhereLike(self, field_expr: Callable, pattern: str) -> 'Updateable':
        self._where_builder.WhereLike(field_expr, pattern)
        return self

    def WhereNotLike(self, field_expr: Callable, pattern: str) -> 'Updateable':
        self._where_builder.WhereNotLike(field_expr, pattern)
        return self

    def WhereIn(self, field_expr: Callable, values: List[Any]) -> 'Updateable':
        self._where_builder.WhereIn(field_expr, values)
        return self

    def WhereNotIn(self, field_expr: Callable, values: List[Any]) -> 'Updateable':
        self._where_builder.WhereNotIn(field_expr, values)
        return self

    def WhereBetween(self, field_expr: Callable, start: Any, end: Any) -> 'Updateable':
        self._where_builder.WhereBetween(field_expr, start, end)
        return self

    def WhereIsNull(self, field_expr: Callable) -> 'Updateable':
        self._where_builder.WhereIsNull(field_expr)
        return self

    def WhereIsNotNull(self, field_expr: Callable) -> 'Updateable':
        self._where_builder.WhereIsNotNull(field_expr)
        return self

    def OrWhere(self, *conditions: Callable) -> 'Updateable':
        self._where_builder.OrWhere(*conditions)
        return self

    def WhereColumns(self, *columns) -> 'Updateable':
        self._where_columns.extend(columns)
        return self

    def SetColumns(self, **kwargs) -> 'Updateable':
        """设置更新列 — 支持条件更新

        db().Updateable(None, UserEntity).SetColumns(status=1).Where(...).ExecuteCommand()
        """
        for field_name, value in kwargs.items():
            self._set_columns[field_name] = value
        return self

    def _build_set_clause(self, columns: dict, serialize_value) -> tuple:
        """构建 SET 子句，优先使用 _set_columns，其次从 entity 读取"""
        update_fields = []
        values = []

        if self._set_columns:
            # SetColumns 模式: 用传入的 kwargs
            for field_name, value in self._set_columns.items():
                col_info = columns.get(field_name)
                if col_info:
                    update_fields.append(f"{col_info['column_name']} = ?")
                    values.append(serialize_value(value, col_info) if col_info else value)
            return update_fields, values

        entity = self._data if not isinstance(self._data, list) else None
        if entity:
            for field_name, col_info in columns.items():
                if col_info['primary_key'] or col_info['autoincrement']:
                    continue
                if field_name in self._ignore_columns:
                    continue
                if self._update_columns and field_name not in self._update_columns:
                    continue
                value = getattr(entity, field_name, None)
                if self._ignore_null and value is None:
                    continue
                update_fields.append(f"{col_info['column_name']} = ?")
                values.append(serialize_value(value, col_info))

        return update_fields, values

    def ExecuteCommand(self, db_instance=None) -> int:
        _db = self._resolve_db(db_instance)
        from ...core.base import get_entity_columns
        from ...utils.serializer import serialize_value

        if isinstance(self._data, list):
            return self._execute_batch_update(_db)

        entity = self._data
        if not self._entity_class:
            self._entity_class = entity.__class__

        table_name = self._table_name or getattr(self._entity_class, '_table_name', self._entity_class.__name__)
        columns = get_entity_columns(self._entity_class)
        self._where_builder._columns = columns

        if hasattr(entity, 'before_update') and callable(entity.before_update):
            entity.before_update()

        pk_value = None
        pk_col = None

        for field_name, col_info in columns.items():
            if col_info['primary_key']:
                pk_value = getattr(entity, field_name, None)
                pk_col = col_info['column_name']
                break

        if not pk_col:
            for col in self._where_columns:
                if col in columns:
                    pk_col = columns[col]['column_name']
                    pk_value = getattr(entity, col, None)
                    break

        if pk_value is None or pk_col is None:
            if self._where_clauses:
                pass
            else:
                return 0

        update_fields, values = self._build_set_clause(columns, serialize_value)

        if not update_fields:
            return 0

        sql = f"UPDATE {table_name} SET {', '.join(update_fields)}"

        if self._where_clauses:
            sql += " WHERE " + " AND ".join(self._where_clauses)
            values.extend(self._where_values)
        elif self._set_columns:
            pass  # 条件更新但不填 Where 时跳过（SqlSugar 同样行为）
        else:
            sql += f" WHERE {pk_col} = ?"
            values.append(pk_value)

        try:
            with _db.db_lock:
                cursor = _db._conn.cursor()
                cursor.execute(sql, values)
                _db._conn.commit()
                return cursor.rowcount
        except Exception as e:
            logger.error(f"Update error: {e}")
            _db._conn.rollback()
            return 0

    def _execute_batch_update(self, db_instance) -> int:
        if not self._data:
            return 0

        from ...core.base import get_entity_columns
        from ...utils.serializer import serialize_value

        entity_class = self._data[0].__class__ if not self._entity_class else self._entity_class
        table_name = self._table_name or getattr(entity_class, '_table_name', entity_class.__name__)
        columns = get_entity_columns(entity_class)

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

        if not pk_col:
            return 0

        total = 0
        for entity in self._data:
            if hasattr(entity, 'before_update') and callable(entity.before_update):
                entity.before_update()

            update_fields = []
            values = []

            for field_name, col_info in columns.items():
                if col_info['primary_key'] or col_info['autoincrement']:
                    continue
                if field_name in self._ignore_columns:
                    continue
                if self._update_columns and field_name not in self._update_columns:
                    continue

                value = getattr(entity, field_name, None)
                if self._ignore_null and value is None:
                    continue

                update_fields.append(f"{col_info['column_name']} = ?")
                values.append(serialize_value(value, col_info))

            if not update_fields:
                continue

            pk_value = None
            for field_name, col_info in columns.items():
                if col_info['primary_key']:
                    pk_value = getattr(entity, field_name, None)
                    break

            if not pk_value and self._where_columns:
                for col in self._where_columns:
                    pk_value = getattr(entity, col, None)
                    if pk_value:
                        break

            if pk_value is None:
                continue

            values.append(pk_value)
            sql = f"UPDATE {table_name} SET {', '.join(update_fields)} WHERE {pk_col} = ?"

            try:
                with db_instance.db_lock:
                    cursor = db_instance._conn.cursor()
                    cursor.execute(sql, values)
                    total += cursor.rowcount
                    db_instance._conn.commit()
            except Exception as e:
                logger.error(f"Batch update error: {e}")
                db_instance._conn.rollback()
                return total

        return total

    def ExecuteCommandHasChange(self, db_instance=None) -> bool:
        """执行更新 — 返回是否影响行数 > 0"""
        return self.ExecuteCommand(db_instance) > 0

    def ExecuteReturnEntity(self, db_instance=None):
        """执行更新 — 返回更新后的实体"""
        self.ExecuteCommand(db_instance)
        return self._data

    def _get_columns(self) -> Dict[str, dict]:
        from ...core.base import get_entity_columns
        if self._entity_class:
            return get_entity_columns(self._entity_class)
        return {}


def UpdateableBuilder(data, entity_class: Type = None, db_instance=None) -> Updateable:
    return Updateable(data, entity_class, db_instance)
