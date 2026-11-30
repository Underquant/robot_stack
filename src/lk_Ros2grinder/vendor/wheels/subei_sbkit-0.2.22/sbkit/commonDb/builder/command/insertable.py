"""插入构建器 — 参考 SqlSugar 风格，支持单条插入和批量插入

用法:
    # 单条插入
    db().Insertable(user).ExecuteCommand()

    # 批量插入
    db().Insertable(users).ExecuteCommand()

    # 返回雪花ID
    new_id = db().Insertable(log).ExecuteReturnSnowflakeId()

    # 限制字段（Lambda 方式，IDE 可检查字段名）
    db().Insertable(user).InsertColumns(lambda e: e.username, lambda e: e.nickname).ExecuteCommand()
    db().Insertable(user).IgnoreColumns(lambda e: e.password_hash, ignoreAllNullColumns=True).ExecuteCommand()
"""

import logging
from typing import Type, Dict, Any, Optional, List, Union

logger = logging.getLogger(__name__)

from .._base import BaseBuilder


class Insertable(BaseBuilder):
    def __init__(self, data, entity_class: Type = None, db_instance=None):
        super().__init__(entity_class, db_instance)
        self._data = data
        self._table_name = None
        self._ignore_columns = []
        self._insert_columns = []
        self._ignore_null = False
        self._return_snowflake_id = False

        if entity_class:
            self._table_name = getattr(entity_class, '_table_name', entity_class.__name__)

    def AS(self, table_name: str) -> 'Insertable':
        self._table_name = table_name
        return self

    def IgnoreColumns(self, *columns, ignoreAllNullColumns: bool = False) -> 'Insertable':
        if not self._entity_class and hasattr(self._data, '__class__'):
            self._entity_class = self._data.__class__
        for col in columns:
            self._ignore_columns.append(self._resolve_field(col))
        self._ignore_null = ignoreAllNullColumns
        return self

    def InsertColumns(self, *columns) -> 'Insertable':
        if not self._entity_class and hasattr(self._data, '__class__'):
            self._entity_class = self._data.__class__
        for col in columns:
            self._insert_columns.append(self._resolve_field(col))
        return self

    def ExecuteCommand(self, db_instance=None) -> int:
        _db = self._resolve_db(db_instance)
        from ...core.base import get_entity_columns
        from ...utils.serializer import serialize_value

        if isinstance(self._data, list):
            return self._execute_batch_insert(_db)

        entity = self._data
        if not self._entity_class:
            self._entity_class = entity.__class__

        table_name = self._table_name or getattr(self._entity_class, '_table_name', self._entity_class.__name__)
        columns = get_entity_columns(self._entity_class)

        if hasattr(entity, 'before_insert') and callable(entity.before_insert):
            entity.before_insert()

        fields = []
        placeholders = []
        values = []

        for field_name, col_info in columns.items():
            if col_info['autoincrement']:
                continue

            if field_name in self._ignore_columns:
                continue

            if self._insert_columns and field_name not in self._insert_columns:
                continue

            value = getattr(entity, field_name, None)

            if self._ignore_null and value is None:
                continue

            if value is None and col_info['default'] is None:
                continue

            fields.append(col_info['column_name'])
            placeholders.append('?')
            values.append(serialize_value(value, col_info))

        if not fields:
            return 0

        sql = f"INSERT INTO {table_name} ({', '.join(fields)}) VALUES ({', '.join(placeholders)})"

        try:
            with _db.db_lock:
                cursor = _db._conn.cursor()
                cursor.execute(sql, values)
                _db._conn.commit()
                return cursor.rowcount
        except Exception as e:
            logger.error(f"Insert error: {e}")
            _db._conn.rollback()
            return 0

    def ExecuteReturnIdentity(self, db_instance=None) -> Optional[int]:
        _db = self._resolve_db(db_instance)
        from ...core.base import get_entity_columns
        from ...utils.serializer import serialize_value

        entity = self._data
        if not self._entity_class:
            self._entity_class = entity.__class__

        table_name = self._table_name or getattr(self._entity_class, '_table_name', self._entity_class.__name__)
        columns = get_entity_columns(self._entity_class)

        if hasattr(entity, 'before_insert') and callable(entity.before_insert):
            entity.before_insert()

        fields = []
        placeholders = []
        values = []

        for field_name, col_info in columns.items():
            if col_info['autoincrement']:
                continue
            if field_name in self._ignore_columns:
                continue
            if self._insert_columns and field_name not in self._insert_columns:
                continue

            value = getattr(entity, field_name, None)
            if self._ignore_null and value is None:
                continue
            if value is None and col_info['default'] is None:
                continue

            fields.append(col_info['column_name'])
            placeholders.append('?')
            values.append(serialize_value(value, col_info))

        if not fields:
            return None

        sql = f"INSERT INTO {table_name} ({', '.join(fields)}) VALUES ({', '.join(placeholders)})"

        try:
            with _db.db_lock:
                cursor = _db._conn.cursor()
                cursor.execute(sql, values)
                _db._conn.commit()
                return cursor.lastrowid
        except Exception as e:
            logger.error(f"Insert error: {e}")
            _db._conn.rollback()
            return None

    def ExecuteReturnSnowflakeId(self, db_instance=None) -> Optional[int]:
        _db = self._resolve_db(db_instance)
        from ...core.base import get_entity_columns
        from ...utils.serializer import serialize_value

        entity = self._data
        if not self._entity_class:
            self._entity_class = entity.__class__

        table_name = self._table_name or getattr(self._entity_class, '_table_name', self._entity_class.__name__)
        columns = get_entity_columns(self._entity_class)

        if hasattr(entity, 'before_insert') and callable(entity.before_insert):
            entity.before_insert()

        fields = []
        placeholders = []
        values = []
        pk_value = None

        for field_name, col_info in columns.items():
            if col_info['autoincrement']:
                continue

            if col_info['primary_key']:
                pk_value = getattr(entity, field_name, None)

            if field_name in self._ignore_columns:
                continue

            if self._insert_columns and field_name not in self._insert_columns:
                continue

            value = getattr(entity, field_name, None)
            if self._ignore_null and value is None:
                continue
            if value is None and col_info['default'] is None:
                continue

            fields.append(col_info['column_name'])
            placeholders.append('?')
            values.append(serialize_value(value, col_info))

        if not fields:
            return pk_value

        sql = f"INSERT INTO {table_name} ({', '.join(fields)}) VALUES ({', '.join(placeholders)})"

        try:
            with _db.db_lock:
                cursor = _db._conn.cursor()
                cursor.execute(sql, values)
                _db._conn.commit()
                return pk_value or cursor.lastrowid
        except Exception as e:
            logger.error(f"Insert error: {e}")
            _db._conn.rollback()
            return None

    def _execute_batch_insert(self, db_instance) -> int:
        if not self._data:
            return 0

        from ...core.base import get_entity_columns
        from ...utils.serializer import serialize_value

        entity_class = self._data[0].__class__ if not self._entity_class else self._entity_class
        table_name = self._table_name or getattr(entity_class, '_table_name', entity_class.__name__)
        columns = get_entity_columns(entity_class)

        all_fields = []
        for field_name, col_info in columns.items():
            if not col_info['autoincrement'] and field_name not in self._ignore_columns:
                all_fields.append((field_name, col_info))

        if self._insert_columns:
            all_fields = [(f, c) for f, c in all_fields if f in self._insert_columns]

        if not all_fields:
            return 0

        field_names = [f[0] for f in all_fields]
        col_infos = [f[1] for f in all_fields]
        placeholders = ', '.join(['?'] * len(all_fields))

        sql = f"INSERT INTO {table_name} ({', '.join(f[1]['column_name'] for f in all_fields)}) VALUES ({placeholders})"

        try:
            with db_instance.db_lock:
                cursor = db_instance._conn.cursor()
                total = 0

                for entity in self._data:
                    if hasattr(entity, 'before_insert') and callable(entity.before_insert):
                        entity.before_insert()

                    values = []
                    for fn, ci in zip(field_names, col_infos):
                        value = getattr(entity, fn, None)
                        if self._ignore_null and value is None:
                            values.append(ci['default'])
                        else:
                            values.append(serialize_value(value, ci))

                    cursor.execute(sql, values)
                    total += cursor.rowcount

                db_instance._conn.commit()
                return total
        except Exception as e:
            logger.error(f"Batch insert error: {e}")
            db_instance._conn.rollback()
            return 0


def InsertableBuilder(data, entity_class: Type = None, db_instance=None) -> Insertable:
    return Insertable(data, entity_class, db_instance)
