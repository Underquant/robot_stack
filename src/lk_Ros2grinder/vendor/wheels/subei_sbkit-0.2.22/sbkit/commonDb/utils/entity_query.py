"""Read-side entity queries and raw SQL reads."""

import logging
import sqlite3
from typing import Any, Type

from .entity_schema import entity_table_name
from .serializer import row_to_entity, serialize_value

logger = logging.getLogger(__name__)


class EntityQueryMixin:
    def find_by_id(self, entity_class: Type, pk_value: Any) -> Any | None:
        table_name = entity_table_name(entity_class)
        columns = self._get_entity_columns(entity_class)
        pk_col = next(
            (
                col_info["column_name"]
                for col_info in columns.values()
                if col_info["primary_key"]
            ),
            None,
        )
        if pk_col is None:
            return None

        cache_key = f"find_by_id:{table_name}:{pk_col}:{pk_value}"
        if self._cache_enabled:
            cached = self._cache.get(cache_key)
            if cached is not None:
                return cached

        sql = f"SELECT * FROM {table_name} WHERE {pk_col} = ?"
        try:
            with self.db_lock:
                cursor = self._conn.cursor()
                cursor.execute(sql, (pk_value,))
                row = cursor.fetchone()
                if row:
                    entity = row_to_entity(dict(row), entity_class, columns)
                    if self._cache_enabled:
                        self._cache.set(cache_key, entity, self._cache_ttl)
                    return entity
                return None
        except (sqlite3.Error, AttributeError, TypeError, KeyError):
            return None

    def find_all(
        self,
        entity_class: Type,
        limit: int = 100,
        offset: int = 0,
    ) -> list[Any]:
        table_name = entity_table_name(entity_class)
        columns = self._get_entity_columns(entity_class)
        sql = f"SELECT * FROM {table_name} LIMIT ? OFFSET ?"
        try:
            with self.db_lock:
                cursor = self._conn.cursor()
                cursor.execute(sql, (limit, offset))
                return [
                    row_to_entity(dict(row), entity_class, columns)
                    for row in cursor.fetchall()
                ]
        except Exception as exc:
            logger.error(f"查询全部失败 ({table_name}): {exc}")
            return []

    def find_by(self, entity_class: Type, **kwargs) -> list[Any]:
        table_name = entity_table_name(entity_class)
        columns = self._get_entity_columns(entity_class)
        where_clauses = []
        values = []
        for field_name, value in kwargs.items():
            if field_name in columns:
                where_clauses.append(f"{columns[field_name]['column_name']} = ?")
                values.append(serialize_value(value, columns[field_name]))
        if not where_clauses:
            return []

        sql = f"SELECT * FROM {table_name} WHERE {' AND '.join(where_clauses)}"
        try:
            with self.db_lock:
                cursor = self._conn.cursor()
                cursor.execute(sql, values)
                return [
                    row_to_entity(dict(row), entity_class, columns)
                    for row in cursor.fetchall()
                ]
        except (sqlite3.Error, AttributeError, TypeError, KeyError):
            return []

    def count(self, entity_class: Type, **kwargs) -> int:
        table_name = entity_table_name(entity_class)
        columns = self._get_entity_columns(entity_class)
        where_clauses = []
        values = []
        for field_name, value in kwargs.items():
            if field_name in columns:
                where_clauses.append(f"{columns[field_name]['column_name']} = ?")
                values.append(serialize_value(value, columns[field_name]))

        where = f" WHERE {' AND '.join(where_clauses)}" if where_clauses else ""
        sql = f"SELECT COUNT(*) FROM {table_name}{where}"
        try:
            with self.db_lock:
                cursor = self._conn.cursor()
                cursor.execute(sql, values)
                row = cursor.fetchone()
                return row[0] if row else 0
        except (sqlite3.Error, AttributeError, TypeError, ValueError):
            return 0

    def execute_sql(self, sql: str, params: tuple = ()) -> list[dict[str, Any]]:
        try:
            with self.db_lock:
                cursor = self._conn.cursor()
                cursor.execute(sql, params)
                rows = cursor.fetchall()
                cols = [desc[0] for desc in cursor.description] if cursor.description else []
                return [dict(zip(cols, row)) for row in rows]
        except Exception as exc:
            logger.error(f"Execute SQL error: {exc}")
            return []
