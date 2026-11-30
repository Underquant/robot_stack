"""Write-side entity persistence and batch operations."""

import logging
from typing import Any, Type

from .entity_schema import entity_table_name, find_primary_key
from .serializer import serialize_value

logger = logging.getLogger(__name__)


class EntityWriteMixin:
    def delete_by(self, entity_class: Type, **kwargs) -> bool:
        table_name = entity_table_name(entity_class)
        columns = self._get_entity_columns(entity_class)
        where_clauses = []
        values = []
        for field_name, value in kwargs.items():
            if field_name in columns:
                where_clauses.append(f"{columns[field_name]['column_name']} = ?")
                values.append(serialize_value(value, columns[field_name]))
        if not where_clauses:
            return False

        sql = f"DELETE FROM {table_name} WHERE {' AND '.join(where_clauses)}"
        try:
            with self.db_lock:
                cursor = self._conn.cursor()
                cursor.execute(sql, values)
                self._commit_if_needed()
                if self._cache_enabled:
                    self._invalidate_table_cache(table_name)
                return cursor.rowcount > 0
        except Exception as exc:
            logger.error(f"Delete by error: {exc}")
            self._rollback_if_needed()
            return False

    def insert(self, entity) -> int | None:
        table_name = entity_table_name(entity)
        columns = self._get_entity_columns(entity.__class__)
        if hasattr(entity, "before_insert") and callable(entity.before_insert):
            entity.before_insert()

        fields = []
        placeholders = []
        values = []
        for field_name, col_info in columns.items():
            if col_info["autoincrement"]:
                continue
            value = getattr(entity, field_name, None)
            if value is None and col_info["default"] is None:
                continue
            fields.append(col_info["column_name"])
            placeholders.append("?")
            values.append(serialize_value(value, col_info))
        if not fields:
            return None

        sql = (
            f"INSERT INTO {table_name} ({', '.join(fields)}) "
            f"VALUES ({', '.join(placeholders)})"
        )
        try:
            with self.db_lock:
                cursor = self._conn.cursor()
                cursor.execute(sql, values)
                self._commit_if_needed()
                for field_name, col_info in columns.items():
                    if col_info["primary_key"]:
                        pk_value = getattr(entity, field_name, None)
                        if pk_value is not None:
                            if self._cache_enabled:
                                self._invalidate_table_cache(table_name)
                            return pk_value
                        break
                return cursor.lastrowid
        except Exception as exc:
            logger.error(f"Insert error: {exc}")
            self._rollback_if_needed()
            return None

    def update(self, entity) -> bool:
        table_name = entity_table_name(entity)
        columns = self._get_entity_columns(entity.__class__)
        pk_value, pk_col = find_primary_key(entity, columns)
        if pk_value is None or pk_col is None:
            return False
        if hasattr(entity, "before_update") and callable(entity.before_update):
            entity.before_update()

        update_fields = []
        values = []
        for field_name, col_info in columns.items():
            if col_info["primary_key"] or col_info["autoincrement"]:
                continue
            update_fields.append(f"{col_info['column_name']} = ?")
            values.append(serialize_value(getattr(entity, field_name, None), col_info))
        if not update_fields:
            return False
        values.append(pk_value)

        sql = (
            f"UPDATE {table_name} SET {', '.join(update_fields)} "
            f"WHERE {pk_col} = ?"
        )
        try:
            with self.db_lock:
                cursor = self._conn.cursor()
                cursor.execute(sql, values)
                self._commit_if_needed()
                if self._cache_enabled:
                    self._invalidate_table_cache(table_name)
                return cursor.rowcount > 0
        except Exception as exc:
            logger.error(f"Update error: {exc}")
            self._rollback_if_needed()
            return False

    def delete(self, entity) -> bool:
        table_name = entity_table_name(entity)
        columns = self._get_entity_columns(entity.__class__)
        pk_value, pk_col = find_primary_key(entity, columns)
        if pk_value is None or pk_col is None:
            return False

        sql = f"DELETE FROM {table_name} WHERE {pk_col} = ?"
        try:
            with self.db_lock:
                cursor = self._conn.cursor()
                cursor.execute(sql, (pk_value,))
                self._commit_if_needed()
                if self._cache_enabled:
                    self._invalidate_table_cache(table_name)
                return cursor.rowcount > 0
        except Exception as exc:
            logger.error(f"Delete error: {exc}")
            self._rollback_if_needed()
            return False

    def save(self, entity) -> int | None:
        table_name = entity_table_name(entity)
        columns = self._get_entity_columns(entity.__class__)
        pk_value, pk_col = find_primary_key(entity, columns)
        if pk_value:
            with self.db_lock:
                if self._exists_unlocked(table_name, pk_col, pk_value):
                    return (
                        pk_value
                        if self._update_unlocked(entity, columns, pk_col, pk_value)
                        else None
                    )
        return self.insert(entity)

    def insert_batch(self, entities: list[Any]) -> list[int | None]:
        if not entities:
            return []
        entity_class = entities[0].__class__
        table_name = entity_table_name(entity_class)
        columns = self._get_entity_columns(entity_class)
        candidates = [
            (field_name, col_info)
            for field_name, col_info in columns.items()
            if not col_info["autoincrement"]
        ]
        fields = [
            (field_name, col_info)
            for field_name, col_info in candidates
            if any(
                hasattr(entity, field_name)
                and getattr(entity, field_name) is not None
                for entity in entities
            )
        ]
        if not fields:
            return []

        sql = (
            f"INSERT INTO {table_name} "
            f"({', '.join(info['column_name'] for _, info in fields)}) "
            f"VALUES ({', '.join('?' for _ in fields)})"
        )
        try:
            with self.db_lock:
                cursor = self._conn.cursor()
                ids = []
                for entity in entities:
                    if hasattr(entity, "before_insert") and callable(entity.before_insert):
                        entity.before_insert()
                    cursor.execute(
                        sql,
                        [serialize_value(getattr(entity, name, None), info) for name, info in fields],
                    )
                    pk_id = next(
                        (
                            getattr(entity, field_name, None)
                            for field_name, col_info in columns.items()
                            if col_info["primary_key"]
                        ),
                        None,
                    )
                    ids.append(pk_id if pk_id is not None else cursor.lastrowid)
                self._commit_if_needed()
                return ids
        except Exception as exc:
            logger.error(f"Batch insert error: {exc}")
            self._rollback_if_needed()
            return [None] * len(entities)

    def delete_batch(self, entity_class: Type, pk_values: list[Any]) -> int:
        if not pk_values:
            return 0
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
            return 0

        placeholders = ", ".join("?" for _ in pk_values)
        sql = f"DELETE FROM {table_name} WHERE {pk_col} IN ({placeholders})"
        try:
            with self.db_lock:
                cursor = self._conn.cursor()
                cursor.execute(sql, pk_values)
                self._commit_if_needed()
                return cursor.rowcount
        except Exception as exc:
            logger.error(f"Batch delete error: {exc}")
            self._rollback_if_needed()
            return 0

    def execute_update(self, sql: str, params: tuple = ()) -> int:
        try:
            with self.db_lock:
                cursor = self._conn.cursor()
                cursor.execute(sql, params)
                self._commit_if_needed()
                return cursor.rowcount
        except Exception as exc:
            logger.error(f"Execute update error: {exc}")
            self._rollback_if_needed()
            return 0

    def _exists_unlocked(self, table_name: str, pk_col: str, pk_value: Any) -> bool:
        cursor = self._conn.cursor()
        cursor.execute(f"SELECT COUNT(*) FROM {table_name} WHERE {pk_col} = ?", (pk_value,))
        row = cursor.fetchone()
        return row[0] > 0 if row else False

    def _update_unlocked(self, entity, columns, pk_col, pk_value) -> bool:
        table_name = entity_table_name(entity)
        if hasattr(entity, "before_update") and callable(entity.before_update):
            entity.before_update()
        update_fields = []
        values = []
        for field_name, col_info in columns.items():
            if col_info["primary_key"] or col_info["autoincrement"]:
                continue
            update_fields.append(f"{col_info['column_name']} = ?")
            values.append(serialize_value(getattr(entity, field_name, None), col_info))
        if not update_fields:
            return False
        values.append(pk_value)
        sql = (
            f"UPDATE {table_name} SET {', '.join(update_fields)} "
            f"WHERE {pk_col} = ?"
        )
        try:
            cursor = self._conn.cursor()
            cursor.execute(sql, values)
            self._commit_if_needed()
            return cursor.rowcount > 0
        except Exception as exc:
            logger.error(f"Update error: {exc}")
            self._rollback_if_needed()
            return False
