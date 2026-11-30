"""SQLite schema creation, migration and index maintenance."""

from __future__ import annotations

import logging
import sqlite3
from typing import Any

from .base import get_entity_columns

logger = logging.getLogger(__name__)


class DatabaseSchema:
    """Apply entity schemas to one SQLite connection."""

    def __init__(self, conn, db_lock, entity_classes: list[type]) -> None:
        self.conn = conn
        self.db_lock = db_lock
        self.entity_classes = entity_classes

    def auto_migrate(self) -> None:
        has_changes = False
        logger.info(f"[Database] 开始迁移，共 {len(self.entity_classes)} 个实体类")
        for entity_class in self.entity_classes:
            table_name = getattr(entity_class, "_table_name", None)
            if not table_name:
                logger.info(f"[Database] 跳过无表名的实体: {entity_class.__name__}")
                continue
            entity_columns = get_entity_columns(entity_class)
            if not entity_columns:
                logger.info(f"[Database] 跳过无字段的实体: {entity_class.__name__}")
                continue
            existing_columns = self._get_existing_columns(table_name)
            if not existing_columns:
                logger.info(f"[Database] 创建新表: {table_name}")
                self._create_table_from_entity(entity_class)
                has_changes = True
            else:
                logger.info(f"[Database] 表已存在: {table_name}，检查是否需要迁移...")
                if self._migrate_table(entity_class, existing_columns):
                    has_changes = True
        if has_changes:
            logger.info("[Database] 数据库迁移完成")

    def create_indexes(self) -> None:
        for entity_class in self.entity_classes:
            table_name = getattr(entity_class, "_table_name", None)
            if not table_name:
                continue
            for field_name, col_info in get_entity_columns(entity_class).items():
                if (
                    field_name.endswith("_id") and field_name != "id"
                ) or col_info.get("index", False):
                    self._create_index_if_not_exists(
                        f"idx_{table_name}_{col_info['column_name']}",
                        table_name,
                        col_info["column_name"],
                    )

    def _create_index_if_not_exists(
        self,
        index_name: str,
        table_name: str,
        column_name: str,
    ) -> None:
        with self.db_lock:
            try:
                cursor = self.conn.cursor()
                cursor.execute(
                    "SELECT name FROM sqlite_master WHERE type='index' AND name=?",
                    (index_name,),
                )
                if cursor.fetchone():
                    return
                cursor.execute(
                    f"CREATE INDEX IF NOT EXISTS {index_name} "
                    f"ON {table_name}({column_name})"
                )
                self.conn.commit()
                logger.info(f"[Database] 创建索引: {index_name}")
            except sqlite3.Error as exc:
                logger.info(f"[Database] 创建索引 {index_name} 失败: {exc}")

    def _create_table_from_entity(self, entity_class) -> None:
        table_name = getattr(entity_class, "_table_name")
        try:
            cursor = self.conn.cursor()
            cursor.execute(
                f"CREATE TABLE IF NOT EXISTS {table_name} "
                f"({', '.join(self._column_definitions(entity_class))})"
            )
            self.conn.commit()
            logger.info(f"[Database] 表 {table_name} 创建成功")
        except sqlite3.Error as exc:
            self.conn.rollback()
            logger.info(f"[Database] 创建表 {table_name} 失败: {exc}")

    def _migrate_table(self, entity_class, existing_columns: dict) -> bool:
        table_name = getattr(entity_class, "_table_name")
        entity_columns = get_entity_columns(entity_class)
        type_changes = self._detect_type_changes(
            table_name,
            entity_columns,
            existing_columns,
        )
        if type_changes:
            logger.info(
                f"[Database] 表 {table_name} 检测到列类型变更: "
                f"{type_changes}，将重建表"
            )
            self._rebuild_table(entity_class, existing_columns, type_changes)
            return True

        added_columns = []
        for col_info in entity_columns.values():
            col_name = col_info["column_name"]
            if col_name not in existing_columns:
                self._add_column(table_name, col_name, col_info)
                added_columns.append(col_name)
        if added_columns:
            logger.info(
                f"[Database] 表 {table_name} 添加了新列: "
                f"{', '.join(added_columns)}"
            )
            return True
        return False

    def _column_definitions(self, entity_class) -> list[str]:
        definitions = []
        for col_info in get_entity_columns(entity_class).values():
            col_name = col_info["column_name"]
            col_type = col_info["column_type"]
            is_pk = col_info["primary_key"]
            col_def = f"{col_name} {col_type}"
            if is_pk:
                col_def += " PRIMARY KEY"
                if col_info.get("autoincrement", False) and col_type.upper() == "INTEGER":
                    col_def += " AUTOINCREMENT"
            if col_info["default"] is not None and not is_pk:
                col_def += f" DEFAULT {self._format_sql_value(col_info['default'])}"
            definitions.append(col_def)
        return definitions

    @staticmethod
    def _format_sql_value(value: Any) -> str:
        if value is None:
            return "NULL"
        if isinstance(value, bool):
            return "1" if value else "0"
        if isinstance(value, int):
            return str(value)
        if isinstance(value, str):
            return f"'{value}'"
        return str(value)

    def _get_existing_columns(self, table_name: str) -> dict[str, dict]:
        with self.db_lock:
            try:
                cursor = self.conn.cursor()
                cursor.execute(f"PRAGMA table_info({table_name})")
                return {
                    row["name"]: {
                        "column_type": row["type"],
                        "nullable": row["notnull"] == 0,
                        "default": row["dflt_value"],
                        "primary_key": row["pk"] > 0,
                    }
                    for row in cursor.fetchall()
                }
            except sqlite3.Error:
                return {}

    def _add_column(self, table_name: str, column_name: str, col_info: dict) -> None:
        with self.db_lock:
            try:
                sql = (
                    f"ALTER TABLE {table_name} ADD COLUMN "
                    f"{column_name} {col_info['column_type']}"
                )
                if col_info["default"] is not None:
                    sql += f" DEFAULT {repr(col_info['default'])}"
                cursor = self.conn.cursor()
                cursor.execute(sql)
                self.conn.commit()
            except sqlite3.Error as exc:
                self.conn.rollback()
                if "duplicate column" not in str(exc).lower():
                    logger.debug(f"[Database] 添加列 {column_name} 失败: {exc}")

    @staticmethod
    def _normalize_col_type(col_type: str) -> str:
        normalized = col_type.upper().strip()
        if "(" in normalized:
            normalized = normalized[:normalized.index("(")]
        return normalized

    def _detect_type_changes(
        self,
        table_name: str,
        entity_columns: dict,
        existing_columns: dict,
    ) -> list[str]:
        with self.db_lock:
            changes = []
            for col_info in entity_columns.values():
                col_name = col_info["column_name"]
                if col_name not in existing_columns:
                    continue
                db_type = self._normalize_col_type(
                    existing_columns[col_name]["column_type"]
                )
                entity_type = self._normalize_col_type(col_info["column_type"])
                if db_type != entity_type:
                    changes.append(f"{col_name}: {db_type} → {entity_type}")
            return changes

    def _rebuild_table(
        self,
        entity_class,
        existing_columns: dict,
        type_changes: list[str],
    ) -> None:
        with self.db_lock:
            table_name = getattr(entity_class, "_table_name")
            entity_columns = get_entity_columns(entity_class)
            temp_table = f"_tmp_{table_name}"
            try:
                cursor = self.conn.cursor()
                cursor.execute(
                    f"CREATE TABLE {temp_table} "
                    f"({', '.join(self._column_definitions(entity_class))})"
                )
                common_columns = [
                    col_info["column_name"]
                    for col_info in entity_columns.values()
                    if col_info["column_name"] in existing_columns
                ]
                select_expressions = []
                for col_info in entity_columns.values():
                    col_name = col_info["column_name"]
                    if col_name not in existing_columns:
                        continue
                    db_type = self._normalize_col_type(
                        existing_columns[col_name]["column_type"]
                    )
                    entity_type = self._normalize_col_type(col_info["column_type"])
                    if db_type in ("VARCHAR", "TEXT") and entity_type == "INTEGER":
                        select_expressions.append(f"CAST({col_name} AS INTEGER)")
                    else:
                        select_expressions.append(col_name)
                cursor.execute(
                    f"INSERT INTO {temp_table} ({', '.join(common_columns)}) "
                    f"SELECT {', '.join(select_expressions)} FROM {table_name}"
                )
                cursor.execute(f"DROP TABLE {table_name}")
                cursor.execute(f"ALTER TABLE {temp_table} RENAME TO {table_name}")
                self.conn.commit()
                logger.info(
                    f"[Database] 表 {table_name} 重建完成，类型变更: {type_changes}"
                )
            except sqlite3.Error as exc:
                self.conn.rollback()
                try:
                    cursor = self.conn.cursor()
                    cursor.execute(f"DROP TABLE IF EXISTS {temp_table}")
                    self.conn.commit()
                except sqlite3.Error:
                    pass
                logger.error(f"[Database] 表 {table_name} 重建失败: {exc}")


__all__ = ["DatabaseSchema"]
