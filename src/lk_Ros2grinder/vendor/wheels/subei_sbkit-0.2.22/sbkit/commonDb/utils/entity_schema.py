"""Shared entity/table metadata helpers for database operations."""

from __future__ import annotations

from typing import Any


def entity_table_name(entity: Any) -> str:
    entity_class = entity if isinstance(entity, type) else entity.__class__
    return getattr(entity_class, "_table_name", entity_class.__name__)


def find_primary_key(entity: Any, columns: dict[str, dict]) -> tuple[Any, str | None]:
    for field_name, col_info in columns.items():
        if col_info["primary_key"]:
            return getattr(entity, field_name, None), col_info["column_name"]
    return None, None


__all__ = ["entity_table_name", "find_primary_key"]
