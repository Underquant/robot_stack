"""Persistent key/value parameter snapshot."""

from __future__ import annotations

from ..core.base import Column, Table
from ..core.base_entity import BaseEntity


@Table("t_sys_param")
class SysParamEntity(BaseEntity):
    namespace: str = Column("namespace", "VARCHAR(128)", default="", index=True)
    group_key: str = Column("group_key", "VARCHAR(64)", default="", index=True)
    sort: int = Column("sort", "INTEGER", default=0)
    type: str = Column("type", "VARCHAR(32)", default="")
    value: str = Column("value", "TEXT", default="")
    default_value: str = Column("default_value", "TEXT", default="")
    is_array: int = Column("is_array", "INTEGER", default=0)
    lower_bound: str = Column("lower_bound", "VARCHAR(64)", default="")
    upper_bound: str = Column("upper_bound", "VARCHAR(64)", default="")
