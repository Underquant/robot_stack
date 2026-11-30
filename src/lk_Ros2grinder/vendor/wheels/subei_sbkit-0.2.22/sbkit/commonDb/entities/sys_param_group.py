"""Persistent parameter-group dictionary."""

from __future__ import annotations

from ..core.base import Column, Table
from ..core.base_entity import BaseEntity


@Table("t_sys_param_group")
class SysParamGroupEntity(BaseEntity):
    group_key: str = Column("group_key", "VARCHAR(64)", default="", index=True)
    name: str = Column("name", "VARCHAR(64)", default="")
    sort: int = Column("sort", "INTEGER", default=0)
