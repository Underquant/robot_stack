"""Application crash records stored separately from expected error logs."""

from __future__ import annotations

from typing import Optional

from ..core.base import Column, Table
from ..core.base_entity import BaseEntity


@Table("sys_app_crash")
class SysAppCrashEntity(BaseEntity):
    err_type: str = Column("err_type", "VARCHAR(16)", default="crash", index=True)
    module: str = Column("module", "VARCHAR(64)", index=True)
    code: Optional[str] = Column("code", "VARCHAR(64)")
    message: str = Column("message", "TEXT")
    stack: Optional[str] = Column("stack", "TEXT")
    data: Optional[str] = Column("data", "TEXT")
    app_version: Optional[str] = Column("app_version", "VARCHAR(32)")
