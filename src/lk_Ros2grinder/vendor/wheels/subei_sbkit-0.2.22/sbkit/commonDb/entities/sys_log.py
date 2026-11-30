"""系统日志实体类 - 记录用户的增删改执行操作"""

from datetime import datetime
from typing import Optional

from ..core.base import Table, Column
from ..core.base_entity import BaseEntity


@Table("sys_log")
class SysLogEntity(BaseEntity):
    """系统日志实体类"""

    user_id: Optional[int] = Column("user_id", "BIGINT", index=True)
    username: Optional[str] = Column("username", "VARCHAR(64)", index=True)
    action_type: str = Column("action_type", "VARCHAR(32)", index=True)
    module: str = Column("module", "VARCHAR(64)", index=True)
    target_id: Optional[int] = Column("target_id", "BIGINT", index=True)
    target_name: Optional[str] = Column("target_name", "VARCHAR(128)")
    description: str = Column("description", "TEXT")
    request_method: Optional[str] = Column("request_method", "VARCHAR(16)")
    request_path: Optional[str] = Column("request_path", "VARCHAR(256)")
    request_params: Optional[str] = Column("request_params", "TEXT")
    ip_address: Optional[str] = Column("ip_address", "VARCHAR(64)")
    user_agent: Optional[str] = Column("user_agent", "VARCHAR(256)")
    result: int = Column("result", "INTEGER", default=0, index=True)
    error_message: Optional[str] = Column("error_message", "TEXT")

    def __init__(self, **kwargs):
        super().__init__()
        for key, value in kwargs.items():
            if hasattr(self, key):
                setattr(self, key, value)