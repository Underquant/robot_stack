"""系统错误日志实体类 - 记录系统运行错误"""

from datetime import datetime
from typing import Optional

from ..core.base import Table, Column
from ..core.base_entity import BaseEntity


@Table("sys_log_err")
class SysLogErrEntity(BaseEntity):
    """系统错误日志实体类"""

    level: str = Column("level", "VARCHAR(16)", default="ERROR", index=True)
    module: str = Column("module", "VARCHAR(64)", index=True)
    error_type: Optional[str] = Column("error_type", "VARCHAR(128)")
    error_message: str = Column("error_message", "TEXT")
    stack_trace: Optional[str] = Column("stack_trace", "TEXT")
    request_method: Optional[str] = Column("request_method", "VARCHAR(16)")
    request_path: Optional[str] = Column("request_path", "VARCHAR(256)")
    request_params: Optional[str] = Column("request_params", "TEXT")
    ip_address: Optional[str] = Column("ip_address", "VARCHAR(64)")
    user_agent: Optional[str] = Column("user_agent", "VARCHAR(256)")
    user_id: Optional[int] = Column("user_id", "BIGINT", index=True)
    username: Optional[str] = Column("username", "VARCHAR(64)", index=True)
    extra_info: Optional[str] = Column("extra_info", "TEXT")

    def __init__(self, **kwargs):
        super().__init__()
        for key, value in kwargs.items():
            if hasattr(self, key):
                setattr(self, key, value)