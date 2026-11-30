"""任务日志实体类"""

from datetime import datetime
from typing import Optional

from sbkit import Table, Column, BaseEntity


@Table("task_log")
class TaskLogEntity(BaseEntity):
    """任务日志实体类"""
    
    task_id: int = Column("task_id", "BIGINT", index=True)
    task_work_id: Optional[int] = Column("task_work_id", "BIGINT", index=True)  # 关联执行记录
    task_item_id: Optional[int] = Column("task_item_id", "BIGINT", index=True)
    task_item_action_id: Optional[int] = Column("task_item_action_id", "BIGINT", index=True)
    run_number: int = Column("run_number", "INTEGER", default=0)  # 执行第几次
    log_type: int = Column("log_type", "INTEGER")
    message: str = Column("message", "TEXT")
    level: str = Column("level", "VARCHAR(16)", default='INFO', index=True)
    
    def __init__(self, **kwargs):
        super().__init__()
        for key, value in kwargs.items():
            if hasattr(self, key):
                setattr(self, key, value)
