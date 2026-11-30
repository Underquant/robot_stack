"""任务实体类"""

from datetime import datetime
from typing import Optional

from ...config import TaskStatus, TaskType
from sbkit import Table, Column, BaseEntity


@Table("task")
class TaskEntity(BaseEntity):
    """任务实体类"""
    
    task_name: str = Column("task_name", "VARCHAR(128)")  # 任务名称
    task_type: int = Column("task_type", "INTEGER", index=True)  # 任务类型（TaskType枚举值）
    priority: int = Column("priority", "INTEGER", default=1)  # 优先级（0:低, 1:中, 2:高, 3:紧急）
    status: int = Column("status", "INTEGER", default=TaskStatus.PENDING, index=True)  # 状态（TaskStatus枚举值）
    params: Optional[str] = Column("params", "TEXT")  # 任务参数（JSON格式）
    cron_expr: Optional[str] = Column("cron_expr", "VARCHAR(128)")  # 定时表达式
    is_enabled: int = Column("is_enabled", "INTEGER", default=1)  # 是否启用（1:启用, 0:禁用）
    run_count: int = Column("run_count", "INTEGER", default=0)  # 计划执行次数
    actual_run_count: int = Column("actual_run_count", "INTEGER", default=0)  # 实际执行次数
    start_time: Optional[datetime] = Column("start_time", "TIMESTAMP")  # 开始时间
    end_time: Optional[datetime] = Column("end_time", "TIMESTAMP")  # 结束时间
    error_msg: Optional[str] = Column("error_msg", "VARCHAR(512)")  # 错误信息
    map_name: Optional[str] = Column("map_name", "VARCHAR(128)", default="")  # 关联地图名称
    
    def __init__(self, **kwargs):
        super().__init__()
        for key, value in kwargs.items():
            if hasattr(self, key):
                setattr(self, key, value)
