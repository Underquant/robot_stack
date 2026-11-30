"""任务计划实体类"""

from datetime import datetime
from typing import Optional

from sbkit import Table, Column, BaseEntity


@Table("task_plan")
class TaskPlanEntity(BaseEntity):
    """任务计划实体类"""
    
    task_id: int = Column("task_id", "BIGINT", index=True)
    plan_type: int = Column("plan_type", "INTEGER", default=1)
    plan_expr: str = Column("plan_expr", "VARCHAR(256)")
    next_run_time: Optional[datetime] = Column("next_run_time", "TIMESTAMP")
    status: int = Column("status", "INTEGER", default=1, index=True)
