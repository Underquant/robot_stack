"""任务执行记录实体类 - 每次执行一条记录"""

from datetime import datetime
from typing import Optional

from sbkit import Table, Column, BaseEntity


@Table("task_work")
class TaskWorkEntity(BaseEntity):
    """任务执行记录实体类
    生命周期：
    - 执行开始时创建记录 (status='running')
    - 执行中定时更新 duration 和 mileage
    - 执行结束时更新 end_time、result 等
    """

    task_id: int = Column("task_id", "BIGINT", index=True)  # 关联任务ID
    task_name: str = Column("task_name", "VARCHAR(128)", default='')  # 任务名称
    task_type: str = Column("task_type", "VARCHAR(32)", default='')  # 任务类型（scheduled/manual/auto）
    run_number: int = Column("run_number", "INTEGER", default=0, index=True)  # 执行次数序号
    start_time: Optional[datetime] = Column("start_time", "TIMESTAMP")  # 开始时间
    end_time: Optional[datetime] = Column("end_time", "TIMESTAMP")  # 结束时间
    duration: float = Column("duration", "REAL", default=0.0)  # 用时（秒）
    mileage: float = Column("mileage", "REAL", default=0.0)  # 里程（米）
    waypoint_count: int = Column("waypoint_count", "INTEGER", default=0)  # 途经点个数
    waypoint_points: Optional[str] = Column("waypoint_points", "TEXT")  # 途经点集合（JSON格式）
    status: str = Column("status", "VARCHAR(32)", default='running', index=True)  # 执行状态（running/completed/failed）
    result: str = Column("result", "VARCHAR(32)", default='')  # 执行结果（success/failure）
    fail_reason_type: Optional[str] = Column("fail_reason_type", "VARCHAR(64)")  # 失败原因类型
    fail_reason_desc: Optional[str] = Column("fail_reason_desc", "TEXT")  # 失败原因描述
    executor_id: Optional[int] = Column("executor_id", "INTEGER", index=True)  # 执行人ID
    executor_name: Optional[str] = Column("executor_name", "VARCHAR(64)")  # 执行人姓名

    def __init__(self, **kwargs):
        super().__init__()
        for key, value in kwargs.items():
            if hasattr(self, key):
                setattr(self, key, value)
