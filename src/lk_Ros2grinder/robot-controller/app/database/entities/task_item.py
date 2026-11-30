"""任务项 / 途经点实体类"""

from sbkit import Table, Column, BaseEntity


@Table("task_item")
class TaskItemEntity(BaseEntity):
    """任务项/途经点实体类"""

    task_id: int = Column("task_id", "BIGINT", index=True)
    name: str = Column("name", "VARCHAR(128)")
    point_name: str = Column("point_name", "VARCHAR(128)", default='')  # 标点名称
    x: float = Column("x", "FLOAT")
    y: float = Column("y", "FLOAT")
    theta: float = Column("theta", "FLOAT")
    speed: int = Column("speed", "INTEGER", default=100)
    priority: int = Column("priority", "INTEGER", default=1)
    is_dynamic: int = Column("is_dynamic", "INTEGER", default=0)  # 0=固定, 1=执行时选点
    is_step_auto: int = Column("is_step_auto", "INTEGER", default=0)  # 0=需确认, 1=自动往下走
    status: str = Column("status", "VARCHAR(32)", default='pending', index=True)
    order_index: int = Column("order_index", "INTEGER", default=0)

    def __init__(self, **kwargs):
        super().__init__()
        for key, value in kwargs.items():
            if hasattr(self, key):
                setattr(self, key, value)
