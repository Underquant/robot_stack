"""任务项动作实体类"""

from sbkit import Table, Column, BaseEntity


@Table("task_item_action")
class TaskItemActionEntity(BaseEntity):
    """任务项动作实体类"""

    task_id: int = Column("task_id", "BIGINT", index=True)
    task_item_id: int = Column("task_item_id", "BIGINT", index=True)
    action_type: int = Column("action_type", "INTEGER")
    action_params: str = Column("action_params", "TEXT")
    order_index: int = Column("order_index", "INTEGER", default=0)
    status: str = Column("status", "VARCHAR(32)", default='pending', index=True)

    def __init__(self, **kwargs):
        super().__init__()
        for key, value in kwargs.items():
            if hasattr(self, key):
                setattr(self, key, value)
