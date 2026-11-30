"""实体基类 - 提供通用字段和方法"""

from datetime import datetime
from typing import Optional

from .base import Column
from .id_generator import IdGenerator


class BaseEntity:
    """实体基类 - 包含通用字段"""

    id: int = Column("id", "BIGINT", primary_key=True)
    created_by: Optional[int] = Column("created_by", "INTEGER", index=True)
    created_at: Optional[datetime] = Column("created_at", "TIMESTAMP", index=True)
    updated_by: Optional[int] = Column("updated_by", "INTEGER")
    updated_at: Optional[datetime] = Column("updated_at", "TIMESTAMP", index=True)

    def __init__(self):
        self.id = IdGenerator.snowflake()
        self.created_by = None
        self.created_at = None
        self.updated_by = None
        self.updated_at = None

    def before_insert(self):
        """插入前钩子 - 自动设置创建时间"""
        now = datetime.now()
        if self.created_at is None:
            self.created_at = now
        if self.updated_at is None:
            self.updated_at = now

    def before_update(self):
        """更新前钩子 - 自动设置更新时间"""
        self.updated_at = datetime.now()

    def set_creator(self, user_id: int):
        """设置创建人"""
        self.created_by = user_id
        if self.created_at is None:
            self.created_at = datetime.now()

    def set_updater(self, user_id: int):
        """设置修改人"""
        self.updated_by = user_id
        self.updated_at = datetime.now()

    def to_dict(self) -> dict:
        """将实体转换为字典（仅遍历 ORM 列字段）"""
        from .base import get_entity_columns
        result = {}
        columns = get_entity_columns(self.__class__)
        for field_name in columns:
            value = getattr(self, field_name, None)
            if isinstance(value, datetime):
                result[field_name] = value.strftime('%Y-%m-%d %H:%M:%S')
            else:
                result[field_name] = value
        return result

    @classmethod
    def from_dict(cls, data: dict):
        """从字典创建实体"""
        entity = cls()
        for key, value in data.items():
            if hasattr(entity, key):
                setattr(entity, key, value)
        return entity