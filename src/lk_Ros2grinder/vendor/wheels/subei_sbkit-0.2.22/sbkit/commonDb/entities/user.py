"""用户实体类"""

from datetime import datetime
from typing import Optional

from ..core.base import Table, Column
from ..core.base_entity import BaseEntity


@Table("user_table")
class UserEntity(BaseEntity):
    """用户实体类"""

    username: str = Column("username", "VARCHAR(64)", index=True)
    password_hash: str = Column("password_hash", "VARCHAR(256)")
    nickname: str = Column("nickname", "VARCHAR(64)", default="")
    role: int = Column("role", "INTEGER", default=2)
    status: int = Column("status", "INTEGER", default=1, index=True)