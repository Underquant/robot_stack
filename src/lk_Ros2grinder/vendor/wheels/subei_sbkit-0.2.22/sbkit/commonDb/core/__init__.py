"""核心模块 — 表注解、字段注解、实体基类、数据库管理器、ID生成器"""

from .base import Table, Column, ColumnDescriptor, get_entity_columns
from .base_entity import BaseEntity
from .manager import DatabaseManager
from .id_generator import IdGenerator, generate_id


class DatabaseError(Exception):
    """数据库操作异常 — 区分于「影响行数为 0」的正常结果"""
    pass


__all__ = [
    'Table',
    'Column',
    'ColumnDescriptor',
    'get_entity_columns',
    'BaseEntity',
    'DatabaseManager',
    'IdGenerator',
    'generate_id',
    'DatabaseError',
]