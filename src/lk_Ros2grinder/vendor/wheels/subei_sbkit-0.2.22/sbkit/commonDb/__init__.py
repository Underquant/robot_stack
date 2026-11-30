"""速贝数据库工具包 — ORM 工具、ID生成器、实体基类、数据库管理器、查询构建器"""

from .core import Table, Column, ColumnDescriptor, get_entity_columns
from .core import BaseEntity
from .core import IdGenerator, generate_id
from .core import DatabaseManager
from .instrumentation import DATABASE_METRICS, DatabaseMetrics

from .builder import QueryBuilder, Queryable, query, SqlFunc
from .builder import Insertable, Updateable, Deleteable, InsertableBuilder, UpdateableBuilder, DeleteableBuilder

from .utils import EntityUtils, get_entity_utils, db, get_db
from .utils import LRUCache
from .utils import serialize_value, deserialize_value, row_to_entity

from .entities import (
    COMMON_ENTITIES,
    SysAppCrashEntity,
    SysLogEntity,
    SysLogErrEntity,
    SysParamEntity,
    SysParamGroupEntity,
    UserEntity,
)
_MAINTENANCE_EXPORTS = {
    "backup_database",
    "database_report",
    "restore_database",
}


def __getattr__(name):
    if name in _MAINTENANCE_EXPORTS:
        import importlib

        value = getattr(importlib.import_module(".maintenance", __name__), name)
        globals()[name] = value
        return value
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")

__all__ = [
    'COMMON_ENTITIES',
    'Table',
    'Column',
    'ColumnDescriptor',
    'get_entity_columns',
    'EntityUtils',
    'get_entity_utils',
    'get_db',
    'db',
    'BaseEntity',
    'IdGenerator',
    'generate_id',
    'DatabaseManager',
    'DATABASE_METRICS',
    'DatabaseMetrics',
    'QueryBuilder',
    'Queryable',
    'query',
    'SqlFunc',
    'Insertable',
    'Updateable',
    'Deleteable',
    'InsertableBuilder',
    'UpdateableBuilder',
    'DeleteableBuilder',
    'LRUCache',
    'serialize_value',
    'deserialize_value',
    'row_to_entity',
    'UserEntity',
    'SysLogEntity',
    'SysLogErrEntity',
    'SysAppCrashEntity',
    'SysParamEntity',
    'SysParamGroupEntity',
    'backup_database',
    'database_report',
    'restore_database',
]
