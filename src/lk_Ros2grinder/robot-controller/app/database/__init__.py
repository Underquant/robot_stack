"""数据库模块 - 提供 SQLite 数据库操作接口"""

from sbkit import EntityUtils, get_entity_utils, BaseEntity, DatabaseManager
from sbkit.commonDb import db
from .entities import (
    UserEntity, TaskEntity, TaskItemEntity, TaskPlanEntity,
    TaskItemActionEntity, TaskLogEntity, TaskWorkEntity, ReportDailyStatsEntity,
    SweepRecordEntity, SysLogEntity, SysLogErrEntity, SysAppCrashEntity,
    SysParamEntity, SysParamGroupEntity,
)

# 显式注册实体类（替代 sbCommon 自动扫描，消除反向依赖）
DatabaseManager.register_entities(
    UserEntity, TaskEntity, TaskItemEntity, TaskPlanEntity,
    TaskItemActionEntity, TaskLogEntity, TaskWorkEntity, ReportDailyStatsEntity,
    SweepRecordEntity, SysLogEntity, SysLogErrEntity, SysAppCrashEntity,
    SysParamEntity, SysParamGroupEntity,
)

__all__ = [
    'EntityUtils',
    'db',
    'get_entity_utils',
    'BaseEntity',
    'DatabaseManager',
    'UserEntity',
    'TaskEntity',
    'TaskItemEntity',
    'TaskPlanEntity',
    'TaskItemActionEntity',
    'TaskLogEntity',
    'TaskWorkEntity',
    'ReportDailyStatsEntity',
    'SweepRecordEntity',
    'SysLogEntity',
    'SysLogErrEntity',
    'SysAppCrashEntity',
    'SysParamEntity',
    'SysParamGroupEntity',
]
