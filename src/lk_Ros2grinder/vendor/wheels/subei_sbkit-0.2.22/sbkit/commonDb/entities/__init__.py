"""系统核心实体类"""

from .user import UserEntity
from .sys_log import SysLogEntity
from .sys_log_err import SysLogErrEntity
from .sys_app_crash import SysAppCrashEntity
from .sys_param import SysParamEntity
from .sys_param_group import SysParamGroupEntity

COMMON_ENTITIES = (
    UserEntity,
    SysLogEntity,
    SysLogErrEntity,
    SysAppCrashEntity,
    SysParamEntity,
    SysParamGroupEntity,
)

__all__ = [
    'COMMON_ENTITIES',
    'UserEntity',
    'SysLogEntity',
    'SysLogErrEntity',
    'SysAppCrashEntity',
    'SysParamEntity',
    'SysParamGroupEntity',
]
