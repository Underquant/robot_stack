"""sbkit.models — 机型 profile 加载与业务模块插件注册表"""

from .profile import (
    apply_profile,
    current_profile,
    current_robot_type,
    lidars_file,
    list_models,
    load_lidars,
    models_dir,
    resolve_lidar,
    resolve_model,
    rollback_profile,
    set_models_dir,
)
from .registry import (
    all_modules,
    clear_modules,
    enabled_modules,
    get_module,
    register_module,
)

__all__ = [
    'apply_profile',
    'current_profile',
    'current_robot_type',
    'lidars_file',
    'list_models',
    'load_lidars',
    'models_dir',
    'resolve_lidar',
    'resolve_model',
    'rollback_profile',
    'set_models_dir',
    'all_modules',
    'clear_modules',
    'enabled_modules',
    'get_module',
    'register_module',
]
