"""ROS 状态与消息管理"""

from .robot_state import robot_state, RobotMode, RobotStatus, set_grinder_params_provider
from .robot_err import robot_err, ErrorLevel
from .robot_msg import robot_msg
from .robot_utils import (
    build_status_data, log_move_action, log_stop_action,
    quaternion_to_yaw, get_mode_direction, sanitize_float, sanitize_floats,
)
from .robot_actions import action_fb
from . import log_events  # 车机节点日志事件桥 (订阅侧在 core/ros_twist, 落库由上层工程注册回调)
from . import simulation  # 模拟模式数据生成（单独模块，按需显式导入内部函数）

__all__ = [
    'robot_state',
    'RobotMode',
    'RobotStatus',
    'set_grinder_params_provider',
    'robot_err',
    'ErrorLevel',
    'robot_msg',
    'robot_utils',
    'build_status_data',
    'log_move_action',
    'log_stop_action',
    'quaternion_to_yaw',
    'get_mode_direction',
    'sanitize_float',
    'sanitize_floats',
    'action_fb',
    'log_events',
    'simulation',
]
