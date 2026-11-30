"""ROS 指令模块 — 导航、定位、建图、区域作业（按主控资料以话题/action 下发）"""

from .action_base import ActionClientBase
from .action_nav import send_nav_command, CMD_NAV_GOTO, CMD_NAV_STOP
from .action_loc import (
    send_loc_command,
    CMD_LOC_START, CMD_LOC_CANCEL, CMD_LOC_SWITCH, CMD_LOC_REPUBLISH,
)
from .action_region import (
    send_region_command,
    CMD_REGION_PUBLISH, CMD_REGION_VARIANT, CMD_REGION_START, CMD_REGION_STOP,
    CMD_REGION_RESUME, CMD_REGION_CLEAR, CMD_REGION_PARAMS, CMD_REGION_OBSTACLE,
    CMD_REGION_ABORT,
)
from .action_slam import (
    send_command as send_slam_command,
    CMD_START_MAPPING, CMD_STOP_MAPPING, CMD_SAVE_MAP,
    stop_slam_without_save,
)
from .action_timeout import check as check_action_timeout
from ..utils.map_converter import load_map_from_file

__all__ = [
    'ActionClientBase',
    'action_nav',
    'action_loc',
    'action_region',
    'action_slam',
    'send_nav_command',
    'CMD_NAV_GOTO',
    'CMD_NAV_STOP',
    'send_loc_command',
    'CMD_LOC_START',
    'CMD_LOC_CANCEL',
    'CMD_LOC_SWITCH',
    'CMD_LOC_REPUBLISH',
    'send_region_command',
    'CMD_REGION_PUBLISH',
    'CMD_REGION_VARIANT',
    'CMD_REGION_START',
    'CMD_REGION_STOP',
    'CMD_REGION_RESUME',
    'CMD_REGION_CLEAR',
    'CMD_REGION_PARAMS',
    'CMD_REGION_OBSTACLE',
    'CMD_REGION_ABORT',
    'send_slam_command',
    'CMD_START_MAPPING',
    'CMD_STOP_MAPPING',
    'CMD_SAVE_MAP',
    'load_map_from_file',
    'stop_slam_without_save',
    'check_action_timeout',
]
