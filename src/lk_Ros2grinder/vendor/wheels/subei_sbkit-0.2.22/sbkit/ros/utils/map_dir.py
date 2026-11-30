"""地图目录解析 — 抽到独立工具模块，避免 mapArea / mapPoint / mapLoc 反向 import 路由模块 map.py

位于本库内：只依赖本库自身的常量与状态，供上层工程的 HTTP 路由与云端模块共用。
（同样受 Cython 编译，函数签名不写类型注解，理由见 job_utils 模块头）
"""

import os

from ..config import MAP_SAVE_DIR
from ..state import robot_state


def get_map_root():
    """地图根目录 = 当前地图保存路径(缺省 MAP_SAVE_DIR)

    统一 `robot_state.map_save_path or MAP_SAVE_DIR` 这一兜底表达式。
    """
    return robot_state.map_save_path or MAP_SAVE_DIR


def get_map_dir(map_name):
    """地图目录 = <当前地图保存路径(缺省 MAP_SAVE_DIR)>/<map_name>"""
    return os.path.join(get_map_root(), map_name)
