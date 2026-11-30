#!/usr/bin/env python3
# -*- coding: utf-8 -*-
#
# Copyright 2025 <Ming2zun:https://github.com/Ming2zun/Pure-tracking-slam-automatic-navigation-system>
#                <喵了个水蓝蓝:https://www.bilibili.com/video/BV1kzEwzuEFw?spm_id_from=333.788.videopod.sections&vd_source=134c12873ff478ea447a06d652426f8f>
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# 移植自车机 hl_ws/src/boustrophedon_navigation/boustrophedon_navigation/path_planner.py
# (2026-09-06, 与 robot_actions.segment_planner 配套使用; 纯几何牛耕, 无避障)
#
# 2026-09-13 拆分: 原文件约 1180 行, 几何 / 栅格 A* / 绕障 trimmer 三块混在一起。
# 按顶层节点边界原样搬出, 本文件只做转出(facade), 代码一行未改:
#   plan_geometry.py  纯几何与坐标换算: Coordinateself, world_to_px, px_center_world
#   plan_grid.py      栅格障碍判定 + A* / 直线化: _cell_blocked ... _free_component_labels
#   plan_detour.py    增量绕障: DetourTrimmer, plan_free_route, plan_axial_route
# 外部引用点 (nav_server: from ..path_planner import plan_free_route;
#            segment_planner: from .path_planner import ...) 保持不变。
# 只转出 __all__ 里的公共名: 私有名(_cell_blocked / _grid_detour / _padded_blocked / ...)
# 不在这里再转一手 —— 包内唯一需要它们的是 plan_detour, 它直接 from .plan_grid import。
from .plan_geometry import (  # noqa: F401
    Coordinateself, compact_collinear_points, densify_segment,
    px_center_world, world_to_px,
)
from .plan_grid import inflate_mask  # noqa: F401
from .plan_detour import (  # noqa: F401
    DetourTrimmer,
    compact_obstacle_detours,
    path_crossing_pairs,
    plan_axial_route,
    plan_free_route,
    repair_self_crossings,
)

__all__ = [
    "Coordinateself", "world_to_px", "px_center_world", "densify_segment",
    "compact_collinear_points",
    "DetourTrimmer", "compact_obstacle_detours",
    "path_crossing_pairs", "repair_self_crossings",
    "plan_free_route", "plan_axial_route",
    "inflate_mask",
]
