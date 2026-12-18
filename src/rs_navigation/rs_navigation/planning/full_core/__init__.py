"""车机完整覆盖规划内核（从 coverage_planner_ws 原样移植，无 ROS 依赖）。

来源: /home/wen/Downloads/coverage_planner_ws.zip → core/
  - planner.py        CoveragePlanner / PlanRequest / PlanResult（24 方案入口与裁剪/进段）
  - plan_geometry.py  弓字 s_rote / 螺旋 o_rote 几何
  - coverage_geom.py  区域坐标系、四边形内缩、贴边补扫、多边形掩码
  - plan_grid.py      障碍膨胀 + 4 邻域 A* + 拉直
  - plan_detour.py    DetourTrimmer 绕障 / 自交叉修复 / 进段路线
  - path_planner.py   对外转出 facade
  - map_io.py         PGM/YAML 读取与规划掩码

坐标口径: occ_map 第 0 行是世界 y 最大的一行（图像顶部），
          world_to_px 用 row = height-1-(wy-oy)/res。
          与本栈 OccupancyGrid（第 0 行在底部）相反，适配见 ../full_coverage.py。

本包不直接被 ROS 节点使用，统一经 ../full_coverage.py 适配成本栈 Plan/Step。
"""
from .planner import CoveragePlanner, PlanRequest, PlanResult, PlanError  # noqa: F401

__all__ = ['CoveragePlanner', 'PlanRequest', 'PlanResult', 'PlanError']
