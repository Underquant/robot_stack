"""带朝向的矩形区域——几何工具。

移植自 robot_actions/coverage_geom.py 的 _region_axes/_region_corners 思路
（2026-09-13 从 segment_planner.py 拆出的版本），但本模块只处理矩形，不做
任意多边形的通用裁剪：App 传来的 4 个顶点被当作"已经转好朝向的矩形角点"，
不验证它们是否严格构成矩形（输入噪声容忍度与原实现一致——用 p0→p1、p0→p2
推轴，再整体投影取包围盒，等价于把输入"捋直"成贴合自身边的矩形）。

坐标系说明：
  world 系：地图的世界坐标 (x, y)，米。
  local 系（矩形自身轴）：u 沿矩形一条边（p0→p1 方向），v 垂直于 u 且指向
  p2 一侧；local 系下矩形是轴对齐的 [a_min, a_max] x [b_min, b_max]。

这一层只负责"矩形角点 ↔ (u, v, 局部范围)"的转换，不涉及 OccupancyGrid 或
CoveragePlanner 的内部数据结构——保持与 coverage_geom.py 一致的"纯几何、
可单测"风格。
"""
import math
from dataclasses import dataclass
from typing import Sequence, Tuple

import numpy as np


def _unit(dx, dy, fallback=(1.0, 0.0)):
    """向量 → 单位向量；长度退化(≈0)时取 fallback（与 coverage_geom._unit 一致）。"""
    n = math.hypot(dx, dy)
    if n < 1e-9:
        return fallback
    return (dx / n, dy / n)


@dataclass
class OrientedRect:
    """带朝向的矩形：原点 + 两条自身轴（单位向量）+ 局部坐标范围。

    corners（世界坐标，顺序 [左下, 右下, 右上, 左上]，对应 local 系的
    (a_min,b_min) (a_max,b_min) (a_max,b_max) (a_min,b_max)）由 to_world() 求。
    轴对齐矩形是本结构的特例：u=(1,0), v=(0,1)。
    """
    origin: Tuple[float, float]   # 局部系原点在世界坐标中的位置（取输入第一个点）
    u: Tuple[float, float]        # 局部系 u 轴方向（世界坐标下的单位向量）
    v: Tuple[float, float]        # 局部系 v 轴方向（世界坐标下的单位向量，与 u 正交）
    a_min: float
    a_max: float
    b_min: float
    b_max: float

    def to_world(self, a, b):
        ox, oy = self.origin
        ux, uy = self.u
        vx, vy = self.v
        return (ox + a * ux + b * vx, oy + a * uy + b * vy)

    def corners(self):
        return [self.to_world(self.a_min, self.b_min), self.to_world(self.a_max, self.b_min),
                self.to_world(self.a_max, self.b_max), self.to_world(self.a_min, self.b_max)]

    def to_local(self, x, y):
        """世界坐标 → 局部 (a, b)。支持标量或 numpy 数组（用于网格裁剪的批量投影）。"""
        ox, oy = self.origin
        ux, uy = self.u
        vx, vy = self.v
        dx, dy = x - ox, y - oy
        return dx * ux + dy * uy, dx * vx + dy * vy

    def contains_mask(self, x, y):
        """world 坐标数组 (x, y) → 布尔掩码：是否落在矩形局部范围内（含边界）。"""
        a, b = self.to_local(x, y)
        return (a >= self.a_min) & (a <= self.a_max) & (b >= self.b_min) & (b <= self.b_max)

    @property
    def angle_rad(self):
        """u 轴相对世界坐标 x 轴的角度（弧度）——即矩形的朝向。"""
        return math.atan2(self.u[1], self.u[0])

    @property
    def size(self):
        """(沿u边长, 沿v边长)，米。"""
        return (self.a_max - self.a_min, self.b_max - self.b_min)


def oriented_rect_from_points(points: Sequence[Tuple[float, float]]) -> OrientedRect:
    """4 个顶点（世界坐标，米；相邻点依次排列，顺时针或逆时针均可）→ OrientedRect。

    与 coverage_geom._region_axes/_region_corners 同一套做法：
      u 轴取 p0→p1 方向；v 轴与 u 正交，取朝向 p2 一侧的那个方向；
      所有点投影到 (u, v) 后取包围盒——对输入已经是矩形的情况，这一步相当于
      用边方向"校直"，吸收掉顶点误差，不要求输入严格是矩形。
    少于 3 个点时退化为世界坐标轴对齐（u=(1,0), v=(0,1)）。
    """
    pts = [(float(p[0]), float(p[1])) for p in points]
    if len(pts) < 3:
        u, v = (1.0, 0.0), (0.0, 1.0)
    else:
        p0, p1, p2 = pts[0], pts[1], pts[2]
        ux, uy = _unit(p1[0] - p0[0], p1[1] - p0[1])
        vx, vy = -uy, ux
        if (p2[0] - p0[0]) * vx + (p2[1] - p0[1]) * vy < 0:
            vx, vy = -vx, -vy
        u, v = (ux, uy), (vx, vy)

    p0 = pts[0]

    def proj(x, y):
        dx, dy = x - p0[0], y - p0[1]
        return dx * u[0] + dy * u[1], dx * v[0] + dy * v[1]

    a_min = a_max = b_min = b_max = 0.0   # p0 在局部系里就是原点，从 0 起算
    for x, y in pts[1:]:
        a, b = proj(x, y)
        a_min, a_max = min(a_min, a), max(a_max, a)
        b_min, b_max = min(b_min, b), max(b_max, b)

    return OrientedRect(origin=p0, u=u, v=v, a_min=a_min, a_max=a_max, b_min=b_min, b_max=b_max)


def oriented_rect_from_aabb(x0: float, y0: float, x1: float, y1: float) -> OrientedRect:
    """向后兼容：旧的世界坐标轴对齐矩形 (x0,y0,x1,y1) → OrientedRect（u=(1,0), v=(0,1)）。"""
    x0, x1 = (x0, x1) if x0 <= x1 else (x1, x0)
    y0, y1 = (y0, y1) if y0 <= y1 else (y1, y0)
    return OrientedRect(origin=(x0, y0), u=(1.0, 0.0), v=(0.0, 1.0),
                        a_min=0.0, a_max=x1 - x0, b_min=0.0, b_max=y1 - y0)


def as_oriented_rect(region) -> OrientedRect:
    """统一入口：region 可以是旧式 (x0,y0,x1,y1) 四元组，也可以是 4 个顶点的点列表。

    用元素个数和元素类型区分：4 个标量 → 轴对齐四元组；4 个 (x,y) 点 → 顶点列表。
    不支持的形状直接抛 ValueError，避免静默按错误的格式解析坐标。
    """
    seq = list(region)
    if len(seq) == 4 and all(np.isscalar(v) for v in seq):
        x0, y0, x1, y1 = (float(v) for v in seq)
        return oriented_rect_from_aabb(x0, y0, x1, y1)
    if len(seq) == 4 and all(hasattr(v, '__len__') and len(v) >= 2 for v in seq):
        return oriented_rect_from_points(seq)
    raise ValueError(f'region 必须是 (x0,y0,x1,y1) 四元组或 4 个顶点的列表，收到: {region!r}')
