"""
机械臂竖直墙面（x 恒定）平面图形轨迹的纯几何层。

结论：本模块只生成「直线 / 折线 / 矩形 / 正方形 / 圆弧 / 圆」的点列与建议节拍，
**不含逆运动学与机械臂驱动**；机械臂侧拿到目标位姿后自行逆解（与 ``grasp_planning.py``
的分工一致，见 ``docs/CALIBRATION.md``）。Android 端在
``commonArm/ArmPlaneTrajectory.kt`` 里把同一套点列逐点逆解成关节角，两端形状与公式同构。

口径与单位：
- 平面：x 恒定的竖直墙面，平面内坐标为 (y 左右, z 上下)；角度 0° 指向 +Y、逆时针为正；
- **本模块用 SI**（长度 m、时间 s、速度 m/s、加速度 m/s²），遵循 ``sbkit.ros`` 约定；
  Android 端为对齐面板 UI 用 mm。换算 ``MM_PER_M = 1000``，可用 ``plane_point_from_mm()``；
- 圆弧是**等角离散折线逼近**，不是控制器级连续圆弧插补；点与点之间也没有关节空间插补，
  ``time_seconds`` 只是按标称弧长算的建议节拍，下发由业务侧控制器负责。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum
from typing import Sequence

MM_PER_M = 1000.0


class PlaneShape(str, Enum):
    """图形类型，与 Android ``ArmPlaneShape`` 一一对应。"""

    LINE = "line"
    POLYLINE = "polyline"
    RECTANGLE = "rectangle"
    SQUARE = "square"
    ARC = "arc"
    CIRCLE = "circle"


@dataclass(frozen=True)
class PlanePoint:
    """墙面平面内的一个标称点 (m)。"""

    y_m: float
    z_m: float


@dataclass(frozen=True)
class PlaneTrajectoryPoint:
    """轨迹点：标称坐标 + 累计弧长 + 建议执行时刻。"""

    index: int
    y_m: float
    z_m: float
    distance_m: float
    time_seconds: float


@dataclass(frozen=True)
class PlaneTrajectory:
    """图形轨迹（不含关节角，逆解由机械臂侧完成）。"""

    shape: PlaneShape
    wall_x_m: float
    points: tuple[PlaneTrajectoryPoint, ...]
    total_length_m: float
    duration_seconds: float

    def target_positions(self) -> tuple[tuple[float, float, float], ...]:
        """可直接交给逆解器的 (x, y, z) 目标位姿序列 (m)。"""
        return tuple((self.wall_x_m, p.y_m, p.z_m) for p in self.points)


def plane_point_from_mm(y_mm: float, z_mm: float) -> PlanePoint:
    """Android / 面板 UI 的 mm 坐标 → SI 坐标。"""
    return PlanePoint(y_mm / MM_PER_M, z_mm / MM_PER_M)


def _positive(value: float, name: str) -> None:
    if not math.isfinite(value) or value <= 0.0:
        raise ValueError(f"{name} must be a positive finite value")


class PlanePath:
    """墙面图形点列的纯几何生成，对应 Android ``ArmPlanePath``（单位由 mm 换成 m）。"""

    DEFAULT_STEP_M = 0.01
    MIN_ARC_SEGMENTS = 16

    @staticmethod
    def line(
        from_point: PlanePoint,
        to_point: PlanePoint,
        step_m: float = DEFAULT_STEP_M,
    ) -> list[PlanePoint]:
        """直线段密化：首点/末点精确不变，段数 = ceil(长度 / 步长)，至少 1 段。"""
        _positive(step_m, "step_m")
        dy = to_point.y_m - from_point.y_m
        dz = to_point.z_m - from_point.z_m
        segments = max(1, math.ceil(math.hypot(dy, dz) / step_m))
        return [
            PlanePoint(
                from_point.y_m + dy * i / segments,
                from_point.z_m + dz * i / segments,
            )
            for i in range(segments + 1)
        ]

    @staticmethod
    def polyline(
        vertices: Sequence[PlanePoint],
        step_m: float = DEFAULT_STEP_M,
        closed: bool = False,
    ) -> list[PlanePoint]:
        """逐边密化并去掉重复连接点；closed=True 时追加末顶点→首顶点，首末点重合。"""
        if len(vertices) < 2:
            raise ValueError("polyline needs at least 2 vertices")
        ring = list(vertices) + ([vertices[0]] if closed else [])
        out: list[PlanePoint] = []
        for i in range(len(ring) - 1):
            segment = PlanePath.line(ring[i], ring[i + 1], step_m)
            out.extend(segment if not out else segment[1:])
        return out

    @staticmethod
    def rectangle(
        center_y_m: float,
        center_z_m: float,
        width_m: float,
        height_m: float,
        step_m: float = DEFAULT_STEP_M,
        closed: bool = True,
    ) -> list[PlanePoint]:
        """矩形（中心 + 全宽/全高），默认闭合一圈；顶点顺序 左下→右下→右上→左上。"""
        _positive(width_m, "width_m")
        _positive(height_m, "height_m")
        hy = width_m / 2.0
        hz = height_m / 2.0
        return PlanePath.polyline(
            [
                PlanePoint(center_y_m - hy, center_z_m - hz),
                PlanePoint(center_y_m + hy, center_z_m - hz),
                PlanePoint(center_y_m + hy, center_z_m + hz),
                PlanePoint(center_y_m - hy, center_z_m + hz),
            ],
            step_m,
            closed,
        )

    @staticmethod
    def square(
        center_y_m: float,
        center_z_m: float,
        side_m: float,
        step_m: float = DEFAULT_STEP_M,
        closed: bool = True,
    ) -> list[PlanePoint]:
        """正方形：等边矩形。"""
        return PlanePath.rectangle(center_y_m, center_z_m, side_m, side_m, step_m, closed)

    @staticmethod
    def arc(
        center_y_m: float,
        center_z_m: float,
        radius_m: float,
        start_deg: float = 0.0,
        sweep_deg: float = 360.0,
        step_m: float = DEFAULT_STEP_M,
        min_segments: int = MIN_ARC_SEGMENTS,
    ) -> list[PlanePoint]:
        """圆弧等角离散；sweep_deg 为负时顺时针，±360° 时首末点重合。"""
        _positive(radius_m, "radius_m")
        _positive(step_m, "step_m")
        if min_segments < 3:
            raise ValueError("min_segments must be >= 3")
        if not math.isfinite(start_deg) or not math.isfinite(sweep_deg):
            raise ValueError("angles must be finite")
        if sweep_deg == 0.0 or abs(sweep_deg) > 360.0:
            raise ValueError("0 < |sweep_deg| <= 360 required")
        arc_length = radius_m * math.radians(abs(sweep_deg))
        segments = max(min_segments, math.ceil(arc_length / step_m))
        return [
            PlanePoint(
                center_y_m + radius_m * math.cos(math.radians(start_deg + sweep_deg * i / segments)),
                center_z_m + radius_m * math.sin(math.radians(start_deg + sweep_deg * i / segments)),
            )
            for i in range(segments + 1)
        ]

    @staticmethod
    def circle(
        center_y_m: float,
        center_z_m: float,
        radius_m: float,
        step_m: float = DEFAULT_STEP_M,
        start_deg: float = 0.0,
        min_segments: int = MIN_ARC_SEGMENTS,
    ) -> list[PlanePoint]:
        """整圆：360° 圆弧，首末点重合。"""
        return PlanePath.arc(
            center_y_m, center_z_m, radius_m, start_deg, 360.0, step_m, min_segments
        )


def cumulative_distances(points: Sequence[PlanePoint]) -> list[float]:
    """从首点起的累计标称弧长 (m)。"""
    out = [0.0]
    for i in range(1, len(points)):
        out.append(
            out[-1]
            + math.hypot(
                points[i].y_m - points[i - 1].y_m,
                points[i].z_m - points[i - 1].z_m,
            )
        )
    return out


def plane_time_table(
    distances_m: Sequence[float],
    speed_m_per_s: float,
    accel_m_per_s2: float = 0.0,
) -> list[float]:
    """
    按累计弧长生成建议时刻：匀速，或对称梯形加减速（长度不足时退化为三角形）。
    与 Android ``ArmPlaneTrajectoryGenerator.timeTable`` 同一公式，首点 0、时间严格递增。
    """
    if not distances_m:
        raise ValueError("distances_m must not be empty")
    if any(b < a for a, b in zip(distances_m, distances_m[1:])):
        raise ValueError("distances_m must be non-decreasing")
    _positive(speed_m_per_s, "speed_m_per_s")
    if not math.isfinite(accel_m_per_s2) or accel_m_per_s2 < 0.0:
        raise ValueError("accel_m_per_s2 must be >= 0")
    total = distances_m[-1]
    if total <= 0.0 or accel_m_per_s2 <= 0.0:
        return [s / speed_m_per_s for s in distances_m]

    accel_dist = speed_m_per_s * speed_m_per_s / (2.0 * accel_m_per_s2)
    if 2.0 * accel_dist >= total:
        peak = math.sqrt(accel_m_per_s2 * total)
        t_total = 2.0 * peak / accel_m_per_s2
        return [
            math.sqrt(2.0 * s / accel_m_per_s2)
            if s <= total / 2.0
            else t_total - math.sqrt(2.0 * max(0.0, total - s) / accel_m_per_s2)
            for s in distances_m
        ]
    t_acc = speed_m_per_s / accel_m_per_s2
    t_total = 2.0 * t_acc + (total - 2.0 * accel_dist) / speed_m_per_s

    def time_at(s: float) -> float:
        if s <= accel_dist:
            return math.sqrt(2.0 * s / accel_m_per_s2)
        if s >= total - accel_dist:
            return t_total - math.sqrt(2.0 * max(0.0, total - s) / accel_m_per_s2)
        return t_acc + (s - accel_dist) / speed_m_per_s

    return [time_at(s) for s in distances_m]


def build_plane_trajectory(
    points: Sequence[PlanePoint],
    *,
    wall_x_m: float,
    shape: PlaneShape = PlaneShape.POLYLINE,
    speed_m_per_s: float = 0.05,
    accel_m_per_s2: float = 0.0,
) -> PlaneTrajectory:
    """
    把点列包装成带累计弧长与建议节拍的轨迹；**不做逆解**。

    ``target_positions()`` 返回 (x, y, z) (m) 序列，交给机械臂侧逆解器；
    Android 端对应入口是 ``ArmPlaneTrajectoryGenerator.generate(...)``。
    """
    if len(points) < 2:
        raise ValueError("trajectory needs at least 2 points")
    _positive(wall_x_m, "wall_x_m")
    _positive(speed_m_per_s, "speed_m_per_s")
    if not math.isfinite(accel_m_per_s2) or accel_m_per_s2 < 0.0:
        raise ValueError("accel_m_per_s2 must be >= 0")

    distances = cumulative_distances(points)
    times = plane_time_table(distances, speed_m_per_s, accel_m_per_s2)
    trajectory_points = tuple(
        PlaneTrajectoryPoint(
            index=i,
            y_m=p.y_m,
            z_m=p.z_m,
            distance_m=distances[i],
            time_seconds=times[i],
        )
        for i, p in enumerate(points)
    )
    return PlaneTrajectory(
        shape=shape,
        wall_x_m=wall_x_m,
        points=trajectory_points,
        total_length_m=distances[-1],
        duration_seconds=times[-1],
    )
