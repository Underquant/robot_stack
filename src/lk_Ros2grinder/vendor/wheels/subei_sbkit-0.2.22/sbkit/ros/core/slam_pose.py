"""Pure helpers for choosing valid SLAM start/end annotation poses.

lightning writes the authoritative SLAM start pose to ``index.txt``:

    start x y z qx qy qz qw

``robot_state.map_x/map_y`` is normally the save-time pose, but it can still
carry the previous map's coordinates immediately after switching maps.  These
helpers keep the map post-processing independent from ROS so the coordinate
contract can be tested directly.
"""

from __future__ import annotations

import json
import math
import os
from dataclasses import dataclass


@dataclass(frozen=True)
class ResolvedPose:
    x: float
    y: float
    yaw: float
    source: str
    detail: str = ""


def _finite_pose(x: float, y: float, yaw: float) -> bool:
    return all(math.isfinite(value) for value in (x, y, yaw))


def read_slam_functional_start(map_dir: str) -> ResolvedPose | None:
    """Read the functional start pose written by lightning."""
    path = os.path.join(map_dir, "index.txt")
    try:
        with open(path, "r", encoding="utf-8") as handle:
            lines = handle.readlines()
    except OSError:
        return None

    for line in lines:
        parts = line.strip().split()
        if not parts or parts[0] != "start" or len(parts) < 8:
            continue
        try:
            x, y = float(parts[1]), float(parts[2])
            qx, qy, qz, qw = (float(value) for value in parts[4:8])
            yaw = math.atan2(
                2.0 * (qw * qz + qx * qy),
                1.0 - 2.0 * (qy * qy + qz * qz),
            )
        except ValueError:
            continue
        if not _finite_pose(x, y, yaw):
            continue
        return ResolvedPose(
            x=x,
            y=y,
            yaw=yaw,
            source="index",
            detail="index.txt functional start",
        )
    return None


def _map_bounds(map_dir: str) -> tuple[float, float, float, float] | None:
    path = os.path.join(map_dir, "map_boundary.json")
    try:
        with open(path, "r", encoding="utf-8") as handle:
            info = (json.load(handle) or {}).get("map_info") or {}
        origin_x = float(info["origin_x"])
        origin_y = float(info["origin_y"])
        resolution = float(info["resolution"])
        width_m = float(info["width_m"])
        height_m = float(info["height_m"])
    except (OSError, ValueError, TypeError, KeyError, json.JSONDecodeError):
        return None
    if not all(
        math.isfinite(value)
        for value in (origin_x, origin_y, resolution, width_m, height_m)
    ):
        return None
    if resolution <= 0.0 or width_m <= 0.0 or height_m <= 0.0:
        return None
    return origin_x, origin_y, origin_x + width_m, origin_y + height_m


def pose_inside_map(map_dir: str, x: float, y: float) -> bool:
    """Return whether XY lies inside the saved PGM canvas.

    A missing/incomplete boundary file keeps backward compatibility and does not
    reject a finite pose.  New maps always create map_boundary.json before the
    annotation step.
    """
    if not math.isfinite(x) or not math.isfinite(y):
        return False
    bounds = _map_bounds(map_dir)
    if bounds is None:
        return True
    min_x, min_y, max_x, max_y = bounds
    return min_x <= x <= max_x and min_y <= y <= max_y


def resolve_start_pose(
    map_dir: str,
    snapshot: tuple[float, float, float],
) -> ResolvedPose:
    """Prefer the SLAM functional start, then fall back to the state snapshot."""
    slam_start = read_slam_functional_start(map_dir)
    if slam_start is not None and pose_inside_map(map_dir, slam_start.x, slam_start.y):
        return slam_start

    snapshot_pose = ResolvedPose(
        x=float(snapshot[0]),
        y=float(snapshot[1]),
        yaw=float(snapshot[2]),
        source="state_snapshot",
        detail="robot_state slam_start snapshot",
    )
    if (
        _finite_pose(snapshot_pose.x, snapshot_pose.y, snapshot_pose.yaw)
        and pose_inside_map(map_dir, snapshot_pose.x, snapshot_pose.y)
    ):
        return snapshot_pose

    raise ValueError("无法确定有效建图起点: index.txt 与 robot_state 均无效")


def resolve_end_pose(
    map_dir: str,
    snapshot: tuple[float, float, float],
    start: ResolvedPose,
) -> ResolvedPose:
    """Keep the save-time pose only when it is finite and inside the map canvas."""
    x, y, yaw = (float(value) for value in snapshot)
    if _finite_pose(x, y, yaw) and pose_inside_map(map_dir, x, y):
        return ResolvedPose(
            x=x,
            y=y,
            yaw=yaw,
            source="save_snapshot",
            detail="robot_state save-time pose",
        )
    return ResolvedPose(
        x=start.x,
        y=start.y,
        yaw=start.yaw,
        source="start_fallback",
        detail="save-time pose invalid or outside map; end falls back to start",
    )
