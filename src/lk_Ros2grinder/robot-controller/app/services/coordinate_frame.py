"""Coordinate conversion between the chassis center and Lightning lidar frame.

Planning, path following and ``/odom_base`` use the chassis center. Lightning's
``map -> base_link`` pose is produced at the lidar center and ``odom_offset``
removes the calibrated lever arm. Any externally supplied initial pose is
therefore a chassis-center pose and must be converted before publishing
``/initialpose``.
"""

from __future__ import annotations

import math
import os
import re


_ODOM_CFG_CANDIDATES = (
    "/home/linaro/hl_ws/install/boustrophedon_navigation/share/"
    "boustrophedon_navigation/config/odom_offset.yaml",
    "/home/linaro/hl_ws/src/boustrophedon_navigation/config/odom_offset.yaml",
    os.path.expanduser("~/hl_ws/install/boustrophedon_navigation/share/"
                       "boustrophedon_navigation/config/odom_offset.yaml"),
)
_DEFAULT_LIDAR_X = -0.3769
_DEFAULT_LIDAR_Y = 0.0315
# /wall_scan_display already uses the same X/Y axes as the Livox point cloud
# consumed by Lightning. The earlier extra +90° rotation made a physically
# correct 0° pose match at -90° in the origin-page point-cloud matcher.
_LIDAR_SCAN_BASE_YAW = 0.0
_NUM = r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)"


def lidar_offsets() -> tuple[float, float]:
    """Read the live calibrated ``lidar_x/lidar_y`` without hard-coding them."""
    for path in _ODOM_CFG_CANDIDATES:
        try:
            with open(path, encoding="utf-8") as stream:
                text = stream.read()
        except OSError:
            continue
        x = re.search(rf"^\s*lidar_x:\s*({_NUM})", text, re.M)
        y = re.search(rf"^\s*lidar_y:\s*({_NUM})", text, re.M)
        if x and y:
            values = float(x.group(1)), float(y.group(1))
            if all(math.isfinite(value) for value in values):
                return values
    return _DEFAULT_LIDAR_X, _DEFAULT_LIDAR_Y


def base_to_lidar(x: float, y: float, yaw: float) -> tuple[float, float]:
    """Convert chassis-center map coordinates to Lightning lidar coordinates."""
    lx, ly = lidar_offsets()
    c, s = math.cos(yaw), math.sin(yaw)
    return x + lx * c - ly * s, y + lx * s + ly * c


def lidar_scan_to_base(scan: dict) -> list[list[float]]:
    """Convert a Livox LaserScan into chassis-center ``base_link`` points."""
    angle = float(scan["angle_min"])
    increment = float(scan["angle_increment"])
    range_min = float(scan["range_min"])
    range_max = float(scan["range_max"])
    lidar_x, lidar_y = lidar_offsets()
    cos_offset = math.cos(_LIDAR_SCAN_BASE_YAW)
    sin_offset = math.sin(_LIDAR_SCAN_BASE_YAW)
    points = []
    for raw_range in scan["ranges"]:
        distance = float(raw_range)
        if math.isfinite(distance) and range_min <= distance <= range_max:
            lx = distance * math.cos(angle)
            ly = distance * math.sin(angle)
            bx = cos_offset * lx - sin_offset * ly - lidar_x
            by = sin_offset * lx + cos_offset * ly - lidar_y
            points.append([round(bx, 3), round(by, 3)])
        angle += increment
    return points
