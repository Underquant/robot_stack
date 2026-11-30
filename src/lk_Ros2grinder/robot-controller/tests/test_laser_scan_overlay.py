"""Tests for the localization-page laser scan endpoint payload."""

import math

import app.services.coordinate_frame as coordinate_frame
from app.services.coordinate_frame import lidar_scan_to_base


def test_scan_points_are_finite_and_rotated_into_base_frame():
    scan = {
        "angle_min": 0.0,
        "angle_increment": math.pi / 2.0,
        "range_min": 0.2,
        "range_max": 20.0,
        "ranges": [2.0, float("inf"), 0.1, 3.0],
    }

    points = lidar_scan_to_base(scan)

    assert len(points) == 2
    assert points[0] == [2.377, -0.032]
    assert points[1] == [0.377, -3.031]


def test_scan_rejects_non_finite_ranges():
    scan = {
        "angle_min": 0.0,
        "angle_increment": 0.1,
        "range_min": 0.2,
        "range_max": 20.0,
        "ranges": [float("nan"), float("inf"), float("-inf")],
    }
    assert lidar_scan_to_base(scan) == []


def test_scan_uses_live_lidar_offsets(monkeypatch):
    monkeypatch.setattr(coordinate_frame, "lidar_offsets", lambda: (0.25, -0.5))
    scan = {
        "angle_min": 0.0,
        "angle_increment": 0.1,
        "range_min": 0.2,
        "range_max": 20.0,
        "ranges": [2.0],
    }
    assert coordinate_frame.lidar_scan_to_base(scan) == [[1.75, 0.5]]
