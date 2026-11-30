"""Geometry primitives shared by grasp pose and object detections."""

from __future__ import annotations

import math
from collections.abc import Sequence


def xywh_to_xyxy(bbox: Sequence[float]) -> list[float]:
    x, y, width, height = bbox
    return [
        x - width / 2,
        y - height / 2,
        x + width / 2,
        y + height / 2,
    ]


def calculate_iou(box1: Sequence[float], box2: Sequence[float]) -> float:
    x1_min, y1_min, x1_max, y1_max = box1
    x2_min, y2_min, x2_max, y2_max = box2

    inter_x_min = max(x1_min, x2_min)
    inter_y_min = max(y1_min, y2_min)
    inter_x_max = min(x1_max, x2_max)
    inter_y_max = min(y1_max, y2_max)

    inter_width = max(0.0, inter_x_max - inter_x_min)
    inter_height = max(0.0, inter_y_max - inter_y_min)
    inter_area = inter_width * inter_height

    area1 = max(0.0, x1_max - x1_min) * max(0.0, y1_max - y1_min)
    area2 = max(0.0, x2_max - x2_min) * max(0.0, y2_max - y2_min)
    union_area = area1 + area2 - inter_area
    return inter_area / union_area if union_area else 0.0


def box_has_area(box: Sequence[float]) -> bool:
    return box[2] > box[0] and box[3] > box[1]


def box_center_distance_to_box(
    point_box: Sequence[float],
    target_box: Sequence[float],
) -> float:
    center_x = (point_box[0] + point_box[2]) / 2.0
    center_y = (point_box[1] + point_box[3]) / 2.0
    dx = max(target_box[0] - center_x, 0.0, center_x - target_box[2])
    dy = max(target_box[1] - center_y, 0.0, center_y - target_box[3])
    return math.hypot(dx, dy)


__all__ = [
    "box_center_distance_to_box",
    "box_has_area",
    "calculate_iou",
    "xywh_to_xyxy",
]
