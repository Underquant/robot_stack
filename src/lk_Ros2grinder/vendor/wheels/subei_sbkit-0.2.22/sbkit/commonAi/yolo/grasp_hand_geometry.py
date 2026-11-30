"""Hand-box extraction from 17-point body and 21-point palm keypoints."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from typing import Any

from ...common import log

PALM_CENTER_IDXS = (0, 5, 9, 13, 17)
ELBOW_MAP = {9: 7, 10: 8}


def extract_hand_boxes(
    pose_results: Sequence[Mapping[str, Any]],
    image_width: int,
    image_height: int,
    *,
    wrist_indices: Sequence[int],
    keypoint_confidence: float,
) -> list[dict[str, Any]]:
    hand_boxes: list[dict[str, Any]] = []
    for pose in pose_results:
        keypoints = pose.get("keypoints", [])
        count = len(keypoints)
        if count == 21:
            hand_boxes.extend(
                _extract_from_palm(
                    pose,
                    keypoints,
                    image_width,
                    image_height,
                    keypoint_confidence,
                )
            )
        elif count == 17:
            hand_boxes.extend(
                _extract_from_body_pose(
                    pose,
                    keypoints,
                    image_width,
                    image_height,
                    wrist_indices,
                    keypoint_confidence,
                )
            )
        elif count:
            log("ai", "WARN", f"未知关键点数: {count}，跳过手框提取")
    return hand_boxes


def _extract_from_palm(
    pose: Mapping[str, Any],
    keypoints: Sequence[Mapping[str, Any]],
    image_width: int,
    image_height: int,
    confidence_threshold: float,
) -> list[dict[str, Any]]:
    palm_points = [
        keypoints[index]
        for index in PALM_CENTER_IDXS
        if index < len(keypoints)
        and keypoints[index].get("confidence", 0) >= confidence_threshold
    ]
    if len(palm_points) < 2:
        log(
            "ai",
            "DEBUG",
            f"手掌关键点不足: valid={len(palm_points)}/{len(PALM_CENTER_IDXS)}, "
            f"threshold={confidence_threshold}",
        )
        return []

    center_x = sum(point.get("x", 0) for point in palm_points) / len(palm_points)
    center_y = sum(point.get("y", 0) for point in palm_points) / len(palm_points)
    xs = [point.get("x", 0) for point in palm_points]
    ys = [point.get("y", 0) for point in palm_points]
    palm_span = max(max(xs) - min(xs), max(ys) - min(ys), 30)
    half = palm_span * 0.7

    detection_confidence = pose.get("confidence", 1.0)
    palm_confidence = sum(
        point.get("confidence", 0) for point in palm_points
    ) / len(palm_points)
    result = {
        "x_min": max(0, int(center_x - half)),
        "y_min": max(0, int(center_y - half)),
        "x_max": min(image_width, int(center_x + half)),
        "y_max": min(image_height, int(center_y + half)),
        "wrist_idx": 0,
        "confidence": max(palm_confidence, detection_confidence),
    }
    log(
        "ai",
        "DEBUG",
        f"手掌: center=({center_x:.0f},{center_y:.0f}), "
        f"span={palm_span:.0f}px, "
        f"valid_kps={len(palm_points)}/{len(PALM_CENTER_IDXS)}, "
        f"conf={palm_confidence:.3f}",
    )
    return [result]


def _extract_from_body_pose(
    pose: Mapping[str, Any],
    keypoints: Sequence[Mapping[str, Any]],
    image_width: int,
    image_height: int,
    wrist_indices: Sequence[int],
    confidence_threshold: float,
) -> list[dict[str, Any]]:
    hands: list[dict[str, Any]] = []
    wrist_info = {
        index: round(keypoints[index].get("confidence", 0), 3)
        for index in wrist_indices
        if index < len(keypoints)
    }
    elbow_info = {}
    for wrist_index in wrist_indices:
        elbow_index = ELBOW_MAP.get(wrist_index)
        if elbow_index is not None and elbow_index < len(keypoints):
            elbow_info[f"elb{wrist_index}"] = round(
                keypoints[elbow_index].get("confidence", 0),
                3,
            )

    edge_margin = 0.05
    for wrist_index in wrist_indices:
        if wrist_index >= len(keypoints):
            continue
        wrist = keypoints[wrist_index]
        confidence = wrist.get("confidence", 0.0)
        if confidence < confidence_threshold:
            continue
        x, y = wrist.get("x", 0), wrist.get("y", 0)
        if (
            x < image_width * edge_margin
            or x > image_width * (1 - edge_margin)
            or y < image_height * edge_margin
            or y > image_height * (1 - edge_margin)
        ):
            wrist_info[wrist_index] = None
            continue

        elbow_index = ELBOW_MAP.get(wrist_index)
        if elbow_index is None or elbow_index >= len(keypoints):
            continue
        elbow = keypoints[elbow_index]
        if elbow.get("confidence", 0.0) < confidence_threshold:
            continue
        elbow_x, elbow_y = elbow.get("x", 0), elbow.get("y", 0)
        dx = x - elbow_x
        dy = y - elbow_y
        forearm_length = (dx * dx + dy * dy) ** 0.5
        if forearm_length < 5:
            continue

        palm_x = x + dx / forearm_length * forearm_length * 0.20
        palm_y = y + dy / forearm_length * forearm_length * 0.20
        half = max(forearm_length * 0.12, 25)
        hands.append(
            {
                "x_min": max(0, int(palm_x - half)),
                "y_min": max(0, int(palm_y - half)),
                "x_max": min(image_width, int(palm_x + half)),
                "y_max": min(image_height, int(palm_y + half)),
                "wrist_idx": wrist_index,
                "confidence": confidence,
            }
        )

    log(
        "ai",
        "DEBUG",
        f"掌心推算: wrists={wrist_info}, elbows={elbow_info}, "
        f"有效手掌={[hand['wrist_idx'] for hand in hands]}, "
        f"threshold={confidence_threshold}",
    )
    return hands


__all__ = [
    "ELBOW_MAP",
    "PALM_CENTER_IDXS",
    "extract_hand_boxes",
]
