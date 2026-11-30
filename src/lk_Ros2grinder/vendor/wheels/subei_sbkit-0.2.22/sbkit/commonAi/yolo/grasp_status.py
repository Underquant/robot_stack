"""Rule evaluation and temporal smoothing for grasp status."""

from __future__ import annotations

from collections import deque
from collections.abc import Mapping, Sequence
from typing import Any

from ...common import log


def evaluate_condition(
    field: str,
    operator: str,
    expected: Any,
    *,
    has_object_box: bool,
    has_hand_box: bool,
    max_iou: float,
) -> bool | None:
    if field == "has_object_box":
        if operator == "==":
            return has_object_box == expected
        if operator == "!=":
            return has_object_box != expected
        return None
    if field == "has_hand_box":
        if operator == "==":
            return has_hand_box == expected
        if operator == "!=":
            return has_hand_box != expected
        return None
    if field == "max_iou":
        if operator == ">":
            return max_iou > expected
        if operator == "<":
            return max_iou < expected
        if operator == ">=":
            return max_iou >= expected
        if operator == "<=":
            return max_iou <= expected
        if operator == "==":
            return abs(max_iou - expected) <= 0.01
        return None
    return None


def evaluate_rule(
    rule: Mapping[str, Any],
    *,
    has_object_box: bool,
    has_hand_box: bool,
    max_iou: float,
) -> bool:
    conditions = rule.get("conditions", [])
    if not conditions:
        return True
    for condition in conditions:
        field = condition.get("field", "")
        operator = condition.get("op", "")
        expected = condition.get("value")
        result = evaluate_condition(
            field,
            operator,
            expected,
            has_object_box=has_object_box,
            has_hand_box=has_hand_box,
            max_iou=max_iou,
        )
        if result is None:
            log(
                "ai",
                "WARN",
                f"未知条件 (field={field}, op={operator})，跳过该条件",
            )
            continue
        if not result:
            return False
    return True


def determine_status(
    *,
    has_object_box: bool,
    has_hand_box: bool,
    max_iou: float,
    current_status: str,
    rules: Sequence[Mapping[str, Any]],
    default_status: str,
    iou_threshold: float,
    iou_release_threshold: float,
) -> str:
    effective_iou = max_iou
    if current_status == "grabbing" and max_iou > 0:
        ratio = iou_threshold / max(iou_release_threshold, 0.01)
        effective_iou = min(max_iou * ratio, max_iou + 0.5)

    for rule in rules:
        if evaluate_rule(
            rule,
            has_object_box=has_object_box,
            has_hand_box=has_hand_box,
            max_iou=effective_iou,
        ):
            return rule.get("id", "")
    return default_status


class StatusSmoother:
    """Switch status only after the same raw value is seen repeatedly."""

    def __init__(self, default_status: str, max_history: int = 30) -> None:
        self.default_status = default_status
        self._history: deque[str] = deque(maxlen=max_history)
        self._status = default_status

    @property
    def status(self) -> str:
        return self._status

    def reset(self) -> None:
        self._history.clear()
        self._status = self.default_status

    def update(self, raw_status: str, stability_frames: int) -> str:
        if raw_status == self._status:
            return self._status
        self._history.append(raw_status)
        if len(self._history) >= stability_frames:
            recent = list(self._history)[-stability_frames:]
            if len(set(recent)) == 1 and recent[0] == raw_status:
                self._status = raw_status
                self._history.clear()
                log("ai", "INFO", f"状态切换: {self._status}")
        return self._status


__all__ = [
    "StatusSmoother",
    "determine_status",
    "evaluate_condition",
    "evaluate_rule",
]
