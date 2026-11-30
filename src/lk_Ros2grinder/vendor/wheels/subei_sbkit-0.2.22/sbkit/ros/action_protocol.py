"""Structured JSON Action protocol adapter.

The adapter is the boundary between ROS Action message classes and the JSON
payloads used by application clients. ``ActionClientBase`` uses the default
adapter, while other applications can inject their own interface class.
"""

from __future__ import annotations

import json
from collections.abc import Callable, Mapping
from dataclasses import dataclass, field
from typing import Any, Protocol


@dataclass(frozen=True)
class ActionOutcome:
    """Normalized terminal result from a JSON Action server."""

    status: str
    message: str = ""
    progress: float | None = None
    data: dict[str, Any] = field(default_factory=dict)
    raw: dict[str, Any] = field(default_factory=dict)

    @property
    def success(self) -> bool:
        return self.status == "success"

    @property
    def terminal(self) -> bool:
        return self.status not in {"", "unknown", "running", "accepted"}


@dataclass(frozen=True)
class ActionFeedback:
    """Normalized feedback from a JSON Action server."""

    status: str
    step: str = ""
    detail: str = ""
    progress: float | None = None
    data: dict[str, Any] = field(default_factory=dict)
    raw: dict[str, Any] = field(default_factory=dict)


class ActionProtocolAdapter(Protocol):
    """Protocol implemented by concrete Action message adapters."""

    def encode_goal(self, payload: Mapping[str, Any]) -> Any: ...

    def decode_goal(self, goal: Any) -> dict[str, Any]: ...

    def decode_result(self, result: Any) -> ActionOutcome: ...

    def decode_feedback(self, feedback: Any) -> ActionFeedback: ...


def _payload(value: Any) -> dict[str, Any]:
    if isinstance(value, Mapping):
        return dict(value)
    if isinstance(value, (bytes, bytearray)):
        try:
            value = bytes(value).decode("utf-8")
        except UnicodeError:
            return {}
    if isinstance(value, str):
        try:
            decoded = json.loads(value or "{}")
        except (TypeError, ValueError):
            return {}
        return dict(decoded) if isinstance(decoded, Mapping) else {}
    return {}


def _message_text(value: Any, *attributes: str) -> Any:
    current = value
    for attribute in attributes:
        current = getattr(current, attribute, None)
        if current is None:
            break
    return current


def _float_or_none(value: Any) -> float | None:
    if value is None or value == "":
        return None
    try:
        return float(value)
    except (TypeError, ValueError):
        return None


def decode_action_outcome(value: Any) -> ActionOutcome:
    """Decode a dict, JSON string, or JSON-bearing message into an outcome."""

    payload = _payload(value)
    raw = dict(payload)
    status = str(payload.get("status") or "").strip().lower()
    if not status and "success" in payload:
        status = "success" if bool(payload.get("success")) else "error"
    if not status:
        status = "unknown"
    message = str(
        payload.get("message")
        or payload.get("msg")
        or payload.get("detail")
        or ""
    )
    progress = _float_or_none(payload.get("progress"))
    semantic_keys = {
        "status", "success", "message", "msg", "detail", "progress",
    }
    data = {key: item for key, item in payload.items() if key not in semantic_keys}
    return ActionOutcome(
        status=status,
        message=message,
        progress=progress,
        data=data,
        raw=raw,
    )


def decode_action_feedback(value: Any) -> ActionFeedback:
    """Decode a dict, JSON string, or JSON-bearing message into feedback."""

    payload = _payload(value)
    raw = dict(payload)
    status = str(payload.get("status") or "running").strip().lower()
    semantic_keys = {
        "status", "step", "detail", "message", "progress",
    }
    data = {key: item for key, item in payload.items() if key not in semantic_keys}
    return ActionFeedback(
        status=status,
        step=str(payload.get("step") or ""),
        detail=str(payload.get("detail") or payload.get("message") or ""),
        progress=_float_or_none(payload.get("progress")),
        data=data,
        raw=raw,
    )


def _default_interface() -> Any:
    from interface_package.action import CommonInterface

    return CommonInterface


class JsonActionAdapter:
    """Adapt a ROS Action interface with ``req_msg`` / ``result_msg`` strings."""

    def __init__(
        self,
        interface_factory: Callable[[], Any] | None = None,
    ) -> None:
        self._interface_factory = interface_factory or _default_interface
        self._interface: Any = None

    def interface(self) -> Any:
        if self._interface is None:
            self._interface = self._interface_factory()
        return self._interface

    def encode_goal(self, payload: Mapping[str, Any]) -> Any:
        text = json.dumps(dict(payload), ensure_ascii=False)
        return self.interface().Goal(req_msg=text)

    def decode_goal(self, goal: Any) -> dict[str, Any]:
        text = _message_text(goal, "request", "req_msg")
        if text is None:
            text = _message_text(goal, "req_msg")
        return _payload(text)

    def decode_result(self, result: Any) -> ActionOutcome:
        text = _message_text(result, "result", "result_msg")
        if text is None:
            text = _message_text(result, "result_msg")
        return decode_action_outcome(text)

    def decode_feedback(self, feedback: Any) -> ActionFeedback:
        text = _message_text(feedback, "feedback", "feedback_msg")
        if text is None:
            text = _message_text(feedback, "feedback_msg")
        return decode_action_feedback(text)

    def decode_result_payload(self, result: Any) -> dict[str, Any]:
        """Backward-compatible result dictionary accessor."""

        return dict(self.decode_result(result).raw)

    def decode_feedback_payload(self, feedback: Any) -> dict[str, Any]:
        """Backward-compatible feedback dictionary accessor."""

        return dict(self.decode_feedback(feedback).raw)

    def build_result(
        self,
        status: str,
        message: str = "",
        *,
        progress: float | None = None,
        data: Mapping[str, Any] | None = None,
    ) -> Any:
        payload: dict[str, Any] = {"status": status, "message": message}
        if progress is not None:
            payload["progress"] = progress
        if data:
            payload.update(data)
        return self.interface().Result(
            result_msg=json.dumps(payload, ensure_ascii=False)
        )

    def build_feedback(
        self,
        status: str = "running",
        *,
        step: str = "",
        detail: str = "",
        progress: float | None = None,
        data: Mapping[str, Any] | None = None,
    ) -> Any:
        payload: dict[str, Any] = {
            "status": status,
            "step": step,
            "detail": detail,
        }
        if progress is not None:
            payload["progress"] = progress
        if data:
            payload.update(data)
        return self.interface().Feedback(
            feedback_msg=json.dumps(payload, ensure_ascii=False)
        )


__all__ = [
    "ActionFeedback",
    "ActionOutcome",
    "ActionProtocolAdapter",
    "JsonActionAdapter",
    "decode_action_feedback",
    "decode_action_outcome",
]
