"""MQTT-driven video push session lifecycle with an injectable media transport."""

from __future__ import annotations

import threading
import time
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from enum import Enum
from typing import Any, Protocol, runtime_checkable

from ...common import log
from ..mqtt_protocol_types import MqttPushType
from .contracts import PushAction, StreamPushCommand, parse_stream_push_command


class PushState(str, Enum):
    IDLE = "idle"
    STARTING = "starting"
    STREAMING = "streaming"
    STOPPING = "stopping"
    ERROR = "error"


@runtime_checkable
class PushTransport(Protocol):
    def start(self, command: StreamPushCommand) -> None:
        ...

    def stop(self) -> None:
        ...


@dataclass(frozen=True)
class PushSnapshot:
    state: PushState
    endpoint: str = ""
    session_id: str = ""
    request_id: str = ""
    profile: Mapping[str, int] | None = None
    error: str = ""
    updated_at: float = 0.0

    def as_dict(self) -> dict[str, Any]:
        data: dict[str, Any] = {
            "state": self.state.value,
            "session_id": self.session_id,
            "request_id": self.request_id,
            "error": self.error,
            "updated_at": self.updated_at,
        }
        if self.profile is not None:
            data.update(self.profile)
        return data


@dataclass(frozen=True)
class PushCommandResult:
    accepted: bool
    snapshot: PushSnapshot
    reason: str = ""


class MqttPushSession:
    """Route MQTT push commands to a media transport and publish state events."""

    def __init__(
        self,
        transport: PushTransport,
        publish: Callable[[dict[str, Any]], Any],
        *,
        clock: Callable[[], float] = time.time,
    ) -> None:
        self._transport = transport
        self._publish = publish
        self._clock = clock
        self._lock = threading.Lock()
        self._snapshot = PushSnapshot(
            state=PushState.IDLE,
            updated_at=self._clock(),
        )

    @property
    def snapshot(self) -> PushSnapshot:
        with self._lock:
            return self._snapshot

    def handle_payload(
        self,
        raw: str | bytes | bytearray | Mapping[str, Any],
    ) -> PushCommandResult:
        command = parse_stream_push_command(raw)
        return self.handle_command(command)

    def handle_command(self, command: StreamPushCommand) -> PushCommandResult:
        if command.action is PushAction.OPEN:
            return self.open(command)
        return self.stop(command)

    def open(self, command: StreamPushCommand) -> PushCommandResult:
        with self._lock:
            current = self._snapshot
            if (
                current.state is PushState.STREAMING
                and current.endpoint == command.endpoint
            ):
                return PushCommandResult(True, current, "already_streaming")
            if current.state in (PushState.STARTING, PushState.STOPPING):
                return PushCommandResult(False, current, "busy")
            self._snapshot = PushSnapshot(
                state=PushState.STARTING,
                endpoint=command.endpoint,
                session_id=command.session_id,
                request_id=command.request_id,
                updated_at=self._clock(),
            )

        try:
            result = self._transport.start(command)
            if result is False:
                raise RuntimeError("push transport rejected start")
        except Exception as exc:
            snapshot = self._replace_state(
                PushState.ERROR,
                error=str(exc),
            )
            self._publish_snapshot(snapshot)
            log("stream", "ERROR", f"推流启动失败: {exc}")
            return PushCommandResult(False, snapshot, "start_failed")

        snapshot = self._replace_state(PushState.STREAMING)
        self._publish_snapshot(snapshot)
        log("stream", "START", f"推流已启动: {command.endpoint}")
        return PushCommandResult(True, snapshot, "started")

    def stop(self, command: StreamPushCommand | None = None) -> PushCommandResult:
        with self._lock:
            current = self._snapshot
            if current.state is PushState.IDLE:
                return PushCommandResult(True, current, "already_stopped")
            if current.state is PushState.STOPPING:
                return PushCommandResult(False, current, "busy")
            self._snapshot = PushSnapshot(
                state=PushState.STOPPING,
                endpoint=current.endpoint,
                session_id=current.session_id,
                request_id=(
                    command.request_id if command is not None else current.request_id
                ),
                updated_at=self._clock(),
            )

        try:
            self._transport.stop()
        except Exception as exc:
            snapshot = self._replace_state(
                PushState.ERROR,
                error=str(exc),
            )
            self._publish_snapshot(snapshot)
            log("stream", "ERROR", f"推流停止失败: {exc}")
            return PushCommandResult(False, snapshot, "stop_failed")

        snapshot = self._replace_state(PushState.IDLE, clear_endpoint=True)
        self._publish_snapshot(snapshot)
        log("stream", "STOP", "推流已停止")
        return PushCommandResult(True, snapshot, "stopped")

    def update_profile(self, profile: Mapping[str, int]) -> PushSnapshot:
        with self._lock:
            current = self._snapshot
            self._snapshot = PushSnapshot(
                state=current.state,
                endpoint=current.endpoint,
                session_id=current.session_id,
                request_id=current.request_id,
                profile=dict(profile),
                error=current.error,
                updated_at=self._clock(),
            )
            snapshot = self._snapshot
        self._publish_snapshot(snapshot)
        return snapshot

    def _replace_state(
        self,
        state: PushState,
        *,
        error: str = "",
        clear_endpoint: bool = False,
    ) -> PushSnapshot:
        with self._lock:
            current = self._snapshot
            self._snapshot = PushSnapshot(
                state=state,
                endpoint="" if clear_endpoint else current.endpoint,
                session_id="" if clear_endpoint else current.session_id,
                request_id=current.request_id,
                profile=None if clear_endpoint else current.profile,
                error=error,
                updated_at=self._clock(),
            )
            return self._snapshot

    def _publish_snapshot(self, snapshot: PushSnapshot) -> None:
        try:
            self._publish(
                {
                    "type": MqttPushType.STREAM_STATUS,
                    "data": snapshot.as_dict(),
                }
            )
        except Exception as exc:
            log("stream", "WARN", f"推流状态发布失败: {exc}")


__all__ = [
    "MqttPushSession",
    "PushCommandResult",
    "PushSnapshot",
    "PushState",
    "PushTransport",
]
