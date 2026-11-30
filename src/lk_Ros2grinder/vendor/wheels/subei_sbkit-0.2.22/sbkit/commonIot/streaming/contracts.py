"""MQTT command and event contracts for generic video push sessions."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
from enum import Enum
from typing import Any

from ..mqtt_protocol_codec import decode_mqtt_payload
from ..mqtt_protocol_types import MqttProtocolError

OPEN_PUSH_COMMAND = "server_push_open_rtsp"
STOP_PUSH_COMMAND = "server_push_stop_rtsp"


class PushAction(str, Enum):
    OPEN = "open"
    STOP = "stop"


_OPEN_ALIASES = {
    OPEN_PUSH_COMMAND,
    "stream.open",
    "open_stream",
    "open_rtsp",
}
_STOP_ALIASES = {
    STOP_PUSH_COMMAND,
    "stream.stop",
    "stop_stream",
    "stop_rtsp",
}


@dataclass(frozen=True)
class StreamPushCommand:
    """One MQTT-requested push operation."""

    action: PushAction
    endpoint: str = ""
    session_id: str = ""
    request_id: str = ""
    source_command: str = ""
    width: int = 0
    height: int = 0
    fps: int = 0
    bitrate_bps: int = 0
    metadata: Mapping[str, Any] = field(default_factory=dict, compare=False)


def _as_int(value: Any) -> int:
    try:
        return max(0, int(value))
    except (TypeError, ValueError):
        return 0


def _merged_payload(payload: Mapping[str, Any]) -> dict[str, Any]:
    merged = dict(payload)
    nested = payload.get("data")
    if isinstance(nested, Mapping):
        merged.update(nested)
    return merged


def _command_token(payload: Mapping[str, Any]) -> str:
    for key in ("action", "cmd", "command", "event", "type"):
        value = payload.get(key)
        if value is not None and str(value).strip():
            return str(value).strip().lower()
    return ""


def parse_stream_push_command(
    raw: str | bytes | bytearray | Mapping[str, Any],
) -> StreamPushCommand:
    """Decode an MQTT payload into a generic push command.

    The source application uses ``cmd=server_push_open_rtsp`` with
    ``webrtc_push_url``. Equivalent ``action=stream.open`` forms are also
    accepted so new firmware and platform endpoints can share this contract.
    """

    payload = decode_mqtt_payload(raw)
    merged = _merged_payload(payload)
    token = _command_token(merged)
    if token in _OPEN_ALIASES:
        action = PushAction.OPEN
    elif token in _STOP_ALIASES:
        action = PushAction.STOP
    else:
        raise MqttProtocolError(f"unsupported stream push command: {token or '<empty>'}")

    endpoint = ""
    for key in ("webrtc_push_url", "push_url", "play_url", "signal_url", "endpoint"):
        value = merged.get(key)
        if value is not None and str(value).strip():
            endpoint = str(value).strip()
            break
    if action is PushAction.OPEN and not endpoint:
        raise MqttProtocolError("open push command requires webrtc_push_url")

    session_id = ""
    for key in ("session_id", "stream_id", "room_id"):
        value = merged.get(key)
        if value is not None and str(value).strip():
            session_id = str(value).strip()
            break
    request_id = ""
    for key in ("request_id", "msg_id", "seq_id"):
        value = merged.get(key)
        if value is not None and str(value).strip():
            request_id = str(value).strip()
            break

    known = {
        "action",
        "cmd",
        "command",
        "event",
        "type",
        "webrtc_push_url",
        "push_url",
        "play_url",
        "signal_url",
        "endpoint",
        "session_id",
        "stream_id",
        "room_id",
        "request_id",
        "msg_id",
        "seq_id",
        "width",
        "height",
        "fps",
        "bitrate_bps",
    }
    return StreamPushCommand(
        action=action,
        endpoint=endpoint,
        session_id=session_id,
        request_id=request_id,
        source_command=token,
        width=_as_int(merged.get("width")),
        height=_as_int(merged.get("height")),
        fps=_as_int(merged.get("fps")),
        bitrate_bps=_as_int(
            merged.get("bitrate_bps", merged.get("bitrate"))
        ),
        metadata={
            str(key): value
            for key, value in merged.items()
            if key not in known
        },
    )


__all__ = [
    "OPEN_PUSH_COMMAND",
    "STOP_PUSH_COMMAND",
    "PushAction",
    "StreamPushCommand",
    "parse_stream_push_command",
]
