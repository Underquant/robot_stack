"""Stateless MQTT command classification, payload codecs and RRPC parsing."""

from __future__ import annotations

import json
import time
from collections.abc import Mapping
from datetime import datetime, timezone
from typing import Any

from .mqtt_protocol_types import (
    DEFAULT_MAX_PAYLOAD_BYTES,
    MqttCommandCapability,
    MqttCommandKind,
    MqttCommandRoute,
    MqttIdentity,
    MqttProtocolError,
    MqttPublishCapability,
    MqttSubscriptionCapability,
    RrpcDirection,
    RrpcMessage,
    RrpcTopics,
)


def classify_mqtt_command(
    payload: Mapping[str, Any],
    protocol_types: set[str] | frozenset[str] | tuple[str, ...] | list[str],
) -> MqttCommandRoute:
    """按协议对下行 payload 做大小写无关的路由分类。"""

    raw_type = str(payload.get("type") or "").strip()
    raw_action = str(payload.get("action") or "").strip()
    raw_cmd = str(payload.get("cmd") or "").strip()
    normalized_type = raw_type.lower()
    normalized_action = raw_action.lower()
    normalized_cmd = raw_cmd.lower()
    known_types = {str(item).lower() for item in protocol_types}

    if normalized_type and normalized_type in known_types:
        return MqttCommandRoute(
            kind=MqttCommandKind.PROTOCOL,
            raw_type=raw_type,
            raw_action=raw_action,
            raw_cmd=raw_cmd,
            protocol_type=normalized_type,
            action=normalized_action,
            cmd=normalized_cmd,
        )
    if normalized_action:
        return MqttCommandRoute(
            kind=MqttCommandKind.ACTION,
            raw_type=raw_type,
            raw_action=raw_action,
            raw_cmd=raw_cmd,
            action=normalized_action,
            cmd=normalized_cmd,
        )
    kind = (
        MqttCommandKind.UNKNOWN_TYPE
        if raw_type
        else MqttCommandKind.INVALID
    )
    return MqttCommandRoute(
        kind=kind,
        raw_type=raw_type,
        raw_action=raw_action,
        raw_cmd=raw_cmd,
        action=normalized_action,
        cmd=normalized_cmd,
    )


def mqtt_iso_time(ts: float | None = None) -> str:
    """Unix 秒 → 毫秒精度 ISO 8601 本地时区文本。"""

    value = time.time() if ts is None else float(ts)
    local = datetime.fromtimestamp(value, timezone.utc).astimezone()
    return local.isoformat(timespec="milliseconds")


def build_mqtt_envelope(
    payload: Mapping[str, Any],
    identity: MqttIdentity,
    *,
    timestamp: str | None = None,
) -> dict[str, Any]:
    """构建主动推送公共信封，外层身份字段始终由设备上下文覆盖。"""

    message_type = payload.get("type")
    if not isinstance(message_type, str) or not message_type.strip():
        raise MqttProtocolError("push payload requires a non-empty string type")
    outer_keys = {
        "type",
        "device_id",
        "device_no",
        "robot_name",
        "robot_type",
        "timestamp",
    }
    out: dict[str, Any] = {
        "type": message_type,
        "device_id": identity.device_no,
        "device_no": identity.device_no,
        "robot_name": identity.robot_name,
        "robot_type": identity.robot_type,
        "timestamp": timestamp or mqtt_iso_time(),
    }
    out.update({
        key: value
        for key, value in payload.items()
        if key not in outer_keys
    })
    return out


def _capability_dicts(items) -> list[dict[str, str]]:
    result = []
    for item in items or ():
        if hasattr(item, "as_dict"):
            result.append(item.as_dict())
        elif isinstance(item, Mapping):
            result.append({str(key): str(value) for key, value in item.items()})
        else:
            raise TypeError("capability must be a capability object or mapping")
    return result


def build_subscribe_list_data(
    topics: RrpcTopics,
    *,
    commands: list[MqttCommandCapability] | tuple[MqttCommandCapability, ...],
    subscribes: (
        list[MqttSubscriptionCapability]
        | tuple[MqttSubscriptionCapability, ...]
        | None
    ) = None,
    publishes: (
        list[MqttPublishCapability]
        | tuple[MqttPublishCapability, ...]
        | None
    ) = None,
) -> dict[str, Any]:
    """构建 subscribeList 的 ``data``，业务只提供能力描述。"""

    return {
        "device_no": topics.device_no,
        "subscribes": _capability_dicts(subscribes),
        "commands": _capability_dicts(commands),
        "publishes": _capability_dicts(publishes),
    }


def decode_mqtt_payload(
    raw: str | bytes | bytearray | Mapping[str, Any],
    *,
    require_type: bool = False,
    max_bytes: int = DEFAULT_MAX_PAYLOAD_BYTES,
) -> dict[str, Any]:
    """把 MQTT payload 解码为 JSON 对象。"""

    if isinstance(max_bytes, bool) or not isinstance(max_bytes, int) or max_bytes <= 0:
        raise ValueError("max_bytes must be an integer > 0")

    if isinstance(raw, Mapping):
        data = dict(raw)
    elif isinstance(raw, (bytes, bytearray)):
        if len(raw) > max_bytes:
            raise MqttProtocolError("MQTT payload exceeds size limit")
        try:
            text = bytes(raw).decode("utf-8")
        except UnicodeDecodeError as exc:
            raise MqttProtocolError("MQTT payload is not valid UTF-8") from exc
        data = _decode_text_payload(text, max_bytes)
    elif isinstance(raw, str):
        data = _decode_text_payload(raw, max_bytes)
    else:
        raise MqttProtocolError("MQTT payload must be text, bytes or a mapping")

    if require_type:
        message_type = data.get("type")
        if not isinstance(message_type, str) or not message_type.strip():
            raise MqttProtocolError("MQTT payload requires a non-empty string type")
    return data


def _decode_text_payload(text: str, max_bytes: int) -> dict[str, Any]:
    if len(text.encode("utf-8")) > max_bytes:
        raise MqttProtocolError("MQTT payload exceeds size limit")
    try:
        data = json.loads(text)
    except (TypeError, ValueError) as exc:
        raise MqttProtocolError("MQTT payload is not valid JSON") from exc
    if not isinstance(data, dict):
        raise MqttProtocolError("MQTT payload JSON root must be an object")
    return data


def parse_rrpc_message(
    topic: str,
    raw: str | bytes | bytearray | Mapping[str, Any],
    topics: RrpcTopics,
    *,
    direction: RrpcDirection = RrpcDirection.REQUEST,
    require_type: bool = True,
    max_bytes: int = DEFAULT_MAX_PAYLOAD_BYTES,
) -> RrpcMessage:
    """解析指定方向的 RRPC topic 与 payload，并保留两者关联。"""

    try:
        parsed_direction = RrpcDirection(direction)
    except ValueError as exc:
        raise MqttProtocolError(f"unknown RRPC direction: {direction}") from exc
    msg_id = (
        topics.request_msg_id(topic)
        if parsed_direction is RrpcDirection.REQUEST
        else topics.response_msg_id(topic)
    )
    if msg_id is None:
        raise MqttProtocolError(
            f"topic does not match RRPC {parsed_direction.value} path: {topic}"
        )
    payload = decode_mqtt_payload(
        raw,
        require_type=require_type,
        max_bytes=max_bytes,
    )
    return RrpcMessage(
        topic=topic,
        msg_id=msg_id,
        direction=parsed_direction,
        payload=payload,
    )


def parse_rrpc_request(
    topic: str,
    raw: str | bytes | bytearray | Mapping[str, Any],
    topics: RrpcTopics,
    *,
    require_type: bool = True,
    max_bytes: int = DEFAULT_MAX_PAYLOAD_BYTES,
) -> RrpcMessage:
    return parse_rrpc_message(
        topic,
        raw,
        topics,
        direction=RrpcDirection.REQUEST,
        require_type=require_type,
        max_bytes=max_bytes,
    )


def parse_rrpc_response(
    topic: str,
    raw: str | bytes | bytearray | Mapping[str, Any],
    topics: RrpcTopics,
    *,
    require_type: bool = True,
    max_bytes: int = DEFAULT_MAX_PAYLOAD_BYTES,
) -> RrpcMessage:
    return parse_rrpc_message(
        topic,
        raw,
        topics,
        direction=RrpcDirection.RESPONSE,
        require_type=require_type,
        max_bytes=max_bytes,
    )


__all__ = [
    "build_mqtt_envelope",
    "build_subscribe_list_data",
    "classify_mqtt_command",
    "decode_mqtt_payload",
    "mqtt_iso_time",
    "parse_rrpc_message",
    "parse_rrpc_request",
    "parse_rrpc_response",
]
