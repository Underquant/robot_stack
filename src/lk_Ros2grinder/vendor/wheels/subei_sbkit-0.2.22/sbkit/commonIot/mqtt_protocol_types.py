"""Data contracts and identity types for the generic MQTT protocol."""

from __future__ import annotations

import threading
import time
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from enum import Enum
from typing import Any

DEFAULT_MAX_PAYLOAD_BYTES = 1024 * 1024


class MqttProtocolError(ValueError):
    """MQTT topic、payload 或消息结构不符合协议。"""


class RrpcDirection(str, Enum):
    """RRPC topic 方向。"""

    REQUEST = "request"
    RESPONSE = "response"


class MqttPushType:
    """主动推送 ``type`` 常量。"""

    STATUS = "status"
    ONLINE = "online"
    TASK_RESULT = "taskResult"
    ALERT_REPORT = "alertReport"
    MAP_EVENT = "mapEvent"
    MAP_ARCHIVE_DONE = "mapArchiveDone"
    STREAM_STATUS = "streamStatus"


class MqttErrorCode:
    """RRPC / action 响应通用错误码。"""

    INVALID_REQUEST = 400
    UNAUTHORIZED = 403
    NOT_FOUND = 404
    CONFLICT = 409
    INTERNAL = 500
    UNAVAILABLE = 503
    GATE_REJECTED = 4003


class MqttCommandKind(str, Enum):
    """MQTT 下行 payload 的协议路由类别。"""

    PROTOCOL = "protocol"
    ACTION = "action"
    UNKNOWN_TYPE = "unknown_type"
    INVALID = "invalid"


@dataclass(frozen=True)
class MqttCommandRoute:
    """规范化后的 type / action / cmd 路由信息。"""

    kind: MqttCommandKind
    raw_type: str
    raw_action: str
    raw_cmd: str
    protocol_type: str = ""
    action: str = ""
    cmd: str = ""


def _topic_level(value: Any, name: str) -> str:
    text = str(value or "").strip()
    if not text:
        raise MqttProtocolError(f"{name} must not be empty")
    if any(char in text for char in ("/", "+", "#", "\x00")):
        raise MqttProtocolError(f"{name} contains invalid MQTT topic characters")
    return text


@dataclass(frozen=True)
class MqttIdentity:
    """主动推送公共外层身份。"""

    device_no: str
    robot_name: str = ""
    robot_type: str = ""

    def __post_init__(self) -> None:
        object.__setattr__(
            self,
            "device_no",
            _topic_level(self.device_no, "device_no"),
        )
        object.__setattr__(self, "robot_name", str(self.robot_name or ""))
        object.__setattr__(self, "robot_type", str(self.robot_type or ""))


@dataclass(frozen=True)
class RrpcTopics:
    """设备 RRPC topic 构造与解析器。"""

    device_no: str
    namespace: str = "sys"

    def __post_init__(self) -> None:
        object.__setattr__(
            self,
            "device_no",
            _topic_level(self.device_no, "device_no"),
        )
        object.__setattr__(
            self,
            "namespace",
            _topic_level(self.namespace, "namespace"),
        )

    def _topic(self, direction: RrpcDirection, msg_id: str) -> str:
        message_id = _topic_level(msg_id, "msg_id")
        return (
            f"/{self.namespace}/{self.device_no}/rrpc/"
            f"{direction.value}/{message_id}"
        )

    def request(self, msg_id: str) -> str:
        return self._topic(RrpcDirection.REQUEST, msg_id)

    def response(self, msg_id: str) -> str:
        return self._topic(RrpcDirection.RESPONSE, msg_id)

    @property
    def request_subscription(self) -> str:
        return (
            f"/{self.namespace}/{self.device_no}/rrpc/"
            f"{RrpcDirection.REQUEST.value}/#"
        )

    @property
    def request_pattern(self) -> str:
        return (
            f"/{self.namespace}/{self.device_no}/rrpc/"
            f"{RrpcDirection.REQUEST.value}/+"
        )

    @property
    def response_subscription(self) -> str:
        return (
            f"/{self.namespace}/{self.device_no}/rrpc/"
            f"{RrpcDirection.RESPONSE.value}/#"
        )

    @property
    def response_pattern(self) -> str:
        return (
            f"/{self.namespace}/{self.device_no}/rrpc/"
            f"{RrpcDirection.RESPONSE.value}/+"
        )

    def _extract(self, topic: str, direction: RrpcDirection) -> str | None:
        if not isinstance(topic, str):
            return None
        parts = topic.strip().lstrip("/").split("/")
        expected = [
            self.namespace,
            self.device_no,
            "rrpc",
            direction.value,
        ]
        if len(parts) != 5 or parts[:4] != expected:
            return None
        msg_id = parts[4]
        if not msg_id or any(char in msg_id for char in ("+", "#", "\x00")):
            return None
        return msg_id

    def request_msg_id(self, topic: str) -> str | None:
        return self._extract(topic, RrpcDirection.REQUEST)

    def response_msg_id(self, topic: str) -> str | None:
        return self._extract(topic, RrpcDirection.RESPONSE)


class MqttMessageIdGenerator:
    """线程安全的 ``{毫秒时间戳}_{序号}`` 消息 ID 生成器。"""

    def __init__(self, clock: Callable[[], float] = time.time) -> None:
        self._clock = clock
        self._lock = threading.Lock()
        self._last_ms = -1
        self._sequence = 0

    def next_id(self) -> str:
        with self._lock:
            now_ms = int(float(self._clock()) * 1000)
            if now_ms < self._last_ms:
                now_ms = self._last_ms
            if now_ms == self._last_ms:
                self._sequence += 1
            else:
                self._last_ms = now_ms
                self._sequence = 1
            return f"{now_ms}_{self._sequence:04d}"


@dataclass(frozen=True)
class MqttCommandCapability:
    """subscribeList 的单条指令能力描述。"""

    match: str
    description: str
    example: str = ""

    def as_dict(self) -> dict[str, str]:
        out = {"match": self.match, "description": self.description}
        if self.example:
            out["example"] = self.example
        return out


@dataclass(frozen=True)
class MqttSubscriptionCapability:
    """subscribeList 的订阅通道描述。"""

    topic: str
    description: str
    example: str = ""

    def as_dict(self) -> dict[str, str]:
        out = {"topic": self.topic, "description": self.description}
        if self.example:
            out["example"] = self.example
        return out


@dataclass(frozen=True)
class MqttPublishCapability:
    """subscribeList 的上行通道描述。"""

    topic: str
    description: str
    trigger: str = ""

    def as_dict(self) -> dict[str, str]:
        out = {"topic": self.topic, "description": self.description}
        if self.trigger:
            out["trigger"] = self.trigger
        return out


@dataclass(frozen=True)
class RrpcMessage:
    """已解析的 RRPC 消息及其关联信息。"""

    topic: str
    msg_id: str
    direction: RrpcDirection
    payload: dict[str, Any]

    @property
    def type(self) -> str:
        return str(self.payload.get("type") or "")

    def response_topic(self, topics: RrpcTopics) -> str:
        return topics.response(self.msg_id)


__all__ = [
    "DEFAULT_MAX_PAYLOAD_BYTES",
    "MqttCommandCapability",
    "MqttCommandKind",
    "MqttCommandRoute",
    "MqttErrorCode",
    "MqttIdentity",
    "MqttMessageIdGenerator",
    "MqttProtocolError",
    "MqttPublishCapability",
    "MqttPushType",
    "MqttSubscriptionCapability",
    "RrpcDirection",
    "RrpcMessage",
    "RrpcTopics",
]
