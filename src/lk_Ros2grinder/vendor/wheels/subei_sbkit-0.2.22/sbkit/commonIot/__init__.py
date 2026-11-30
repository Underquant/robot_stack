"""sbkit.commonIot — MQTT 客户端、设备号、RRPC 协议、报文信封与字段元数据"""

from __future__ import annotations

import importlib

from .device_no import generate_device_no, get_device_no
from .mqtt_dedup import DEDUP_MAX_ENTRIES, DEDUP_TTL_SEC, RequestDedup
from .mqtt_protocol import (
    DEFAULT_MAX_PAYLOAD_BYTES,
    MqttCommandCapability,
    MqttCommandKind,
    MqttCommandRoute,
    MqttErrorCode,
    MqttIdentity,
    MqttMessageIdGenerator,
    MqttPublishCapability,
    MqttProtocolError,
    MqttPushType,
    MqttSubscriptionCapability,
    RrpcDirection,
    RrpcMessage,
    RrpcTopics,
    build_mqtt_envelope,
    build_subscribe_list_data,
    classify_mqtt_command,
    decode_mqtt_payload,
    mqtt_iso_time,
    parse_rrpc_message,
    parse_rrpc_request,
    parse_rrpc_response,
)
from .mqtt_requests import RrpcProcessedRequest, RrpcRequestProcessor
from .mqtt_request_tracker import (
    DEFAULT_MAX_PENDING,
    DEFAULT_REQUEST_TIMEOUT,
    RrpcPendingSnapshot,
    RrpcRequestCancelled,
    RrpcRequestTracker,
    RrpcTimeoutError,
    RrpcTrackerFull,
)
from .mqtt_topics import (
    MAX_MQTT_TOPIC_BYTES,
    MqttTopicError,
    MqttTopicRouter,
    mqtt_topic_matches,
    validate_mqtt_topic,
    validate_mqtt_topic_filter,
)
from .mqtt_subscriptions import MqttSubscription, MqttSubscriptionRegistry
from .streaming import (
    AdaptiveVideoQuality,
    HttpSdpSignaler,
    MqttPushSession,
    PushCommandResult,
    PushSnapshot,
    PushState,
    PushTransport,
    QualityDecision,
    SdpAnswer,
    SdpSignalError,
    StreamMetrics,
    StreamPushCommand,
    VideoProfile,
    parse_stream_push_command,
)
from .mqtt_data import (
    MqttMessageType,
    MqttResponse,
    util_section,
    util_group,
    util_field,
    util_sel_field,
    util_status_field,
)

_MQTT_CLIENT_EXPORTS = frozenset({
    "MqttSettings",
    "init_mqtt",
    "stop_mqtt",
    "is_connected",
    "is_offline",
    "get_link_status",
    "set_message_callback",
    "set_connect_callback",
    "set_robot_name",
    "set_robot_type",
    "set_device_no",
    "subscribe_raw",
    "publish_raw",
    "publish_push",
    "subscribe",
    "publish",
    "publish_status",
    "publish_online",
    "util_iso_time",
})

__all__ = [
    'generate_device_no',
    'get_device_no',
    'MqttSettings',
    'init_mqtt',
    'stop_mqtt',
    'is_connected',
    'is_offline',
    'get_link_status',
    'set_message_callback',
    'set_connect_callback',
    'set_robot_name',
    'set_robot_type',
    'set_device_no',
    'subscribe_raw',
    'publish_raw',
    'publish_push',
    'subscribe',
    'publish',
    'publish_status',
    'publish_online',
    'util_iso_time',
    'MqttMessageType',
    'MqttResponse',
    'util_section',
    'util_group',
    'util_field',
    'util_sel_field',
    'util_status_field',
    'DEFAULT_MAX_PAYLOAD_BYTES',
    'MqttCommandCapability',
    'MqttCommandKind',
    'MqttCommandRoute',
    'MqttErrorCode',
    'MqttIdentity',
    'MqttMessageIdGenerator',
    'MqttPublishCapability',
    'MqttProtocolError',
    'MqttPushType',
    'MqttSubscriptionCapability',
    'RrpcDirection',
    'RrpcMessage',
    'RrpcTopics',
    'build_mqtt_envelope',
    'build_subscribe_list_data',
    'classify_mqtt_command',
    'decode_mqtt_payload',
    'mqtt_iso_time',
    'parse_rrpc_message',
    'parse_rrpc_request',
    'parse_rrpc_response',
    'DEDUP_MAX_ENTRIES',
    'DEDUP_TTL_SEC',
    'RequestDedup',
    'RrpcProcessedRequest',
    'RrpcRequestProcessor',
    'MAX_MQTT_TOPIC_BYTES',
    'MqttTopicError',
    'MqttTopicRouter',
    'mqtt_topic_matches',
    'validate_mqtt_topic',
    'validate_mqtt_topic_filter',
    'DEFAULT_MAX_PENDING',
    'DEFAULT_REQUEST_TIMEOUT',
    'RrpcPendingSnapshot',
    'RrpcRequestCancelled',
    'RrpcRequestTracker',
    'RrpcTimeoutError',
    'RrpcTrackerFull',
    'MqttSubscription',
    'MqttSubscriptionRegistry',
    'AdaptiveVideoQuality',
    'HttpSdpSignaler',
    'MqttPushSession',
    'PushCommandResult',
    'PushSnapshot',
    'PushState',
    'PushTransport',
    'QualityDecision',
    'SdpAnswer',
    'SdpSignalError',
    'StreamMetrics',
    'StreamPushCommand',
    'VideoProfile',
    'parse_stream_push_command',
]


def __getattr__(name: str):
    """按需加载 paho 连接客户端，纯协议工具不依赖 paho。"""

    if name == "mqtt_client":
        module = importlib.import_module(".mqtt_client", __name__)
    elif name in _MQTT_CLIENT_EXPORTS:
        module = importlib.import_module(".mqtt_client", __name__)
        value = getattr(module, name)
        globals()[name] = value
        return value
    else:
        raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
    globals()[name] = module
    return module


def __dir__():
    return sorted(set(globals()) | set(__all__) | _MQTT_CLIENT_EXPORTS)
