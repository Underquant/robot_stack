"""Shared mutable state for the process-wide MQTT client."""

from __future__ import annotations

import threading

from .mqtt_protocol_types import MqttMessageIdGenerator, RrpcTopics
from .mqtt_settings import MqttSettings
from .mqtt_subscriptions import MqttSubscriptionRegistry

client = None
client_lock = threading.Lock()
connected = False
connect_time = 0.0

offline = True
offline_since = 0.0
fail_count = 0
last_error = ""
last_offline_log_t = 0.0
device_change_generation = 0

counters = {
    "connect": 0,
    "reconnect": 0,
    "disconnect": 0,
    "received": 0,
    "subscribe_ok": 0,
    "subscribe_failed": 0,
    "publish_ok": 0,
    "publish_failed": 0,
}

backoff_min = 1.0
backoff_max = 120.0
offline_log_interval = 60.0

message_callback = None
callback_lock = threading.Lock()
connect_callback = None
subscriptions = MqttSubscriptionRegistry()

mqtt_host = "iot.subei88.com"
mqtt_port = 1883
mqtt_username = ""
mqtt_password = ""
mqtt_topic_prefix = "robot/unknown"
device_no = "90" + "0" * 13
robot_name = ""
robot_type = ""
mqtt_config: MqttSettings | None = None
mqtt_client_id = ""

push_msg_ids = MqttMessageIdGenerator()


def count_locked(name: str) -> None:
    counters[name] += 1


def client_is_current(candidate) -> bool:
    if candidate is None:
        return True
    with client_lock:
        return client is candidate


def gen_push_msg_id() -> str:
    return push_msg_ids.next_id()


def response_topic(msg_id: str) -> str:
    with client_lock:
        current_device_no = device_no
    return RrpcTopics(current_device_no).response(msg_id)


def identity_snapshot() -> tuple[str, str, str]:
    with client_lock:
        return device_no, robot_name, robot_type


def reset_for_tests() -> None:
    """Reset connection objects only; cumulative metrics intentionally remain."""

    global client, connected, offline, offline_since, fail_count, last_error
    global mqtt_config, mqtt_client_id
    with client_lock:
        client = None
        connected = False
        offline = True
        offline_since = 0.0
        fail_count = 0
        last_error = ""
        mqtt_config = None
        mqtt_client_id = ""
        subscriptions.clear()


__all__ = [
    "backoff_max",
    "backoff_min",
    "callback_lock",
    "client",
    "client_is_current",
    "client_lock",
    "connect_callback",
    "connect_time",
    "connected",
    "count_locked",
    "counters",
    "device_change_generation",
    "device_no",
    "fail_count",
    "gen_push_msg_id",
    "identity_snapshot",
    "last_error",
    "last_offline_log_t",
    "message_callback",
    "mqtt_client_id",
    "mqtt_config",
    "mqtt_host",
    "mqtt_password",
    "mqtt_port",
    "mqtt_topic_prefix",
    "mqtt_username",
    "offline",
    "offline_log_interval",
    "offline_since",
    "push_msg_ids",
    "reset_for_tests",
    "response_topic",
    "robot_name",
    "robot_type",
    "subscriptions",
]
