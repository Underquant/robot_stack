"""Public MQTT client facade.

The implementation is split into settings, transport, callbacks and publish
modules. Existing imports from ``sbkit.commonIot.mqtt_client`` remain valid.
"""

from __future__ import annotations

from .mqtt_callbacks import (
    _fire_connect_callback,
    _mark_offline,
    _mark_online,
    _resubscribe,
    on_connect as _on_connect,
    on_disconnect as _on_disconnect,
    on_log as _on_log,
    on_message as _on_message,
    reason_code_value as _reason_code_value,
    set_connect_callback,
    set_message_callback,
)
from .mqtt_publish import (
    publish,
    publish_online,
    publish_push,
    publish_raw,
    publish_status,
    subscribe,
    subscribe_raw,
)
from .mqtt_settings import MqttSettings
from .mqtt_transport import (
    _reconnect_later,
    get_link_status,
    init_mqtt,
    is_connected,
    is_offline,
    set_device_no,
    set_robot_name,
    set_robot_type,
    stop_mqtt,
    util_iso_time,
)

__all__ = [
    "MqttSettings",
    "get_link_status",
    "init_mqtt",
    "is_connected",
    "is_offline",
    "publish",
    "publish_online",
    "publish_push",
    "publish_raw",
    "publish_status",
    "set_connect_callback",
    "set_device_no",
    "set_message_callback",
    "set_robot_name",
    "set_robot_type",
    "stop_mqtt",
    "subscribe",
    "subscribe_raw",
    "util_iso_time",
]
