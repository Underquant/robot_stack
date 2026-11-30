"""MQTT connection, identity and transport settings."""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass
class MqttSettings:
    """MQTT connection and device identity injected by the caller."""

    host: str = "iot.subei88.com"
    port: int = 1883
    username: str = ""
    password: str = ""
    topic_prefix: str = "robot/unknown"
    device_no: str = ""
    robot_name: str = ""
    robot_type: str = ""
    client_id: str = ""
    keepalive: int = 60
    clean_session: bool = True
    reconnect_min_delay: float = 1.0
    reconnect_max_delay: float = 120.0
    use_tls: bool = False
    ca_certs: str = ""
    certfile: str = ""
    keyfile: str = ""
    tls_insecure: bool = False
    will_topic: str = ""
    will_payload: dict | str = ""
    will_qos: int = 1
    will_retain: bool = False

    def __post_init__(self) -> None:
        if not str(self.host or "").strip():
            raise ValueError("host must not be empty")
        if isinstance(self.port, bool) or isinstance(self.keepalive, bool):
            raise ValueError("port and keepalive must be integers")
        try:
            self.port = int(self.port)
            self.keepalive = int(self.keepalive)
            self.reconnect_min_delay = float(self.reconnect_min_delay)
            self.reconnect_max_delay = float(self.reconnect_max_delay)
        except (TypeError, ValueError) as exc:
            raise ValueError("MQTT numeric settings are invalid") from exc
        if not 1 <= self.port <= 65535:
            raise ValueError("port must be between 1 and 65535")
        if not 0 <= self.keepalive <= 65535:
            raise ValueError("keepalive must be between 0 and 65535")
        if not math.isfinite(self.reconnect_min_delay) or self.reconnect_min_delay <= 0:
            raise ValueError("reconnect_min_delay must be > 0")
        if (
            not math.isfinite(self.reconnect_max_delay)
            or self.reconnect_max_delay < self.reconnect_min_delay
        ):
            raise ValueError(
                "reconnect_max_delay must be >= reconnect_min_delay"
            )
        if isinstance(self.will_qos, bool):
            raise ValueError("will_qos must be 0, 1 or 2")
        for name in ("clean_session", "use_tls", "tls_insecure", "will_retain"):
            if not isinstance(getattr(self, name), bool):
                raise ValueError(f"{name} must be boolean")
        if self.will_qos not in (0, 1, 2):
            raise ValueError("will_qos must be 0, 1 or 2")
        if not isinstance(self.will_payload, (str, dict)):
            raise ValueError("will_payload must be a string or mapping")
        if self.keyfile and not self.certfile:
            raise ValueError("keyfile requires certfile")
        if not self.use_tls and any(
            (self.ca_certs, self.certfile, self.keyfile, self.tls_insecure)
        ):
            raise ValueError("TLS options require use_tls=True")
        if self.will_payload and not self.will_topic:
            raise ValueError("will_payload requires will_topic")


__all__ = ["MqttSettings"]
