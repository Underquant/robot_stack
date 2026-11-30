"""Thread-safe MQTT subscription registry."""

from __future__ import annotations

import threading
from dataclasses import dataclass

from .mqtt_topics import validate_mqtt_topic_filter


@dataclass(frozen=True)
class MqttSubscription:
    """One topic filter and requested QoS."""

    topic_filter: str
    qos: int = 1


class MqttSubscriptionRegistry:
    """Deduplicated topic-filter registry with atomic snapshots."""

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._items: dict[str, int] = {}

    @staticmethod
    def _validate(topic_filter: str, qos: int) -> None:
        validate_mqtt_topic_filter(topic_filter)
        if qos not in (0, 1, 2):
            raise ValueError("qos must be 0, 1 or 2")

    def add(self, topic_filter: str, qos: int = 1) -> bool:
        """Add or update a filter; return whether the registry changed."""

        self._validate(topic_filter, qos)
        with self._lock:
            if self._items.get(topic_filter) == qos:
                return False
            self._items[topic_filter] = qos
            return True

    def remove(self, topic_filter: str) -> bool:
        with self._lock:
            return self._items.pop(topic_filter, None) is not None

    def clear(self) -> None:
        with self._lock:
            self._items.clear()

    def contains(self, topic_filter: str, qos: int | None = None) -> bool:
        with self._lock:
            if topic_filter not in self._items:
                return False
            return qos is None or self._items[topic_filter] == qos

    def qos(self, topic_filter: str) -> int | None:
        with self._lock:
            return self._items.get(topic_filter)

    def items(self) -> tuple[MqttSubscription, ...]:
        with self._lock:
            return tuple(
                MqttSubscription(topic_filter, qos)
                for topic_filter, qos in self._items.items()
            )

    def filters(self) -> tuple[str, ...]:
        with self._lock:
            return tuple(self._items)

    def __len__(self) -> int:
        with self._lock:
            return len(self._items)


__all__ = ["MqttSubscription", "MqttSubscriptionRegistry"]
