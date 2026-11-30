"""MQTT topic 与 topic filter 的通用校验和匹配。"""

from __future__ import annotations

import threading
from typing import Generic, TypeVar

MAX_MQTT_TOPIC_BYTES = 65535
T = TypeVar("T")


class MqttTopicError(ValueError):
    """topic 或 topic filter 不符合 MQTT 编码/通配符规则。"""


def _encoded_length(value: str, label: str) -> int:
    if not isinstance(value, str):
        raise MqttTopicError(f"{label} must be a string")
    if not value:
        raise MqttTopicError(f"{label} must not be empty")
    if "\x00" in value:
        raise MqttTopicError(f"{label} must not contain NUL")
    try:
        encoded = value.encode("utf-8")
    except UnicodeEncodeError as exc:
        raise MqttTopicError(f"{label} is not valid UTF-8") from exc
    if len(encoded) > MAX_MQTT_TOPIC_BYTES:
        raise MqttTopicError(
            f"{label} exceeds {MAX_MQTT_TOPIC_BYTES} UTF-8 bytes"
        )
    return len(encoded)


def validate_mqtt_topic(topic: str) -> str:
    """校验可发布/可匹配的具体 topic name，不允许 ``+`` 或 ``#``。"""

    _encoded_length(topic, "topic")
    if "+" in topic or "#" in topic:
        raise MqttTopicError("topic must not contain wildcards")
    return topic


def validate_mqtt_topic_filter(topic_filter: str) -> str:
    """校验订阅 filter 中 ``+`` / ``#`` 只能占完整 topic level。"""

    _encoded_length(topic_filter, "topic_filter")
    levels = topic_filter.split("/")
    for index, level in enumerate(levels):
        if "#" in level and (level != "#" or index != len(levels) - 1):
            raise MqttTopicError("'#' must be the final complete topic level")
        if "+" in level and level != "+":
            raise MqttTopicError("'+' must occupy a complete topic level")
    return topic_filter


def mqtt_topic_matches(topic_filter: str, topic: str) -> bool:
    """Return whether a concrete topic matches a subscription filter."""

    validate_mqtt_topic_filter(topic_filter)
    validate_mqtt_topic(topic)
    if topic.startswith("$") and not topic_filter.startswith("$"):
        return False

    filter_levels = topic_filter.split("/")
    topic_levels = topic.split("/")
    topic_index = 0
    for filter_level in filter_levels:
        if filter_level == "#":
            return True
        if topic_index >= len(topic_levels):
            return False
        topic_level = topic_levels[topic_index]
        if filter_level != "+" and filter_level != topic_level:
            return False
        topic_index += 1
    return topic_index == len(topic_levels)


def _topic_specificity(topic_filter: str) -> tuple[int, int, int, int, int]:
    levels = topic_filter.split("/")
    has_hash = int("#" in levels)
    literal_levels = sum(
        level not in ("+", "#") for level in levels
    )
    plus_levels = levels.count("+")
    return (
        1 if has_hash else 0,
        -literal_levels,
        -len(levels),
        plus_levels,
        len(topic_filter),
    )


class MqttTopicRouter(Generic[T]):
    """线程安全的 MQTT topic filter 路由器。

    同一 filter 只能注册一次；``replace=True`` 可原位替换。匹配结果按精确度
    排序：精确 topic 优先，其次字面层级更多、filter 更长的模式，``#`` 最后。
    """

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._routes: dict[str, tuple[int, T]] = {}
        self._order = 0

    def register(
        self,
        topic_filter: str,
        value: T,
        *,
        replace: bool = False,
    ) -> None:
        validate_mqtt_topic_filter(topic_filter)
        with self._lock:
            if topic_filter in self._routes and not replace:
                raise ValueError(f"topic filter already registered: {topic_filter}")
            order = self._routes.get(topic_filter, (self._order, value))[0]
            if topic_filter not in self._routes:
                self._order += 1
            self._routes[topic_filter] = (order, value)

    def unregister(self, topic_filter: str) -> bool:
        with self._lock:
            return self._routes.pop(topic_filter, None) is not None

    def clear(self) -> None:
        with self._lock:
            self._routes.clear()

    def matching(self, topic: str) -> list[T]:
        """返回全部匹配值，按协议特异性从高到低排序。"""

        validate_mqtt_topic(topic)
        with self._lock:
            matches = [
                (topic_filter, order, value)
                for topic_filter, (order, value) in self._routes.items()
                if mqtt_topic_matches(topic_filter, topic)
            ]
        matches.sort(
            key=lambda item: (
                _topic_specificity(item[0]),
                item[1],
            )
        )
        return [value for _filter, _order, value in matches]

    def resolve(self, topic: str) -> T | None:
        """返回特异性最高的匹配值；无匹配返回 ``None``。"""

        matches = self.matching(topic)
        return matches[0] if matches else None

    @property
    def filters(self) -> tuple[str, ...]:
        with self._lock:
            return tuple(self._routes)

    def __len__(self) -> int:
        with self._lock:
            return len(self._routes)


__all__ = [
    "MAX_MQTT_TOPIC_BYTES",
    "MqttTopicError",
    "MqttTopicRouter",
    "mqtt_topic_matches",
    "validate_mqtt_topic",
    "validate_mqtt_topic_filter",
]
