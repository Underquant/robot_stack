"""Thread-safe ROS topic freshness tracking."""

from __future__ import annotations

import math
import threading
import time
from collections.abc import Callable, Iterable, Mapping

from .waits import normalize_ros_name


class TopicFreshnessTracker:
    """Track the last observed monotonic timestamp for ROS topics."""

    def __init__(
        self,
        *,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self._clock = clock
        self._last_seen: dict[str, float] = {}
        self._lock = threading.RLock()

    def mark(self, topic: str, at: float | None = None) -> float:
        timestamp = self._clock() if at is None else float(at)
        if not math.isfinite(timestamp) or timestamp < 0:
            raise ValueError("timestamp must be finite and >= 0")
        name = normalize_ros_name(topic)
        with self._lock:
            self._last_seen[name] = timestamp
        return timestamp

    def age(self, topic: str) -> float | None:
        name = normalize_ros_name(topic)
        with self._lock:
            timestamp = self._last_seen.get(name)
        if timestamp is None:
            return None
        return max(0.0, self._clock() - timestamp)

    def ages(self) -> dict[str, float]:
        now = self._clock()
        with self._lock:
            values = dict(self._last_seen)
        return {
            name: max(0.0, now - timestamp)
            for name, timestamp in values.items()
        }

    def stale(
        self,
        limits: Mapping[str, float],
        *,
        topics: Iterable[str] | None = None,
    ) -> tuple[str, ...]:
        if not limits:
            raise ValueError("at least one freshness limit is required")
        now = self._clock()
        selected = (
            {normalize_ros_name(item) for item in topics}
            if topics is not None
            else {normalize_ros_name(item) for item in limits}
        )
        stale: list[str] = []
        with self._lock:
            for topic in selected:
                if topic in limits:
                    raw_limit = limits[topic]
                elif topic.lstrip("/") in limits:
                    raw_limit = limits[topic.lstrip("/")]
                else:
                    raise ValueError(f"missing freshness limit for topic: {topic}")
                limit = float(raw_limit)
                if not math.isfinite(limit) or limit < 0:
                    raise ValueError(
                        f"freshness limit for {topic} must be finite and >= 0"
                    )
                timestamp = self._last_seen.get(topic)
                if timestamp is None or now - timestamp > limit:
                    stale.append(topic)
        return tuple(sorted(stale))

    def clear(self, topic: str | None = None) -> None:
        with self._lock:
            if topic is None:
                self._last_seen.clear()
            else:
                self._last_seen.pop(normalize_ros_name(topic), None)


__all__ = ["TopicFreshnessTracker"]
