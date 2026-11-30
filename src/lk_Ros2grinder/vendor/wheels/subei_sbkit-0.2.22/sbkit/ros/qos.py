"""Reusable ROS 2 QoS profiles.

The specifications in this module are declarative so importing them does not
require ``rclpy``. Call :meth:`QosSpec.to_profile` inside a ROS process to
create an actual ``rclpy.qos.QoSProfile``.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from typing import Any

_RELIABILITY = {"reliable", "best_effort"}
_DURABILITY = {"volatile", "transient_local"}
_HISTORY = {"keep_last", "keep_all"}


@dataclass(frozen=True)
class QosSpec:
    """A validated, transport-neutral description of a ROS 2 QoS policy."""

    reliability: str = "reliable"
    durability: str = "volatile"
    history: str = "keep_last"
    depth: int = 10

    def __post_init__(self) -> None:
        if self.reliability not in _RELIABILITY:
            raise ValueError(f"unsupported reliability: {self.reliability}")
        if self.durability not in _DURABILITY:
            raise ValueError(f"unsupported durability: {self.durability}")
        if self.history not in _HISTORY:
            raise ValueError(f"unsupported history: {self.history}")
        try:
            depth = int(self.depth)
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError("depth must be an integer >= 1") from exc
        if depth != self.depth or depth < 1:
            raise ValueError("depth must be >= 1")
        object.__setattr__(self, "depth", depth)

    def to_profile(self) -> Any:
        """Create an ``rclpy.qos.QoSProfile`` for publisher/subscription use."""

        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

        reliability = {
            "reliable": ReliabilityPolicy.RELIABLE,
            "best_effort": ReliabilityPolicy.BEST_EFFORT,
        }[self.reliability]
        durability = {
            "volatile": DurabilityPolicy.VOLATILE,
            "transient_local": DurabilityPolicy.TRANSIENT_LOCAL,
        }[self.durability]
        history = {
            "keep_last": HistoryPolicy.KEEP_LAST,
            "keep_all": HistoryPolicy.KEEP_ALL,
        }[self.history]
        return QoSProfile(
            reliability=reliability,
            durability=durability,
            history=history,
            depth=int(self.depth) if self.history == "keep_last" else 1,
        )

    def as_dict(self) -> dict[str, Any]:
        return {
            "reliability": self.reliability,
            "durability": self.durability,
            "history": self.history,
            "depth": int(self.depth),
        }

    @classmethod
    def from_mapping(cls, data: Any) -> QosSpec:
        """Parse a named preset or an ``as_dict()``-compatible mapping."""

        if isinstance(data, cls):
            return data
        if isinstance(data, str):
            return qos_for_name(data)
        if not isinstance(data, Mapping):
            raise ValueError("qos must be a preset name or mapping")
        allowed = {"preset", "reliability", "durability", "history", "depth"}
        unknown = set(data).difference(allowed)
        if unknown:
            raise ValueError(
                "unknown qos field(s): " + ", ".join(sorted(map(str, unknown)))
            )
        if "preset" in data:
            if len(data) != 1:
                raise ValueError("qos preset cannot be combined with explicit fields")
            return qos_for_name(str(data["preset"]))
        return cls(
            reliability=str(data.get("reliability", "reliable")),
            durability=str(data.get("durability", "volatile")),
            history=str(data.get("history", "keep_last")),
            depth=data.get("depth", 10),
        )


# High-rate telemetry (odometry, laser, robot pose stream): loss is preferable
# to backlog. Depth is intentionally small so a stalled consumer cannot grow
# an unbounded queue.
QOS_SENSOR_DATA = QosSpec(
    reliability="best_effort",
    durability="volatile",
    history="keep_last",
    depth=5,
)

# Commands and state transitions that must arrive or fail visibly.
QOS_COMMAND = QosSpec(
    reliability="reliable",
    durability="volatile",
    history="keep_last",
    depth=10,
)

# Status that should converge to the latest value without retaining history.
QOS_STATUS = QosSpec(
    reliability="reliable",
    durability="volatile",
    history="keep_last",
    depth=1,
)

# Static or slowly changing maps and metadata: late subscribers receive the
# latest sample.
QOS_MAP = QosSpec(
    reliability="reliable",
    durability="transient_local",
    history="keep_last",
    depth=1,
)

_PRESETS = {
    "sensor": QOS_SENSOR_DATA,
    "sensor_data": QOS_SENSOR_DATA,
    "command": QOS_COMMAND,
    "status": QOS_STATUS,
    "map": QOS_MAP,
}


def qos_for_name(name: str) -> QosSpec:
    """Resolve a named QoS preset used by declarative endpoint profiles."""

    key = str(name or "").strip().lower()
    try:
        return _PRESETS[key]
    except KeyError as exc:
        choices = ", ".join(sorted(_PRESETS))
        raise ValueError(f"unknown QoS preset: {name!r}; choose from {choices}") from exc


def qos_compatibility_issues(
    publisher: QosSpec,
    subscriber: QosSpec,
) -> tuple[str, ...]:
    """Return ROS QoS compatibility issues for a publisher/subscriber pair."""

    issues: list[str] = []
    if (
        subscriber.reliability == "reliable"
        and publisher.reliability != "reliable"
    ):
        issues.append("reliable subscriber requires a reliable publisher")
    if (
        subscriber.durability == "transient_local"
        and publisher.durability != "transient_local"
    ):
        issues.append(
            "transient-local subscriber requires a transient-local publisher"
        )
    return tuple(issues)


def qos_compatible(publisher: QosSpec, subscriber: QosSpec) -> bool:
    return not qos_compatibility_issues(publisher, subscriber)


__all__ = [
    "QOS_COMMAND",
    "QOS_MAP",
    "QOS_SENSOR_DATA",
    "QOS_STATUS",
    "QosSpec",
    "qos_compatible",
    "qos_compatibility_issues",
    "qos_for_name",
]
