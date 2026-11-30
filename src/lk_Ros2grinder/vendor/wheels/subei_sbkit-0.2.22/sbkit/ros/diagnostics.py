"""Transport-neutral ROS graph snapshots and health evaluation."""

from __future__ import annotations

from collections.abc import Iterable, Mapping
from dataclasses import dataclass
from typing import Any

from .waits import normalize_ros_name

_ACTION_SERVICE_SUFFIX = "/_action/send_goal"


@dataclass(frozen=True)
class RosGraphSnapshot:
    """Names currently visible through ROS graph discovery."""

    topics: tuple[str, ...] = ()
    services: tuple[str, ...] = ()
    action_servers: tuple[str, ...] = ()

    def as_dict(self) -> dict[str, list[str]]:
        return {
            "topics": list(self.topics),
            "services": list(self.services),
            "action_servers": list(self.action_servers),
        }


@dataclass(frozen=True)
class RosHealthReport:
    """Structured result of one ROS health evaluation."""

    healthy: bool
    status: str
    rclpy_ok: bool
    node_ready: bool
    executor_alive: bool
    node_name: str
    graph: RosGraphSnapshot
    missing_topics: tuple[str, ...] = ()
    missing_services: tuple[str, ...] = ()
    missing_actions: tuple[str, ...] = ()
    stale_topics: tuple[str, ...] = ()
    reasons: tuple[str, ...] = ()

    def as_dict(self) -> dict[str, Any]:
        return {
            "healthy": self.healthy,
            "status": self.status,
            "rclpy_ok": self.rclpy_ok,
            "node_ready": self.node_ready,
            "executor_alive": self.executor_alive,
            "node_name": self.node_name,
            "graph": self.graph.as_dict(),
            "missing_topics": list(self.missing_topics),
            "missing_services": list(self.missing_services),
            "missing_actions": list(self.missing_actions),
            "stale_topics": list(self.stale_topics),
            "reasons": list(self.reasons),
        }


def _sorted_names(values: Iterable[Any], *, pairs: bool = False) -> tuple[str, ...]:
    names = {
        normalize_ros_name(item[0] if pairs else item)
        for item in values or ()
    }
    return tuple(sorted(names))


def collect_graph_snapshot(node: Any) -> RosGraphSnapshot:
    """Collect topics, services, and action servers without raising on failure."""

    if node is None:
        return RosGraphSnapshot()
    try:
        topics = _sorted_names(node.get_topic_names_and_types(), pairs=True)
    except Exception:
        topics = ()
    try:
        services = _sorted_names(node.get_service_names_and_types(), pairs=True)
    except Exception:
        services = ()
    actions = tuple(
        sorted(
            name[: -len(_ACTION_SERVICE_SUFFIX)]
            for name in services
            if name.endswith(_ACTION_SERVICE_SUFFIX)
        )
    )
    return RosGraphSnapshot(topics=topics, services=services, action_servers=actions)


def _node_name(node: Any) -> str:
    try:
        return str(node.get_name())
    except Exception:
        return "N/A"


def diagnose_ros(
    *,
    rclpy_ok: bool,
    node: Any = None,
    executor_alive: bool = True,
    required_topics: Iterable[str] = (),
    required_services: Iterable[str] = (),
    required_actions: Iterable[str] = (),
    topic_ages: Mapping[str, float] | None = None,
    max_topic_age: float | None = None,
    topic_max_ages: Mapping[str, float] | None = None,
    snapshot: RosGraphSnapshot | None = None,
) -> RosHealthReport:
    """Evaluate ROS readiness against optional required graph endpoints.

    Node or discovery failures produce a structured degraded/unavailable
    report rather than raising. ``topic_ages`` is optional and useful when the
    caller tracks the arrival time of high-rate telemetry. Per-topic limits in
    ``topic_max_ages`` override the global ``max_topic_age``.
    """

    if max_topic_age is not None and max_topic_age < 0:
        raise ValueError("max_topic_age must be >= 0")
    per_topic_limits = dict(topic_max_ages or {})
    if any(float(limit) < 0 for limit in per_topic_limits.values()):
        raise ValueError("topic_max_ages values must be >= 0")

    graph = snapshot if snapshot is not None else collect_graph_snapshot(node)
    node_ready = node is not None
    expected_topics = {normalize_ros_name(name) for name in required_topics}
    expected_services = {normalize_ros_name(name) for name in required_services}
    expected_actions = {normalize_ros_name(name) for name in required_actions}

    missing_topics = tuple(sorted(expected_topics.difference(graph.topics)))
    missing_services = tuple(sorted(expected_services.difference(graph.services)))
    missing_actions = tuple(sorted(expected_actions.difference(graph.action_servers)))

    stale_topics: tuple[str, ...] = ()
    if topic_ages:
        limits = {
            normalize_ros_name(name): float(limit)
            for name, limit in per_topic_limits.items()
        }
        stale = set()
        for name, age in topic_ages.items():
            normalized = normalize_ros_name(name)
            limit = limits.get(normalized, max_topic_age)
            if limit is not None and float(age) > float(limit):
                stale.add(normalized)
        stale_topics = tuple(sorted(stale))

    reasons: list[str] = []
    if not rclpy_ok:
        reasons.append("rclpy unavailable")
    if not node_ready:
        reasons.append("ROS node unavailable")
    if node_ready and not executor_alive:
        reasons.append("executor not running")
    if missing_topics:
        reasons.append("missing topics: " + ", ".join(missing_topics))
    if missing_services:
        reasons.append("missing services: " + ", ".join(missing_services))
    if missing_actions:
        reasons.append("missing actions: " + ", ".join(missing_actions))
    if stale_topics:
        reasons.append("stale topics: " + ", ".join(stale_topics))

    if not rclpy_ok or not node_ready:
        status = "unavailable"
    elif reasons:
        status = "degraded"
    else:
        status = "ok"

    return RosHealthReport(
        healthy=status == "ok",
        status=status,
        rclpy_ok=bool(rclpy_ok),
        node_ready=node_ready,
        executor_alive=bool(executor_alive),
        node_name=_node_name(node) if node_ready else "N/A",
        graph=graph,
        missing_topics=missing_topics,
        missing_services=missing_services,
        missing_actions=missing_actions,
        stale_topics=stale_topics,
        reasons=tuple(reasons),
    )


_UNSET = object()


def diagnose_endpoint_profile_live(
    profile: Any,
    *,
    node: Any = _UNSET,
    topic_ages: Mapping[str, float] | None = None,
    freshness: Any = None,
    snapshot: RosGraphSnapshot | None = None,
    rclpy_ok: bool | None = None,
    executor_alive: bool | None = None,
) -> RosHealthReport:
    """Diagnose an endpoint profile against the current ROS process.

    Explicit arguments are useful in tests and alternate runtimes.  Omitted
    values are read from ``sbkit.ros`` lifecycle state without raising.
    """
    if topic_ages is None and freshness is not None:
        topic_ages = freshness.ages()

    if node is _UNSET or rclpy_ok is None or executor_alive is None:
        from .core import ros_lifecycle as lifecycle

        if node is _UNSET:
            try:
                from .state.robot_state import robot_state

                online = robot_state.robot_status_str == "online"
            except Exception:
                online = False
            node = lifecycle._tn.twist_publisher if online else None
        if executor_alive is None:
            thread = lifecycle._executor_thread
            executor_alive = bool(thread is not None and thread.is_alive())
        if rclpy_ok is None:
            try:
                import rclpy

                rclpy_ok = bool(rclpy.ok())
            except Exception:
                rclpy_ok = False

    return profile.diagnose(
        rclpy_ok=bool(rclpy_ok),
        node=node,
        executor_alive=bool(executor_alive),
        topic_ages=topic_ages,
        snapshot=snapshot,
    )


__all__ = [
    "RosGraphSnapshot",
    "RosHealthReport",
    "collect_graph_snapshot",
    "diagnose_ros",
    "diagnose_endpoint_profile_live",
]
