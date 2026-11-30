"""Deadline-based ROS graph and action readiness helpers.

All helpers use ``time.monotonic`` by default and accept injected clock/sleep
functions for deterministic tests. Graph inspection errors are treated as
"not ready yet" so temporary ROS discovery failures do not crash callers.
"""

from __future__ import annotations

import time
from collections.abc import Callable
from typing import Any


def normalize_ros_name(name: str) -> str:
    """Normalize a topic, service, node, or action name to an absolute name."""

    text = str(name or "").strip()
    if not text:
        return "/"
    text = "/" + text.lstrip("/")
    while "//" in text:
        text = text.replace("//", "/")
    return text.rstrip("/") or "/"


def wait_until(
    predicate: Callable[[], bool],
    timeout: float,
    *,
    poll_interval: float = 0.05,
    clock: Callable[[], float] = time.monotonic,
    sleep: Callable[[float], None] = time.sleep,
) -> bool:
    """Poll a predicate until it is true or the monotonic deadline expires."""

    if timeout < 0:
        raise ValueError("timeout must be >= 0")
    if poll_interval <= 0:
        raise ValueError("poll_interval must be > 0")

    deadline = clock() + float(timeout)
    while True:
        if predicate():
            return True
        remaining = deadline - clock()
        if remaining <= 0:
            return False
        sleep(min(float(poll_interval), remaining))


def _safe_ready(predicate: Callable[[], bool]) -> bool:
    try:
        return bool(predicate())
    except Exception:
        return False


def _graph_names(node: Any, method: str, *, pairs: bool) -> set[str]:
    try:
        values = getattr(node, method)()
    except Exception:
        return set()
    names: set[str] = set()
    for item in values or ():
        raw = item[0] if pairs else item
        names.add(normalize_ros_name(raw))
    return names


def wait_for_graph_topic(
    node: Any,
    topic: str,
    timeout: float,
    *,
    poll_interval: float = 0.05,
    clock: Callable[[], float] = time.monotonic,
    sleep: Callable[[float], None] = time.sleep,
) -> bool:
    """Wait until discovery reports ``topic``."""

    expected = normalize_ros_name(topic)
    return wait_until(
        lambda: _safe_ready(
            lambda: expected
            in _graph_names(node, "get_topic_names_and_types", pairs=True)
        ),
        timeout,
        poll_interval=poll_interval,
        clock=clock,
        sleep=sleep,
    )


def wait_for_graph_service(
    node: Any,
    service: str,
    timeout: float,
    *,
    poll_interval: float = 0.05,
    clock: Callable[[], float] = time.monotonic,
    sleep: Callable[[float], None] = time.sleep,
) -> bool:
    """Wait until discovery reports ``service``."""

    expected = normalize_ros_name(service)
    return wait_until(
        lambda: _safe_ready(
            lambda: expected
            in _graph_names(node, "get_service_names_and_types", pairs=True)
        ),
        timeout,
        poll_interval=poll_interval,
        clock=clock,
        sleep=sleep,
    )


def wait_for_graph_node(
    node: Any,
    name: str,
    timeout: float,
    *,
    poll_interval: float = 0.05,
    clock: Callable[[], float] = time.monotonic,
    sleep: Callable[[float], None] = time.sleep,
) -> bool:
    """Wait until discovery reports a node by its fully qualified name."""

    expected = normalize_ros_name(name)

    def _seen() -> bool:
        try:
            values = node.get_node_names_and_namespaces()
        except Exception:
            return False
        names = {
            normalize_ros_name(f"{namespace.rstrip('/')}/{node_name}")
            for node_name, namespace in values
        }
        return expected in names

    return wait_until(
        lambda: _safe_ready(_seen),
        timeout,
        poll_interval=poll_interval,
        clock=clock,
        sleep=sleep,
    )


def wait_for_action_server(
    action_client: Any,
    timeout: float,
    *,
    poll_interval: float = 0.05,
    clock: Callable[[], float] = time.monotonic,
    sleep: Callable[[float], None] = time.sleep,
) -> bool:
    """Wait until an ``rclpy.action.ActionClient`` reports a ready server."""

    def _ready() -> bool:
        checker = getattr(action_client, "server_is_ready", None)
        if callable(checker):
            return bool(checker())
        wait = getattr(action_client, "wait_for_server", None)
        if callable(wait):
            return bool(wait(timeout_sec=0.0))
        return False

    return wait_until(
        lambda: _safe_ready(_ready),
        timeout,
        poll_interval=poll_interval,
        clock=clock,
        sleep=sleep,
    )


__all__ = [
    "normalize_ros_name",
    "wait_for_action_server",
    "wait_for_graph_node",
    "wait_for_graph_service",
    "wait_for_graph_topic",
    "wait_until",
]
