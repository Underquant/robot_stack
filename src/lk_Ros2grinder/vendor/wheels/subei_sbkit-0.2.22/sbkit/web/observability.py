"""Unified runtime diagnostics and optional Prometheus metrics."""

from __future__ import annotations

import os
import platform
import threading
import time
from typing import Any

from fastapi import APIRouter
from fastapi.responses import PlainTextResponse

from ..common.api.response import ok_result
from .readiness import ReadinessRegistry


def _safe_call(fn, default):
    try:
        return fn()
    except Exception as exc:
        return {
            "error": f"{type(exc).__name__}: {exc}",
            "value": default,
        }


def collect_runtime_metrics(
    readiness: ReadinessRegistry | None = None,
    *,
    readiness_report: Any = None,
) -> dict[str, Any]:
    from ..common.runtime.logging import log_writer_status
    from ..commonDb import DATABASE_METRICS

    result: dict[str, Any] = {
        "generated_at": time.time(),
        "process": {
            "pid": os.getpid(),
            "threads": threading.active_count(),
            "python": platform.python_version(),
            "platform": platform.platform(),
        },
        "database": DATABASE_METRICS.snapshot(),
        "logging": _safe_call(log_writer_status, {}),
    }
    if readiness is not None and readiness_report is not None:
        result["readiness"] = readiness_report.as_dict()

    try:
        from ..commonIot import get_link_status

        result["mqtt"] = get_link_status()
    except Exception as exc:
        result["mqtt"] = {"error": f"{type(exc).__name__}: {exc}"}

    try:
        from ..cloud import pending_count

        result["cloud_outbox"] = {"pending": pending_count()}
    except Exception as exc:
        result["cloud_outbox"] = {"error": f"{type(exc).__name__}: {exc}"}

    try:
        from ..ros import get_ros2_info, is_ros_healthy

        result["ros"] = {
            "healthy": bool(is_ros_healthy()),
            "info": get_ros2_info(),
        }
    except Exception as exc:
        result["ros"] = {"error": f"{type(exc).__name__}: {exc}"}

    try:
        from ..ros.state.robot_state import robot_state

        result["websocket_clients"] = int(robot_state.client_count)
    except Exception:
        result["websocket_clients"] = 0
    return result


def _escape_label(value: Any) -> str:
    return str(value).replace("\\", "\\\\").replace("\n", "\\n").replace('"', '\\"')


def render_prometheus(metrics: dict[str, Any]) -> str:
    lines = [
        "# HELP sbkit_info Common robot runtime information",
        "# TYPE sbkit_info gauge",
    ]
    readiness = metrics.get("readiness") or {}
    version = readiness.get("version", "")
    lines.append(f'sbkit_info{{version="{_escape_label(version)}"}} 1')
    lines.extend([
        "# HELP sbkit_threads Active Python threads",
        "# TYPE sbkit_threads gauge",
        f"sbkit_threads {metrics.get('process', {}).get('threads', 0)}",
    ])

    if readiness:
        lines.extend([
            "# HELP sbkit_ready Overall readiness",
            "# TYPE sbkit_ready gauge",
            f"sbkit_ready {1 if readiness.get('ready') else 0}",
        ])
        for name, check in sorted((readiness.get("checks") or {}).items()):
            lines.append(
                f'sbkit_probe_ok{{name="{_escape_label(name)}"}} '
                f'{1 if check.get("ok") else 0}'
            )

    mqtt = metrics.get("mqtt") or {}
    mqtt_counters = mqtt.get("counters") or {}
    lines.extend([
        "# HELP sbkit_mqtt_connected Cloud MQTT connection state",
        "# TYPE sbkit_mqtt_connected gauge",
        f"sbkit_mqtt_connected {1 if mqtt.get('connected') else 0}",
        "# HELP sbkit_mqtt_offline_seconds Current offline duration",
        "# TYPE sbkit_mqtt_offline_seconds gauge",
        f"sbkit_mqtt_offline_seconds {float(mqtt.get('offline_seconds') or 0)}",
        "# HELP sbkit_mqtt_published_total MQTT publish requests accepted",
        "# TYPE sbkit_mqtt_published_total counter",
        f"sbkit_mqtt_published_total {int(mqtt_counters.get('publish_ok', 0) or 0)}",
        "# HELP sbkit_mqtt_publish_failures_total MQTT publish failures or offline drops",
        "# TYPE sbkit_mqtt_publish_failures_total counter",
        f"sbkit_mqtt_publish_failures_total {int(mqtt_counters.get('publish_failed', 0) or 0)}",
        "# HELP sbkit_mqtt_received_total MQTT messages received",
        "# TYPE sbkit_mqtt_received_total counter",
        f"sbkit_mqtt_received_total {int(mqtt_counters.get('received', 0) or 0)}",
        "# HELP sbkit_mqtt_reconnects_total MQTT recoveries after an outage",
        "# TYPE sbkit_mqtt_reconnects_total counter",
        f"sbkit_mqtt_reconnects_total {int(mqtt_counters.get('reconnect', 0) or 0)}",
        "# HELP sbkit_mqtt_subscribe_failures_total MQTT subscribe failures",
        "# TYPE sbkit_mqtt_subscribe_failures_total counter",
        f"sbkit_mqtt_subscribe_failures_total {int(mqtt_counters.get('subscribe_failed', 0) or 0)}",
    ])

    ros = metrics.get("ros") or {}
    lines.extend([
        "# HELP sbkit_ros_healthy ROS executor health",
        "# TYPE sbkit_ros_healthy gauge",
        f"sbkit_ros_healthy {1 if ros.get('healthy') else 0}",
    ])

    logging = metrics.get("logging") or {}
    lines.extend([
        "# HELP sbkit_log_queue_size Pending async log lines",
        "# TYPE sbkit_log_queue_size gauge",
        f"sbkit_log_queue_size {int(logging.get('queue_size', 0) or 0)}",
        "# HELP sbkit_log_dropped_total Dropped async log lines",
        "# TYPE sbkit_log_dropped_total counter",
        f"sbkit_log_dropped_total {int(logging.get('dropped', 0) or 0)}",
    ])

    outbox = metrics.get("cloud_outbox") or {}
    lines.extend([
        "# HELP sbkit_outbox_pending Pending cloud events",
        "# TYPE sbkit_outbox_pending gauge",
        f"sbkit_outbox_pending {int(outbox.get('pending', 0) or 0)}",
        "# HELP sbkit_ws_clients Connected WebSocket clients",
        "# TYPE sbkit_ws_clients gauge",
        f"sbkit_ws_clients {int(metrics.get('websocket_clients', 0) or 0)}",
    ])

    database = metrics.get("database") or {}
    lines.extend([
        "# HELP sbkit_db_query_total SQLite instrumented statements",
        "# TYPE sbkit_db_query_total counter",
        f"sbkit_db_query_total {int(database.get('query_count', 0) or 0)}",
        "# HELP sbkit_db_query_errors_total SQLite statement errors",
        "# TYPE sbkit_db_query_errors_total counter",
        f"sbkit_db_query_errors_total {int(database.get('error_count', 0) or 0)}",
        "# HELP sbkit_db_slow_query_total SQLite statements above threshold",
        "# TYPE sbkit_db_slow_query_total counter",
        f"sbkit_db_slow_query_total {int(database.get('slow_query_count', 0) or 0)}",
        "# HELP sbkit_db_query_max_ms Maximum observed statement latency",
        "# TYPE sbkit_db_query_max_ms gauge",
        f"sbkit_db_query_max_ms {float(database.get('max_ms', 0) or 0)}",
    ])
    return "\n".join(lines) + "\n"


def create_observability_router(
    readiness: ReadinessRegistry,
    *,
    metrics_path: str = "/metrics",
    diagnostics_path: str = "/api/v1/diagnostics",
) -> APIRouter:
    router = APIRouter(tags=["observability"])

    @router.get(metrics_path, include_in_schema=False)
    async def prometheus_metrics():
        report = await readiness.snapshot()
        metrics = collect_runtime_metrics(readiness, readiness_report=report)
        return PlainTextResponse(
            render_prometheus(metrics),
            media_type="text/plain; version=0.0.4",
        )

    @router.get(diagnostics_path)
    async def runtime_diagnostics():
        report = await readiness.snapshot()
        return ok_result(
            collect_runtime_metrics(readiness, readiness_report=report)
        )

    return router


__all__ = [
    "collect_runtime_metrics",
    "create_observability_router",
    "render_prometheus",
]
