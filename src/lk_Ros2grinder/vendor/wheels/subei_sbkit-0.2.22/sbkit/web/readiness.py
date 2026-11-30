"""Pluggable liveness and readiness probes for robot-controller services.

The framework is intentionally independent from concrete hardware.  Business
applications register health checks; ``create_app`` installs safe defaults for
the database, ROS and MQTT when those features are enabled.
"""

from __future__ import annotations

import asyncio
import inspect
import os
import threading
import time
from dataclasses import dataclass, field
from typing import Any, Callable, Mapping

from fastapi import APIRouter
from fastapi.responses import JSONResponse

from ..common.api.response import err_result, ok_result


@dataclass(frozen=True)
class ProbeResult:
    name: str
    ok: bool
    required: bool = True
    latency_ms: float = 0.0
    detail: Any = None
    error: str = ""

    def as_dict(self) -> dict:
        data = {
            "ok": self.ok,
            "required": self.required,
            "latency_ms": round(self.latency_ms, 3),
        }
        if self.detail is not None:
            data["detail"] = _json_safe(self.detail)
        if self.error:
            data["error"] = self.error
        return data


@dataclass(frozen=True)
class ReadinessReport:
    ready: bool
    status: str
    checked_at: float
    version: str = ""
    checks: Mapping[str, dict] = field(default_factory=dict)

    def as_dict(self) -> dict:
        return {
            "ready": self.ready,
            "status": self.status,
            "checked_at": self.checked_at,
            "version": self.version,
            "checks": dict(self.checks),
        }


@dataclass(frozen=True)
class _ProbeSpec:
    name: str
    probe: Callable[[], Any]
    required: bool
    timeout: float


def _json_safe(value: Any) -> Any:
    if value is None or isinstance(value, (bool, int, float, str)):
        return value
    if isinstance(value, Mapping):
        return {str(k): _json_safe(v) for k, v in value.items()}
    if isinstance(value, (list, tuple, set, frozenset)):
        return [_json_safe(v) for v in value]
    return repr(value)


def _result_from_value(
    name: str,
    value: Any,
    required: bool,
    latency_ms: float,
) -> ProbeResult:
    if isinstance(value, ProbeResult):
        return ProbeResult(
            name=name,
            ok=value.ok,
            required=required,
            latency_ms=latency_ms,
            detail=value.detail,
            error=value.error,
        )
    if isinstance(value, Mapping):
        return ProbeResult(
            name=name,
            ok=bool(value.get("ok", True)),
            required=required,
            latency_ms=latency_ms,
            detail=value.get("detail", dict(value)),
            error=str(value.get("error", "") or ""),
        )
    if value is None:
        return ProbeResult(name=name, ok=True, required=required, latency_ms=latency_ms)
    if isinstance(value, bool):
        return ProbeResult(name=name, ok=value, required=required, latency_ms=latency_ms)
    return ProbeResult(
        name=name,
        ok=bool(value),
        required=required,
        latency_ms=latency_ms,
        detail=value,
    )


class ReadinessRegistry:
    """Thread-safe registry of named readiness probes."""

    def __init__(self, *, version: str = "", started_at: float | None = None):
        self.version = version
        self.started_at = time.monotonic() if started_at is None else started_at
        self._probes: dict[str, _ProbeSpec] = {}
        self._lock = threading.RLock()

    def register(
        self,
        name: str,
        probe: Callable[[], Any],
        *,
        required: bool = True,
        timeout: float = 2.0,
        replace: bool = False,
    ) -> None:
        clean_name = str(name or "").strip()
        if not clean_name:
            raise ValueError("probe name must not be blank")
        if not callable(probe):
            raise TypeError("probe must be callable")
        if timeout <= 0:
            raise ValueError("probe timeout must be > 0")
        with self._lock:
            if clean_name in self._probes and not replace:
                raise ValueError(f"readiness probe already registered: {clean_name}")
            self._probes[clean_name] = _ProbeSpec(
                clean_name, probe, bool(required), float(timeout)
            )

    def unregister(self, name: str) -> bool:
        with self._lock:
            return self._probes.pop(str(name), None) is not None

    def clear(self) -> None:
        with self._lock:
            self._probes.clear()

    def names(self) -> tuple[str, ...]:
        with self._lock:
            return tuple(self._probes)

    @staticmethod
    async def _invoke(spec: _ProbeSpec) -> ProbeResult:
        started = time.perf_counter()
        try:
            if inspect.iscoroutinefunction(spec.probe):
                value = await spec.probe()
            else:
                value = await asyncio.to_thread(spec.probe)
                if inspect.isawaitable(value):
                    value = await value
            elapsed = (time.perf_counter() - started) * 1000.0
            return _result_from_value(spec.name, value, spec.required, elapsed)
        except asyncio.TimeoutError:
            elapsed = (time.perf_counter() - started) * 1000.0
            return ProbeResult(
                name=spec.name,
                ok=False,
                required=spec.required,
                latency_ms=elapsed,
                error=f"timeout after {spec.timeout:g}s",
            )
        except Exception as exc:
            elapsed = (time.perf_counter() - started) * 1000.0
            return ProbeResult(
                name=spec.name,
                ok=False,
                required=spec.required,
                latency_ms=elapsed,
                error=f"{type(exc).__name__}: {exc}",
            )

    @classmethod
    async def _run_one(cls, spec: _ProbeSpec) -> ProbeResult:
        try:
            return await asyncio.wait_for(cls._invoke(spec), timeout=spec.timeout)
        except asyncio.TimeoutError:
            return ProbeResult(
                name=spec.name,
                ok=False,
                required=spec.required,
                latency_ms=spec.timeout * 1000.0,
                error=f"timeout after {spec.timeout:g}s",
            )

    async def snapshot(self) -> ReadinessReport:
        with self._lock:
            probes = tuple(self._probes.values())
        results = await asyncio.gather(
            *(self._run_one(spec) for spec in probes),
            return_exceptions=False,
        )
        checks = {result.name: result.as_dict() for result in results}
        required_ok = all(
            not result.required or result.ok for result in results
        )
        optional_failed = any(
            not result.required and not result.ok for result in results
        )
        status = "not_ready" if not required_ok else (
            "degraded" if optional_failed else "ready"
        )
        return ReadinessReport(
            ready=required_ok,
            status=status,
            checked_at=time.time(),
            version=self.version,
            checks=checks,
        )

    def live_report(self) -> dict:
        return {
            "status": "alive",
            "version": self.version,
            "pid": os.getpid(),
            "uptime_seconds": round(time.monotonic() - self.started_at, 3),
        }


def create_health_router(
    registry: ReadinessRegistry,
    *,
    prefix: str = "/api/v1",
) -> APIRouter:
    router = APIRouter(prefix=prefix, tags=["health"])

    @router.get("/health/live")
    async def health_live():
        return ok_result(registry.live_report())

    @router.get("/health/ready")
    async def health_ready():
        report = await registry.snapshot()
        data = report.as_dict()
        if report.ready:
            return ok_result(data)
        body = err_result("service not ready")
        body["data"] = data
        return JSONResponse(status_code=503, content=body)

    return router


def _database_probe() -> dict:
    from ..commonDb import get_db

    connection = get_db().conn
    cursor = connection.cursor()
    try:
        cursor.execute("SELECT 1")
        row = cursor.fetchone()
    finally:
        cursor.close()
    return {
        "ok": bool(row and row[0] == 1),
        "detail": {"engine": "sqlite"},
    }


def _ros_probe() -> dict:
    from ..ros import get_ros2_info, get_ros_health_report

    report = get_ros_health_report()
    return {
        "ok": bool(report.healthy),
        "detail": {
            "healthy": bool(report.healthy),
            "status": report.status,
            "node_name": report.node_name,
            "rclpy_ok": report.rclpy_ok,
            "node_ready": report.node_ready,
            "executor_alive": report.executor_alive,
            "missing_topics": list(report.missing_topics),
            "missing_services": list(report.missing_services),
            "missing_actions": list(report.missing_actions),
            "stale_topics": list(report.stale_topics),
            "reasons": list(report.reasons),
            "runtime": get_ros2_info(),
        },
    }


def _mqtt_probe() -> dict:
    from ..commonIot import get_link_status

    status = get_link_status()
    return {
        "ok": bool(status.get("connected")),
        "detail": status,
    }


def _logging_probe() -> dict:
    from ..common.runtime.logging import log_writer_status

    status = log_writer_status()
    return {"ok": True, "detail": status}


def _outbox_probe() -> dict:
    from ..cloud import pending_count

    return {"ok": True, "detail": {"pending": pending_count()}}


def install_runtime_probes(
    registry: ReadinessRegistry,
    *,
    enable_ros: bool = True,
    enable_mqtt: bool = True,
    enable_db: bool = True,
) -> ReadinessRegistry:
    """Register default probes without overriding application probes."""
    existing = set(registry.names())

    def add(name: str, probe: Callable[[], Any], *, required: bool, timeout: float):
        if name not in existing:
            registry.register(name, probe, required=required, timeout=timeout)
            existing.add(name)

    if enable_db:
        add("database", _database_probe, required=True, timeout=2.0)
    if enable_ros:
        add("ros", _ros_probe, required=True, timeout=2.0)
    if enable_mqtt:
        # Field robots must remain controllable while the cloud link is down.
        add("mqtt", _mqtt_probe, required=False, timeout=2.0)
        add("cloud_outbox", _outbox_probe, required=False, timeout=2.0)
    add("log_writer", _logging_probe, required=False, timeout=1.0)
    return registry


__all__ = [
    "ProbeResult",
    "ReadinessReport",
    "ReadinessRegistry",
    "create_health_router",
    "install_runtime_probes",
]
