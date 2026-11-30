"""Deterministic motion-safety gate for ROS command paths.

The gate is transport-neutral and does not import ``rclpy``.  Place one
instance immediately before the component that publishes velocity commands.
It validates, limits, and optionally expires commands, and provides explicit
interlocks plus a latched emergency stop.

This is a software gate, not a replacement for a hardware emergency-stop
circuit.  Stopping requests are never rate-limited.
"""

from __future__ import annotations

import math
import threading
import time
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from typing import Any

from .hardware import VelocityCommand


def _positive_finite(name: str, value: float | None, *, optional: bool = False) -> float | None:
    if value is None:
        if optional:
            return None
        raise ValueError(f"{name} is required")
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise ValueError(f"{name} must be finite and > 0")
    return number


@dataclass(frozen=True)
class MotionLimits:
    """SI-unit limits applied to every admitted velocity command.

    ``max_linear_acceleration`` and ``max_angular_acceleration`` limit command
    magnitude growth. A command that reduces speed or requests zero is applied
    immediately. ``command_timeout`` enables :meth:`MotionSafetySupervisor.watchdog`.
    """

    max_linear: float
    max_angular: float
    max_linear_acceleration: float | None = None
    max_angular_acceleration: float | None = None
    command_timeout: float | None = None
    max_lateral: float | None = None

    def __post_init__(self) -> None:
        object.__setattr__(
            self, "max_linear", _positive_finite("max_linear", self.max_linear)
        )
        object.__setattr__(
            self, "max_angular", _positive_finite("max_angular", self.max_angular)
        )
        object.__setattr__(
            self,
            "max_linear_acceleration",
            _positive_finite(
                "max_linear_acceleration",
                self.max_linear_acceleration,
                optional=True,
            ),
        )
        object.__setattr__(
            self,
            "max_angular_acceleration",
            _positive_finite(
                "max_angular_acceleration",
                self.max_angular_acceleration,
                optional=True,
            ),
        )
        object.__setattr__(
            self,
            "command_timeout",
            _positive_finite(
                "command_timeout", self.command_timeout, optional=True
            ),
        )
        object.__setattr__(
            self,
            "max_lateral",
            _positive_finite("max_lateral", self.max_lateral, optional=True),
        )

    def as_dict(self) -> dict[str, float | None]:
        return {
            "max_linear": self.max_linear,
            "max_angular": self.max_angular,
            "max_linear_acceleration": self.max_linear_acceleration,
            "max_angular_acceleration": self.max_angular_acceleration,
            "command_timeout": self.command_timeout,
            "max_lateral": self.max_lateral,
        }


@dataclass(frozen=True)
class MotionSafetyDecision:
    """Result of one safety evaluation.

    ``issues`` contains stable machine-readable codes. ``accepted`` is false
    when an emergency stop, interlock, or watchdog forced the output to zero;
    speed/slew limiting alone still counts as accepted.
    """

    command: VelocityCommand
    accepted: bool
    stopped: bool
    limited: bool
    issues: tuple[str, ...]
    emergency_stop: bool
    active_interlocks: tuple[str, ...]
    timestamp: float

    def as_dict(self) -> dict[str, Any]:
        return {
            "command": {
                "linear": self.command.linear,
                "angular": self.command.angular,
                "lateral": self.command.lateral,
            },
            "accepted": self.accepted,
            "stopped": self.stopped,
            "limited": self.limited,
            "issues": list(self.issues),
            "emergency_stop": self.emergency_stop,
            "active_interlocks": list(self.active_interlocks),
            "timestamp": self.timestamp,
        }


def _clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


def _slew_axis(
    previous: float,
    target: float,
    acceleration: float | None,
    elapsed: float,
) -> tuple[float, str | None]:
    """Move a command toward a target without increasing speed too quickly."""

    if acceleration is None or target == previous:
        return target, None
    if target == 0.0 or target * previous < 0.0:
        if target == 0.0:
            return 0.0, None
        # A reversal crosses zero. Command zero on this cycle and allow the
        # opposite direction on a later cycle; never jump through zero.
        return 0.0, "direction_reversal_brake"

    if abs(target) <= abs(previous):
        return target, None

    allowed = max(0.0, acceleration * elapsed)
    delta = target - previous
    if abs(delta) <= allowed:
        return target, None
    bounded = previous + math.copysign(allowed, delta)
    return bounded, "slew_limit"


class MotionSafetySupervisor:
    """Thread-safe command gate with interlocks, slew limits, and a watchdog."""

    def __init__(
        self,
        limits: MotionLimits,
        *,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        if not isinstance(limits, MotionLimits):
            raise TypeError("limits must be MotionLimits")
        self._limits = limits
        self._clock = clock
        self._lock = threading.RLock()
        self._interlocks: dict[str, str] = {}
        self._emergency_stop = False
        self._emergency_reason = ""
        self._last_output = VelocityCommand()
        self._last_requested = VelocityCommand()
        self._last_update: float | None = None
        self._last_command_at: float | None = None
        self._last_reset: dict[str, Any] | None = None
        self._has_output = False

    @property
    def limits(self) -> MotionLimits:
        return self._limits

    @property
    def emergency_stop(self) -> bool:
        with self._lock:
            return self._emergency_stop

    def _timestamp(self, at: float | None) -> float:
        timestamp = self._clock() if at is None else float(at)
        if not math.isfinite(timestamp) or timestamp < 0:
            raise ValueError("timestamp must be finite and >= 0")
        return timestamp

    def _active_interlocks(self) -> tuple[str, ...]:
        return tuple(sorted(self._interlocks))

    def _record(
        self,
        *,
        output: VelocityCommand,
        requested: VelocityCommand,
        timestamp: float,
        accepted: bool,
        limited: bool,
        issues: list[str],
        command_seen: bool = True,
    ) -> MotionSafetyDecision:
        self._last_output = output
        self._last_requested = requested
        self._last_update = timestamp
        self._has_output = True
        if command_seen:
            self._last_command_at = timestamp
        return MotionSafetyDecision(
            command=output,
            accepted=accepted,
            stopped=output.linear == 0.0 and output.angular == 0.0,
            limited=limited,
            issues=tuple(dict.fromkeys(issues)),
            emergency_stop=self._emergency_stop,
            active_interlocks=self._active_interlocks(),
            timestamp=timestamp,
        )

    def set_interlock(self, name: str, active: bool, *, reason: str = "") -> None:
        """Set or clear a named software interlock.

        Examples include stale safety telemetry, a charger connection, or an
        active service mode. An active interlock forces non-zero commands to
        zero until it is cleared.
        """

        key = str(name or "").strip()
        if not key:
            raise ValueError("interlock name must not be empty")
        with self._lock:
            if active:
                self._interlocks[key] = str(reason or key)
            else:
                self._interlocks.pop(key, None)

    def clear_interlock(self, name: str) -> bool:
        with self._lock:
            return self._interlocks.pop(str(name or "").strip(), None) is not None

    def trigger_emergency_stop(
        self,
        reason: str = "software_estop",
        *,
        at: float | None = None,
    ) -> None:
        """Latch an emergency stop and record a zero output."""

        timestamp = self._timestamp(at)
        with self._lock:
            if self._last_update is not None and timestamp < self._last_update:
                raise ValueError("timestamp moved backwards")
            if not self._emergency_stop:
                self._emergency_stop = True
                self._emergency_reason = str(reason or "software_estop")
            self._record(
                output=VelocityCommand(),
                requested=self._last_requested,
                timestamp=timestamp,
                accepted=False,
                limited=False,
                issues=["emergency_stop"],
            )

    def reset_emergency_stop(
        self,
        *,
        operator: str,
        note: str = "",
        at: float | None = None,
    ) -> bool:
        """Reset a latched emergency stop when no interlock remains active."""

        if not str(operator or "").strip():
            raise ValueError("operator is required to reset emergency stop")
        timestamp = self._timestamp(at)
        with self._lock:
            if self._last_update is not None and timestamp < self._last_update:
                raise ValueError("timestamp moved backwards")
            if not self._emergency_stop:
                return False
            if self._interlocks:
                return False
            self._emergency_stop = False
            self._emergency_reason = ""
            self._last_output = VelocityCommand()
            self._last_update = timestamp
            self._last_command_at = None
            self._last_reset = {
                "operator": str(operator).strip(),
                "note": str(note or ""),
                "timestamp": timestamp,
            }
            self._has_output = True
            return True

    def submit(
        self,
        command: VelocityCommand,
        *,
        at: float | None = None,
    ) -> MotionSafetyDecision:
        """Validate, limit, and admit a velocity command."""

        if not isinstance(command, VelocityCommand):
            raise TypeError("command must be VelocityCommand")
        timestamp = self._timestamp(at)
        with self._lock:
            if self._last_update is not None and timestamp < self._last_update:
                raise ValueError("timestamp moved backwards")

            if self._emergency_stop or self._interlocks:
                issues = ["emergency_stop"] if self._emergency_stop else []
                issues.extend(f"interlock:{name}" for name in self._active_interlocks())
                return self._record(
                    output=VelocityCommand(),
                    requested=command,
                    timestamp=timestamp,
                    accepted=False,
                    limited=False,
                    issues=issues,
                )

            linear = _clamp(command.linear, self._limits.max_linear)
            angular = _clamp(command.angular, self._limits.max_angular)
            lateral_limit = (
                self._limits.max_lateral
                if self._limits.max_lateral is not None
                else self._limits.max_linear
            )
            lateral = _clamp(command.lateral, lateral_limit)
            issues: list[str] = []
            limited = False
            if linear != command.linear:
                issues.append("linear_speed_limit")
                limited = True
            if angular != command.angular:
                issues.append("angular_speed_limit")
                limited = True
            if lateral != command.lateral:
                issues.append("lateral_speed_limit")
                limited = True

            elapsed = 0.0
            if self._has_output and self._last_update is not None:
                elapsed = timestamp - self._last_update

            if self._has_output:
                linear, linear_issue = _slew_axis(
                    self._last_output.linear,
                    linear,
                    self._limits.max_linear_acceleration,
                    elapsed,
                )
                angular, angular_issue = _slew_axis(
                    self._last_output.angular,
                    angular,
                    self._limits.max_angular_acceleration,
                    elapsed,
                )
                lateral, lateral_issue = _slew_axis(
                    self._last_output.lateral,
                    lateral,
                    self._limits.max_linear_acceleration,
                    elapsed,
                )
                if linear_issue:
                    issues.append(f"linear_{linear_issue}")
                    limited = True
                if angular_issue:
                    issues.append(f"angular_{angular_issue}")
                    limited = True
                if lateral_issue:
                    issues.append(f"lateral_{lateral_issue}")
                    limited = True

            return self._record(
                output=VelocityCommand(linear, angular, lateral),
                requested=command,
                timestamp=timestamp,
                accepted=True,
                limited=limited,
                issues=issues,
            )

    def watchdog(self, *, at: float | None = None) -> MotionSafetyDecision:
        """Return the last safe command, or zero it after command expiration."""

        timestamp = self._timestamp(at)
        with self._lock:
            if self._last_update is not None and timestamp < self._last_update:
                raise ValueError("timestamp moved backwards")
            issues: list[str] = []
            expired = False
            if self._last_command_at is None:
                expired = True
                issues.append("no_command")
            elif self._limits.command_timeout is not None:
                expired = timestamp - self._last_command_at > self._limits.command_timeout
                if expired:
                    issues.append("command_timeout")

            output = VelocityCommand() if expired else self._last_output
            return self._record(
                output=output,
                requested=self._last_requested,
                timestamp=timestamp,
                accepted=not expired,
                limited=False,
                issues=issues,
                command_seen=False,
            )

    def stop(
        self,
        *,
        reason: str = "stop_requested",
        at: float | None = None,
    ) -> MotionSafetyDecision:
        """Immediately command zero without latching emergency stop."""

        timestamp = self._timestamp(at)
        with self._lock:
            if self._last_update is not None and timestamp < self._last_update:
                raise ValueError("timestamp moved backwards")
            return self._record(
                output=VelocityCommand(),
                requested=VelocityCommand(),
                timestamp=timestamp,
                accepted=True,
                limited=False,
                issues=[str(reason or "stop_requested")],
            )

    def snapshot(self) -> dict[str, Any]:
        """Expose a JSON-ready view for diagnostics and tests."""

        with self._lock:
            return {
                "limits": self._limits.as_dict(),
                "emergency_stop": self._emergency_stop,
                "emergency_reason": self._emergency_reason,
                "interlocks": dict(sorted(self._interlocks.items())),
                "last_command": {
                    "linear": self._last_output.linear,
                    "angular": self._last_output.angular,
                    "lateral": self._last_output.lateral,
                },
                "last_requested": {
                    "linear": self._last_requested.linear,
                    "angular": self._last_requested.angular,
                    "lateral": self._last_requested.lateral,
                },
                "last_update": self._last_update,
                "last_command_at": self._last_command_at,
                "last_emergency_reset": dict(self._last_reset)
                if self._last_reset is not None
                else None,
            }


def apply_safety_command(
    supervisor: MotionSafetySupervisor,
    payload: Mapping[str, Any],
    *,
    at: float | None = None,
) -> dict[str, Any]:
    """Apply a JSON-friendly runtime safety command.

    Supported actions are ``estop``, ``reset``, ``interlock``, and
    ``clear_interlock``. The helper never raises for invalid user data; it
    returns ``{"ok": ..., "message": ..., "stops_motion": ...}``.
    """

    if not isinstance(supervisor, MotionSafetySupervisor):
        raise TypeError("supervisor must be MotionSafetySupervisor")
    if not isinstance(payload, Mapping):
        return {"ok": False, "message": "command must be a mapping", "stops_motion": False}
    action = str(payload.get("action") or "").strip().lower()
    try:
        if action == "estop":
            reason = str(payload.get("reason") or "remote_estop")
            supervisor.trigger_emergency_stop(reason, at=at)
            return {
                "ok": True,
                "message": f"emergency stop latched: {reason}",
                "stops_motion": True,
            }
        if action == "reset":
            ok = supervisor.reset_emergency_stop(
                operator=str(payload.get("operator") or ""),
                note=str(payload.get("note") or ""),
                at=at,
            )
            return {
                "ok": ok,
                "message": (
                    "emergency stop reset"
                    if ok
                    else "emergency stop not active or interlock still present"
                ),
                "stops_motion": False,
            }
        if action == "interlock":
            name = str(payload.get("name") or "").strip()
            if not name:
                return {
                    "ok": False,
                    "message": "interlock name is required",
                    "stops_motion": False,
                }
            raw_active = payload.get("active", True)
            if not isinstance(raw_active, bool):
                return {
                    "ok": False,
                    "message": "interlock active must be a boolean",
                    "stops_motion": False,
                }
            supervisor.set_interlock(
                name,
                raw_active,
                reason=str(payload.get("reason") or ""),
            )
            return {
                "ok": True,
                "message": f"interlock {name} {'active' if raw_active else 'cleared'}",
                "stops_motion": raw_active,
            }
        if action == "clear_interlock":
            name = str(payload.get("name") or "").strip()
            if not name:
                return {
                    "ok": False,
                    "message": "interlock name is required",
                    "stops_motion": False,
                }
            return {
                "ok": True,
                "message": (
                    f"interlock {name} cleared"
                    if supervisor.clear_interlock(name)
                    else f"interlock {name} was not active"
                ),
                "stops_motion": False,
            }
        return {
            "ok": False,
            "message": f"unknown safety action: {action or '<empty>'}",
            "stops_motion": False,
        }
    except (TypeError, ValueError) as exc:
        return {"ok": False, "message": str(exc), "stops_motion": False}


__all__ = [
    "MotionLimits",
    "MotionSafetyDecision",
    "MotionSafetySupervisor",
    "apply_safety_command",
]
