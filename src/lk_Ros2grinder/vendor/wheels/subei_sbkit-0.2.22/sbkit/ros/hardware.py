"""Hardware capability contracts and deterministic in-memory mocks.

Concrete chassis, lift, and actuator implementations remain in the robot
project. This module defines the narrow contracts and test doubles needed by
ROS-facing orchestration code without importing ROS or model-specific modules.
"""

from __future__ import annotations

import math
import time
from collections import deque
from collections.abc import Callable
from dataclasses import dataclass
from typing import Any, Protocol


@dataclass(frozen=True)
class VelocityCommand:
    linear: float = 0.0
    angular: float = 0.0
    lateral: float = 0.0

    def __post_init__(self) -> None:
        if (
            not math.isfinite(float(self.linear))
            or not math.isfinite(float(self.angular))
            or not math.isfinite(float(self.lateral))
        ):
            raise ValueError("velocity values must be finite")


@dataclass(frozen=True)
class Pose2D:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0


@dataclass(frozen=True)
class ChassisState:
    pose: Pose2D
    linear: float = 0.0
    angular: float = 0.0
    emergency_stop: bool = False
    stamp: float = 0.0


@dataclass(frozen=True)
class ActuatorState:
    available: bool
    moving: bool
    position: float
    target: float
    fault: str = ""
    stamp: float = 0.0


class ChassisController(Protocol):
    """Minimal chassis contract used by ROS command/routing layers."""

    def command_velocity(self, command: VelocityCommand) -> None: ...

    def stop(self) -> None: ...

    def snapshot(self) -> ChassisState: ...


class ActuatorController(Protocol):
    """Minimal actuator contract for lifts, tools, and other one-axis devices."""

    def set_target(self, target: float) -> None: ...

    def stop(self) -> None: ...

    def snapshot(self) -> ActuatorState: ...


class MockChassisController:
    """Deterministic chassis double used by unit tests and simulation."""

    def __init__(
        self,
        *,
        clock: Callable[[], float] = time.monotonic,
        history_size: int = 32,
    ) -> None:
        if history_size <= 0:
            raise ValueError("history_size must be > 0")
        self._clock = clock
        self._history: deque[VelocityCommand] = deque(maxlen=history_size)
        self._state = ChassisState(pose=Pose2D(), stamp=clock())

    def command_velocity(self, command: VelocityCommand) -> None:
        if not isinstance(command, VelocityCommand):
            raise TypeError("command must be VelocityCommand")
        if self._state.emergency_stop and (command.linear or command.angular):
            raise RuntimeError("chassis is in emergency stop")
        self._history.append(command)
        self._state = ChassisState(
            pose=self._state.pose,
            linear=command.linear,
            angular=command.angular,
            emergency_stop=self._state.emergency_stop,
            stamp=self._clock(),
        )

    def stop(self) -> None:
        self.command_velocity(VelocityCommand())

    def set_emergency_stop(self, enabled: bool) -> None:
        self._state = ChassisState(
            pose=self._state.pose,
            emergency_stop=bool(enabled),
            stamp=self._clock(),
        )

    def update_pose(self, pose: Pose2D) -> None:
        self._state = ChassisState(
            pose=pose,
            linear=self._state.linear,
            angular=self._state.angular,
            emergency_stop=self._state.emergency_stop,
            stamp=self._clock(),
        )

    def snapshot(self) -> ChassisState:
        return self._state

    @property
    def commands(self) -> tuple[VelocityCommand, ...]:
        return tuple(self._history)


class MockActuator:
    """Deterministic single-axis actuator double."""

    def __init__(
        self,
        *,
        clock: Callable[[], float] = time.monotonic,
        available: bool = True,
        position: float = 0.0,
    ) -> None:
        self._clock = clock
        value = float(position)
        if not math.isfinite(value):
            raise ValueError("position must be finite")
        self._state = ActuatorState(
            available=available,
            moving=False,
            position=value,
            target=value,
            stamp=clock(),
        )
        self._history: list[float] = []

    def set_target(self, target: float) -> None:
        if not self._state.available:
            raise RuntimeError("actuator is unavailable")
        value = float(target)
        if not math.isfinite(value):
            raise ValueError("target must be finite")
        self._history.append(value)
        self._state = ActuatorState(
            available=True,
            moving=True,
            position=self._state.position,
            target=value,
            stamp=self._clock(),
        )

    def complete(self) -> None:
        """Complete the current mock motion at its target."""

        self._state = ActuatorState(
            available=self._state.available,
            moving=False,
            position=self._state.target,
            target=self._state.target,
            stamp=self._clock(),
        )

    def stop(self) -> None:
        self._state = ActuatorState(
            available=self._state.available,
            moving=False,
            position=self._state.position,
            target=self._state.position,
            stamp=self._clock(),
        )

    def snapshot(self) -> ActuatorState:
        return self._state

    @property
    def targets(self) -> tuple[float, ...]:
        return tuple(self._history)


class HardwareRegistry:
    """Small name-based registry for injected chassis and actuators."""

    def __init__(self) -> None:
        self._components: dict[str, Any] = {}

    def register(self, name: str, component: Any, *, replace: bool = False) -> None:
        key = str(name or "").strip()
        if not key:
            raise ValueError("component name must not be empty")
        if key in self._components and not replace:
            raise KeyError(f"component already registered: {key}")
        self._components[key] = component

    def unregister(self, name: str) -> bool:
        return self._components.pop(str(name or ""), None) is not None

    def get(self, name: str) -> Any:
        return self._components.get(str(name or ""))

    def require(self, name: str) -> Any:
        component = self.get(name)
        if component is None:
            raise KeyError(f"component not registered: {name}")
        return component

    def names(self) -> tuple[str, ...]:
        return tuple(sorted(self._components))


__all__ = [
    "ActuatorController",
    "ActuatorState",
    "ChassisController",
    "ChassisState",
    "HardwareRegistry",
    "MockActuator",
    "MockChassisController",
    "Pose2D",
    "VelocityCommand",
]
