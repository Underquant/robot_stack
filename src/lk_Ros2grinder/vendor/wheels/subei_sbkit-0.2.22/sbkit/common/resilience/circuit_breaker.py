"""线程安全的通用熔断器。

熔断器用于保护云端、MQTT、数据库等外部依赖：连续失败达到阈值后短暂拒绝
调用，冷却结束只放行少量探测请求，成功后再恢复。它不负责决定哪些异常可
重试，也不改变业务异常类型；调用方可按依赖边界分别创建实例。
"""

from __future__ import annotations

import asyncio
import math
import threading
import time
from collections.abc import Awaitable, Callable
from dataclasses import dataclass
from enum import Enum
from typing import TypeVar

T = TypeVar("T")


class CircuitState(str, Enum):
    """熔断器状态。"""

    CLOSED = "closed"
    OPEN = "open"
    HALF_OPEN = "half_open"


class CircuitOpenError(RuntimeError):
    """熔断器拒绝调用；``retry_after`` 是建议等待秒数。"""

    def __init__(self, retry_after: float = 0.0) -> None:
        self.retry_after = max(0.0, float(retry_after))
        super().__init__(
            f"circuit is open; retry after {self.retry_after:.3g}s"
        )


@dataclass(frozen=True)
class CircuitSnapshot:
    """熔断器当前状态和累计指标。"""

    state: CircuitState
    consecutive_failures: int
    retry_after: float
    half_open_in_flight: int
    half_open_successes: int
    calls: int
    failures: int
    short_circuits: int


class CircuitBreaker:
    """按依赖边界保护的同步 / 异步熔断器。

    ``failure_threshold`` 表示连续失败多少次后打开；``recovery_timeout`` 后
    进入半开状态，最多放行 ``half_open_max_calls`` 个探测请求。连续成功
    ``half_open_success_threshold`` 次后恢复关闭。
    """

    def __init__(
        self,
        *,
        failure_threshold: int = 5,
        recovery_timeout: float = 30.0,
        half_open_max_calls: int = 1,
        half_open_success_threshold: int = 1,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        for name, value in (
            ("failure_threshold", failure_threshold),
            ("half_open_max_calls", half_open_max_calls),
            ("half_open_success_threshold", half_open_success_threshold),
        ):
            if isinstance(value, bool) or not isinstance(value, int) or value < 1:
                raise ValueError(f"{name} must be an integer >= 1")
        if not math.isfinite(float(recovery_timeout)) or recovery_timeout <= 0:
            raise ValueError("recovery_timeout must be a finite number > 0")

        self.failure_threshold = failure_threshold
        self.recovery_timeout = float(recovery_timeout)
        self.half_open_max_calls = half_open_max_calls
        self.half_open_success_threshold = half_open_success_threshold
        self._clock = clock
        self._lock = threading.RLock()
        self._state = CircuitState.CLOSED
        self._consecutive_failures = 0
        self._opened_at: float | None = None
        self._half_open_in_flight = 0
        self._half_open_successes = 0
        self._calls = 0
        self._failures = 0
        self._short_circuits = 0

    def _remaining_locked(self, now: float) -> float:
        if self._state is not CircuitState.OPEN or self._opened_at is None:
            return 0.0
        elapsed = max(0.0, now - self._opened_at)
        return max(0.0, self.recovery_timeout - elapsed)

    def _refresh_locked(self) -> None:
        if self._state is CircuitState.OPEN:
            if self._remaining_locked(self._clock()) <= 0:
                self._state = CircuitState.HALF_OPEN
                self._half_open_in_flight = 0
                self._half_open_successes = 0

    def _before_call_locked(self) -> None:
        self._refresh_locked()
        if self._state is CircuitState.OPEN:
            self._short_circuits += 1
            raise CircuitOpenError(self._remaining_locked(self._clock()))
        if self._state is CircuitState.HALF_OPEN:
            if self._half_open_in_flight >= self.half_open_max_calls:
                self._short_circuits += 1
                raise CircuitOpenError(0.0)
            self._half_open_in_flight += 1
        self._calls += 1

    def _open_locked(self) -> None:
        self._state = CircuitState.OPEN
        self._opened_at = self._clock()
        self._half_open_in_flight = 0
        self._half_open_successes = 0

    def _record_failure_locked(self) -> None:
        self._failures += 1
        if self._state is CircuitState.HALF_OPEN:
            self._half_open_in_flight = max(0, self._half_open_in_flight - 1)
            self._consecutive_failures += 1
            self._open_locked()
            return
        if self._state is CircuitState.CLOSED:
            self._consecutive_failures += 1
            if self._consecutive_failures >= self.failure_threshold:
                self._open_locked()

    def _release_probe_locked(self) -> None:
        """Release a half-open slot when the caller did not produce a result."""

        if self._state is CircuitState.HALF_OPEN:
            self._half_open_in_flight = max(0, self._half_open_in_flight - 1)

    def _record_success_locked(self) -> None:
        if self._state is CircuitState.CLOSED:
            self._consecutive_failures = 0
            return
        if self._state is CircuitState.HALF_OPEN:
            self._half_open_in_flight = max(0, self._half_open_in_flight - 1)
            self._half_open_successes += 1
            if self._half_open_successes >= self.half_open_success_threshold:
                self._state = CircuitState.CLOSED
                self._consecutive_failures = 0
                self._opened_at = None
                self._half_open_successes = 0

    def call(self, operation: Callable[[], T]) -> T:
        """执行同步调用，并自动记录成功或失败。"""

        with self._lock:
            self._before_call_locked()
        try:
            result = operation()
        except Exception:
            with self._lock:
                self._record_failure_locked()
            raise
        except BaseException:
            with self._lock:
                self._release_probe_locked()
            raise
        with self._lock:
            self._record_success_locked()
        return result

    async def call_async(self, operation: Callable[[], Awaitable[T]]) -> T:
        """执行异步调用；任务取消不会计为依赖失败。"""

        with self._lock:
            self._before_call_locked()
        try:
            result = await operation()
        except Exception:
            with self._lock:
                self._record_failure_locked()
            raise
        except BaseException:
            with self._lock:
                self._release_probe_locked()
            raise
        with self._lock:
            self._record_success_locked()
        return result

    def reset(self) -> None:
        """手动恢复关闭状态；累计诊断指标保留。"""

        with self._lock:
            self._state = CircuitState.CLOSED
            self._consecutive_failures = 0
            self._opened_at = None
            self._half_open_in_flight = 0
            self._half_open_successes = 0

    def check_available(self) -> None:
        """只检查当前是否允许发起调用，不占用半开探测名额或累计短路次数。

        调用方可在执行限流等待、申请其他资源之前先做一次预检，避免熔断已
        打开时继续等待；真正发起调用仍应经过 ``call()`` / ``call_async()``。
        """

        with self._lock:
            self._refresh_locked()
            if self._state is CircuitState.OPEN:
                raise CircuitOpenError(self._remaining_locked(self._clock()))

    @property
    def state(self) -> CircuitState:
        """当前状态；读取时也会处理已到期的冷却窗口。"""

        with self._lock:
            self._refresh_locked()
            return self._state

    def snapshot(self) -> CircuitSnapshot:
        """返回当前状态与累计调用指标。"""

        with self._lock:
            self._refresh_locked()
            return CircuitSnapshot(
                state=self._state,
                consecutive_failures=self._consecutive_failures,
                retry_after=self._remaining_locked(self._clock()),
                half_open_in_flight=self._half_open_in_flight,
                half_open_successes=self._half_open_successes,
                calls=self._calls,
                failures=self._failures,
                short_circuits=self._short_circuits,
            )


__all__ = [
    "CircuitBreaker",
    "CircuitOpenError",
    "CircuitSnapshot",
    "CircuitState",
]
