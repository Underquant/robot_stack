"""线程安全的令牌桶限流。

令牌桶允许短时突发、按固定速率恢复，适合限制日志、遥测上报和外部 API
调用。非阻塞入口为 ``try_acquire()``，需要等待时使用同步 ``acquire_sync()``
或异步 ``acquire_async()``。
"""

from __future__ import annotations

import asyncio
import math
import threading
import time
from collections.abc import Awaitable, Callable
from dataclasses import dataclass


class RateLimitTimeout(TimeoutError):
    """在指定超时内未取得令牌；``retry_after`` 为建议等待秒数。"""

    def __init__(self, retry_after: float = 0.0) -> None:
        self.retry_after = max(0.0, float(retry_after))
        super().__init__(
            f"rate limit timeout; retry after {self.retry_after:.3g}s"
        )


@dataclass(frozen=True)
class RateLimitSnapshot:
    """令牌桶当前余量与累计指标。"""

    available_tokens: float
    capacity: float
    refill_per_second: float
    acquired: int
    rejected: int
    total_tokens: float


class TokenBucket:
    """按容量与恢复速率共享令牌的线程安全令牌桶。

    初始桶为满；``capacity`` 同时限制单次可申请的最大令牌数。时钟默认使用
    单调时钟，测试可注入自建时钟。
    """

    def __init__(
        self,
        *,
        capacity: float,
        refill_per_second: float,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        if not math.isfinite(float(capacity)) or capacity <= 0:
            raise ValueError("capacity must be a finite number > 0")
        if (
            not math.isfinite(float(refill_per_second))
            or refill_per_second <= 0
        ):
            raise ValueError("refill_per_second must be a finite number > 0")

        self.capacity = float(capacity)
        self.refill_per_second = float(refill_per_second)
        self._clock = clock
        self._lock = threading.Lock()
        self._tokens = self.capacity
        self._last_refill = self._clock()
        self._acquired = 0
        self._rejected = 0
        self._total_tokens = 0.0

    def _validate_tokens(self, tokens: float) -> float:
        if not math.isfinite(float(tokens)) or tokens <= 0:
            raise ValueError("tokens must be a finite number > 0")
        if tokens > self.capacity:
            raise ValueError("tokens must be <= capacity")
        return float(tokens)

    def _refill_locked(self, now: float | None = None) -> None:
        current = self._clock() if now is None else now
        if current > self._last_refill:
            elapsed = current - self._last_refill
            self._tokens = min(
                self.capacity,
                self._tokens + elapsed * self.refill_per_second,
            )
        self._last_refill = current

    def _take_locked(self, tokens: float) -> bool:
        if self._tokens < tokens:
            return False
        self._tokens -= tokens
        self._acquired += 1
        self._total_tokens += tokens
        return True

    def _retry_after_locked(self, tokens: float) -> float:
        if self._tokens >= tokens:
            return 0.0
        return (tokens - self._tokens) / self.refill_per_second

    def try_acquire(self, tokens: float = 1.0) -> bool:
        """立即尝试取得令牌，不等待。"""

        amount = self._validate_tokens(tokens)
        with self._lock:
            self._refill_locked()
            if self._take_locked(amount):
                return True
            self._rejected += 1
            return False

    def retry_after(self, tokens: float = 1.0) -> float:
        """返回当前取得指定令牌数所需的最短等待秒数。"""

        amount = self._validate_tokens(tokens)
        with self._lock:
            self._refill_locked()
            return self._retry_after_locked(amount)

    def acquire_sync(
        self,
        tokens: float = 1.0,
        *,
        timeout: float | None = None,
        sleep: Callable[[float], None] = time.sleep,
    ) -> None:
        """阻塞到取得令牌；超时抛 ``RateLimitTimeout``。"""

        amount = self._validate_tokens(tokens)
        if timeout is None:
            deadline = None
        else:
            if not math.isfinite(float(timeout)) or timeout < 0:
                raise ValueError("timeout must be a finite number >= 0")
            deadline = self._clock() + float(timeout)

        with self._lock:
            self._refill_locked()
            if self._take_locked(amount):
                return
            self._rejected += 1
            wait = self._retry_after_locked(amount)

        if deadline is not None and timeout == 0:
            raise RateLimitTimeout(wait)

        while True:
            with self._lock:
                self._refill_locked()
                wait = self._retry_after_locked(amount)
                if deadline is not None:
                    remaining = deadline - self._clock()
                    if wait > remaining:
                        raise RateLimitTimeout(wait)
            sleep(wait)
            with self._lock:
                self._refill_locked()
                if self._take_locked(amount):
                    return

    async def acquire_async(
        self,
        tokens: float = 1.0,
        *,
        timeout: float | None = None,
        sleep: Callable[[float], Awaitable[None]] = asyncio.sleep,
    ) -> None:
        """异步等待令牌；任务取消会立即传播。"""

        amount = self._validate_tokens(tokens)
        if timeout is None:
            deadline = None
        else:
            if not math.isfinite(float(timeout)) or timeout < 0:
                raise ValueError("timeout must be a finite number >= 0")
            deadline = self._clock() + float(timeout)

        with self._lock:
            self._refill_locked()
            if self._take_locked(amount):
                return
            self._rejected += 1
            wait = self._retry_after_locked(amount)

        if deadline is not None and timeout == 0:
            raise RateLimitTimeout(wait)

        while True:
            with self._lock:
                self._refill_locked()
                wait = self._retry_after_locked(amount)
                if deadline is not None:
                    remaining = deadline - self._clock()
                    if wait > remaining:
                        raise RateLimitTimeout(wait)
            await sleep(wait)
            with self._lock:
                self._refill_locked()
                if self._take_locked(amount):
                    return

    def reset(self) -> None:
        """恢复满桶并清空累计指标。"""

        with self._lock:
            self._tokens = self.capacity
            self._last_refill = self._clock()
            self._acquired = 0
            self._rejected = 0
            self._total_tokens = 0.0

    @property
    def available_tokens(self) -> float:
        """当前可用于立即申请的令牌数。"""

        with self._lock:
            self._refill_locked()
            return self._tokens

    def snapshot(self) -> RateLimitSnapshot:
        """返回当前余量与累计指标。"""

        with self._lock:
            self._refill_locked()
            return RateLimitSnapshot(
                available_tokens=self._tokens,
                capacity=self.capacity,
                refill_per_second=self.refill_per_second,
                acquired=self._acquired,
                rejected=self._rejected,
                total_tokens=self._total_tokens,
            )


__all__ = ["RateLimitSnapshot", "RateLimitTimeout", "TokenBucket"]
