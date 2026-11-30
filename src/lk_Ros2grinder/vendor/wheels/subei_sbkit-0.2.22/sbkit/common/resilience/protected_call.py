"""组合限流、熔断与重试的统一调用器。"""

from __future__ import annotations

import asyncio
import math
import time
from collections.abc import Awaitable, Callable
from dataclasses import dataclass
from typing import TypeVar

from .circuit_breaker import CircuitBreaker, CircuitOpenError, CircuitSnapshot
from .rate_limit import RateLimitSnapshot, TokenBucket
from .retry import RetryCallback, RetryPolicy

T = TypeVar("T")


@dataclass(frozen=True)
class ProtectedCallSnapshot:
    """组合调用器可观测状态；未配置的层为 ``None``。"""

    circuit: CircuitSnapshot | None
    rate_limit: RateLimitSnapshot | None


class ProtectedCaller:
    """按统一策略执行外部调用。

    每次尝试先预检熔断状态，再等待限流令牌，最后进入熔断保护的业务调用。
    业务异常由 ``RetryPolicy`` 决定是否重试；熔断打开和限流超时直接上抛，
    不再继续重试或计为熔断器失败。
    """

    def __init__(
        self,
        *,
        retry_policy: RetryPolicy = RetryPolicy(),
        circuit_breaker: CircuitBreaker | None = None,
        rate_limiter: TokenBucket | None = None,
        rate_limit_tokens: float = 1.0,
        rate_limit_timeout: float | None = None,
    ) -> None:
        if (
            not math.isfinite(float(rate_limit_tokens))
            or rate_limit_tokens <= 0
        ):
            raise ValueError("rate_limit_tokens must be a finite number > 0")
        if rate_limit_timeout is not None and (
            not math.isfinite(float(rate_limit_timeout))
            or rate_limit_timeout < 0
        ):
            raise ValueError(
                "rate_limit_timeout must be a finite number >= 0"
            )
        self.retry_policy = retry_policy
        self.circuit_breaker = circuit_breaker
        self.rate_limiter = rate_limiter
        self.rate_limit_tokens = float(rate_limit_tokens)
        self.rate_limit_timeout = rate_limit_timeout

    def _preflight(self) -> None:
        if self.circuit_breaker is not None:
            self.circuit_breaker.check_available()

    def snapshot(self) -> ProtectedCallSnapshot:
        """返回熔断与限流组件的当前快照。"""

        return ProtectedCallSnapshot(
            circuit=(
                self.circuit_breaker.snapshot()
                if self.circuit_breaker is not None
                else None
            ),
            rate_limit=(
                self.rate_limiter.snapshot()
                if self.rate_limiter is not None
                else None
            ),
        )

    def _acquire_sync(self, sleep: Callable[[float], None]) -> None:
        if self.rate_limiter is not None:
            self.rate_limiter.acquire_sync(
                self.rate_limit_tokens,
                timeout=self.rate_limit_timeout,
                sleep=sleep,
            )

    async def _acquire_async(
        self,
        sleep: Callable[[float], Awaitable[None]],
    ) -> None:
        if self.rate_limiter is not None:
            await self.rate_limiter.acquire_async(
                self.rate_limit_tokens,
                timeout=self.rate_limit_timeout,
                sleep=sleep,
            )

    def call(
        self,
        operation: Callable[[], T],
        *,
        on_retry: RetryCallback | None = None,
        sleep: Callable[[float], None] = time.sleep,
        retry_policy: RetryPolicy | None = None,
    ) -> T:
        """同步执行受保护调用。"""

        policy = retry_policy or self.retry_policy
        attempt = 0
        while True:
            attempt += 1
            self._preflight()
            self._acquire_sync(sleep)
            try:
                if self.circuit_breaker is not None:
                    return self.circuit_breaker.call(operation)
                return operation()
            except CircuitOpenError:
                raise
            except Exception as exc:
                if not policy.should_retry(exc, attempt):
                    raise
                delay = policy.delay(attempt)
                if on_retry is not None:
                    on_retry(exc, attempt, delay)
                sleep(delay)

    async def call_async(
        self,
        operation: Callable[[], Awaitable[T]],
        *,
        on_retry: RetryCallback | None = None,
        sleep: Callable[[float], Awaitable[None]] = asyncio.sleep,
        retry_policy: RetryPolicy | None = None,
    ) -> T:
        """异步执行受保护调用；取消信号会直接传播。"""

        policy = retry_policy or self.retry_policy
        attempt = 0
        while True:
            attempt += 1
            self._preflight()
            await self._acquire_async(sleep)
            try:
                if self.circuit_breaker is not None:
                    return await self.circuit_breaker.call_async(operation)
                return await operation()
            except CircuitOpenError:
                raise
            except Exception as exc:
                if not policy.should_retry(exc, attempt):
                    raise
                delay = policy.delay(attempt)
                if on_retry is not None:
                    on_retry(exc, attempt, delay)
                await sleep(delay)


__all__ = ["ProtectedCaller", "ProtectedCallSnapshot"]
