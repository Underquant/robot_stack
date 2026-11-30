"""通用同步 / 异步重试策略。

``ExponentialBackoff`` 负责有状态轮询节拍；本模块在它之上提供一次调用内
有界的重试。每次调用按尝试序号计算延迟，不在策略对象中保存跨调用状态，
因此一个 ``RetryPolicy`` 可以被多个协程或线程共享。
"""

from __future__ import annotations

import asyncio
import math
import random
import time
from collections.abc import Awaitable, Callable
from dataclasses import dataclass
from typing import TypeVar

T = TypeVar("T")
SleepFn = Callable[[float], None]
AsyncSleepFn = Callable[[float], Awaitable[None]]
RetryCallback = Callable[[Exception, int, float], None]


@dataclass(frozen=True)
class RetryPolicy:
    """有界指数重试配置。

    ``max_attempts`` 包含首次调用；``retry_on`` 限定可重试异常；
    ``jitter_ratio`` 为延迟的随机波动比例（0.2 表示 ±20%），默认关闭以便测试
    和现场日志可复现。
    """

    max_attempts: int = 3
    initial_seconds: float = 0.5
    maximum_seconds: float = 30.0
    factor: float = 2.0
    jitter_ratio: float = 0.0
    retry_on: tuple[type[Exception], ...] = (Exception,)

    def __post_init__(self) -> None:
        if (
            isinstance(self.max_attempts, bool)
            or not isinstance(self.max_attempts, int)
            or self.max_attempts < 1
        ):
            raise ValueError("max_attempts must be >= 1")
        if not all(
            math.isfinite(float(value))
            for value in (
                self.initial_seconds,
                self.maximum_seconds,
                self.factor,
                self.jitter_ratio,
            )
        ):
            raise ValueError("retry timing values must be finite")
        if self.initial_seconds <= 0:
            raise ValueError("initial_seconds must be > 0")
        if self.maximum_seconds < self.initial_seconds:
            raise ValueError("maximum_seconds must be >= initial_seconds")
        if self.factor <= 1:
            raise ValueError("factor must be > 1")
        if not 0 <= self.jitter_ratio <= 1:
            raise ValueError("jitter_ratio must be between 0 and 1")
        if not self.retry_on or not all(
            isinstance(exc_type, type) and issubclass(exc_type, Exception)
            for exc_type in self.retry_on
        ):
            raise ValueError("retry_on must contain Exception subclasses")

    def should_retry(self, exc: Exception, attempt: int) -> bool:
        """第 ``attempt`` 次失败后是否还能继续。"""

        return attempt < self.max_attempts and isinstance(exc, self.retry_on)

    def delay(self, failed_attempt: int) -> float:
        """返回第 ``failed_attempt`` 次失败后的等待秒数。"""

        exponent = max(0, int(failed_attempt) - 1)
        delay = min(
            self.initial_seconds * (self.factor ** exponent),
            self.maximum_seconds,
        )
        if self.jitter_ratio:
            delay *= 1.0 + random.uniform(-self.jitter_ratio, self.jitter_ratio)
        return min(max(0.0, delay), self.maximum_seconds)


def retry_sync(
    operation: Callable[[], T],
    *,
    policy: RetryPolicy = RetryPolicy(),
    on_retry: RetryCallback | None = None,
    sleep: SleepFn = time.sleep,
) -> T:
    """同步执行 ``operation``，按策略重试并在最终失败时抛原始异常。"""

    attempt = 0
    while True:
        attempt += 1
        try:
            return operation()
        except Exception as exc:
            if not policy.should_retry(exc, attempt):
                raise
            delay = policy.delay(attempt)
            if on_retry is not None:
                on_retry(exc, attempt, delay)
            sleep(delay)


async def retry_async(
    operation: Callable[[], Awaitable[T]],
    *,
    policy: RetryPolicy = RetryPolicy(),
    on_retry: RetryCallback | None = None,
    sleep: AsyncSleepFn = asyncio.sleep,
) -> T:
    """异步执行 ``operation``；取消信号不会被 ``except Exception`` 吞掉。"""

    attempt = 0
    while True:
        attempt += 1
        try:
            return await operation()
        except Exception as exc:
            if not policy.should_retry(exc, attempt):
                raise
            delay = policy.delay(attempt)
            if on_retry is not None:
                on_retry(exc, attempt, delay)
            await sleep(delay)


__all__ = ["RetryPolicy", "retry_async", "retry_sync"]
