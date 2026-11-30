"""指数退避策略

源：`Ros2/robot-controller/app/utils/backoff.py`，零依赖、无工程概念，原样上提。

上报类后台任务共享同一套节拍：失败时从初始退避开始指数增长并封顶，
成功（或本轮无事可做）时恢复普通轮询间隔，同时把下一次失败重新从初始值开始计算。
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field


@dataclass
class ExponentialBackoff:
    """有状态、单线程使用的指数退避器。

    调用方在每轮任务结束后调用 :meth:`next_delay`。该对象不是线程安全的；
    每个轮询循环独占一个实例。
    """

    initial_seconds: float
    maximum_seconds: float
    factor: float = 2.0
    _next_retry_seconds: float = field(init=False, repr=False)

    def __post_init__(self) -> None:
        self.initial_seconds = float(self.initial_seconds)
        self.maximum_seconds = float(self.maximum_seconds)
        self.factor = float(self.factor)
        if not all(
            math.isfinite(value)
            for value in (
                self.initial_seconds,
                self.maximum_seconds,
                self.factor,
            )
        ):
            raise ValueError("backoff timing values must be finite")
        if self.initial_seconds <= 0:
            raise ValueError("initial_seconds must be > 0")
        if self.maximum_seconds < self.initial_seconds:
            raise ValueError("maximum_seconds must be >= initial_seconds")
        if self.factor <= 1:
            raise ValueError("factor must be > 1")
        self._next_retry_seconds = self.initial_seconds

    @property
    def next_retry_seconds(self) -> float:
        """下一次失败将使用的等待时间"""

        return self._next_retry_seconds

    def reset(self) -> None:
        """恢复初始状态"""

        self._next_retry_seconds = self.initial_seconds

    def next_delay(self, *, retry: bool, success_interval: float) -> float:
        """返回本轮结束后的等待秒数

        `retry=True` 时返回当前退避值并推进到下一档；否则返回普通轮询间隔并重置退避 ——
        任何非重试结果都会立即恢复初始退避。
        """

        interval = float(success_interval)
        if not math.isfinite(interval):
            raise ValueError("success_interval must be finite")
        interval = max(0.0, interval)
        if not retry:
            self.reset()
            return interval

        delay = self._next_retry_seconds
        self._next_retry_seconds = min(
            self._next_retry_seconds * self.factor,
            self.maximum_seconds,
        )
        return delay


__all__ = ["ExponentialBackoff"]
