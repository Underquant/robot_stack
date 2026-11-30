"""轻量后台轮询 worker

源：`Ros2/robot-controller/app/utils/async_worker.py`。上提时仅把
`from app.utils.backoff import ExponentialBackoff` 改为库内相对导入。

平台上报任务都遵循同一模式：在线程中执行一次同步发送，异常按失败处理，
然后根据结果选择普通轮询间隔或指数退避。本模块只负责这层调度，
具体发送、日志和业务状态仍由调用方提供。
"""

from __future__ import annotations

import asyncio
from collections.abc import Awaitable, Callable

from .backoff import ExponentialBackoff


async def retry_upload_loop(
    *,
    execute: Callable[[], str],
    interval_seconds: float,
    backoff: ExponentialBackoff,
    on_error: Callable[[Exception], None],
    sleep: Callable[[float], Awaitable[None]] = asyncio.sleep,
    max_rounds: int | None = None,
) -> None:
    """执行同步发送函数，并按 `execute` 的返回值调度下一轮

    返回值只区分 `"retry"` 与其他值：`"retry"` 使用退避，其他结果使用普通轮询间隔。
    发送抛出的普通异常等价于 `"retry"`。

    `sleep` 和 `max_rounds` 用于测试；生产调用保持默认值即可。
    """

    if max_rounds is not None and max_rounds < 0:
        raise ValueError("max_rounds must be >= 0")

    rounds = 0
    while max_rounds is None or rounds < max_rounds:
        try:
            result = await asyncio.to_thread(execute)
        except Exception as exc:
            result = "retry"
            on_error(exc)

        await sleep(
            backoff.next_delay(
                retry=result == "retry",
                success_interval=interval_seconds,
            )
        )
        rounds += 1


__all__ = ["retry_upload_loop"]
