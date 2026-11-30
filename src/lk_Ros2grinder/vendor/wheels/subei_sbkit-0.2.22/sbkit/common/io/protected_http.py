"""带限流、熔断和重试保护的同步 HTTP 客户端。"""

from __future__ import annotations

import math
import time
from collections.abc import Callable, Mapping
from typing import Any

from . import http_client
from ..resilience.protected_call import ProtectedCallSnapshot, ProtectedCaller
from ..resilience.retry import RetryCallback, RetryPolicy
from .upload import is_retryable_http_status

_NO_RETRY_POLICY = RetryPolicy(max_attempts=1)


def is_idempotent_http_method(method: str) -> bool:
    """Return whether an HTTP method may be retried without duplicating intent."""

    return str(method).strip().upper() in {
        "GET",
        "HEAD",
        "OPTIONS",
        "TRACE",
        "PUT",
        "DELETE",
    }


class RetryableHttpStatus(RuntimeError):
    """将可重试的 HTTP 状态转换为内部异常，交给重试策略处理。"""

    def __init__(self, status: int, body: Any = None) -> None:
        self.status = int(status)
        self.body = body
        super().__init__(f"retryable HTTP status {self.status}")


class ProtectedHttpClient:
    """包装标准库 HTTP 传输，并保持 ``(status, body)`` 返回格式。

    默认只对幂等方法重试连接异常、429 和 5xx；POST/PATCH/multipart 只有在
    ``retry_non_idempotent=True`` 时才重试，避免重复写入。永久 4xx 立即返回。
    达到尝试上限后返回最后一次 HTTP 响应，网络异常则继续上抛。可通过
    ``caller`` 注入自定义熔断器、令牌桶和重试策略。
    """

    def __init__(
        self,
        *,
        caller: ProtectedCaller | None = None,
        connect_timeout: float = http_client.DEFAULT_CONNECT_TIMEOUT,
        read_timeout: float = http_client.DEFAULT_READ_TIMEOUT,
        require_https: bool = True,
        retry_non_idempotent: bool = False,
    ) -> None:
        if not math.isfinite(float(connect_timeout)) or connect_timeout <= 0:
            raise ValueError("connect_timeout must be a finite number > 0")
        if not math.isfinite(float(read_timeout)) or read_timeout <= 0:
            raise ValueError("read_timeout must be a finite number > 0")

        self.caller = caller or ProtectedCaller(
            retry_policy=RetryPolicy(
                max_attempts=3,
                initial_seconds=0.5,
                maximum_seconds=10.0,
                retry_on=(OSError, RetryableHttpStatus),
            )
        )
        self.connect_timeout = float(connect_timeout)
        self.read_timeout = float(read_timeout)
        self.require_https = bool(require_https)
        self.retry_non_idempotent = bool(retry_non_idempotent)

    def _execute(
        self,
        operation: Callable[[], tuple[int, Any]],
        *,
        on_retry: RetryCallback | None,
        sleep: Callable[[float], None],
        retry_policy: RetryPolicy | None = None,
    ) -> tuple[int, Any]:
        def checked() -> tuple[int, Any]:
            status, body = operation()
            if is_retryable_http_status(status):
                raise RetryableHttpStatus(status, body)
            return status, body

        try:
            return self.caller.call(
                checked,
                on_retry=on_retry,
                sleep=sleep,
                retry_policy=retry_policy,
            )
        except RetryableHttpStatus as exc:
            return exc.status, exc.body

    def request_json(
        self,
        method: str,
        url: str,
        body: bytes = b"",
        headers: Mapping[str, str] | None = None,
        *,
        connect_timeout: float | None = None,
        read_timeout: float | None = None,
        on_retry: RetryCallback | None = None,
        sleep: Callable[[float], None] = time.sleep,
    ) -> tuple[int, Any]:
        """发送受保护的原始 HTTP 请求。"""

        policy = (
            None
            if self.retry_non_idempotent or is_idempotent_http_method(method)
            else _NO_RETRY_POLICY
        )
        return self._execute(
            lambda: http_client.request_json(
                method,
                url,
                body,
                headers,
                connect_timeout=(
                    self.connect_timeout
                    if connect_timeout is None
                    else connect_timeout
                ),
                read_timeout=(
                    self.read_timeout
                    if read_timeout is None
                    else read_timeout
                ),
                require_https=self.require_https,
            ),
            on_retry=on_retry,
            sleep=sleep,
            retry_policy=policy,
        )

    def post_json(
        self,
        url: str,
        payload: Mapping[str, Any],
        headers: Mapping[str, str] | None = None,
        *,
        connect_timeout: float | None = None,
        read_timeout: float | None = None,
        on_retry: RetryCallback | None = None,
        sleep: Callable[[float], None] = time.sleep,
    ) -> tuple[int, Any]:
        """发送受保护的 JSON POST 请求。"""

        policy = None if self.retry_non_idempotent else _NO_RETRY_POLICY
        return self._execute(
            lambda: http_client.post_json(
                url,
                payload,
                headers,
                connect_timeout=(
                    self.connect_timeout
                    if connect_timeout is None
                    else connect_timeout
                ),
                read_timeout=(
                    self.read_timeout
                    if read_timeout is None
                    else read_timeout
                ),
                require_https=self.require_https,
            ),
            on_retry=on_retry,
            sleep=sleep,
            retry_policy=policy,
        )

    def put_bytes(
        self,
        url: str,
        content: bytes,
        headers: Mapping[str, str] | None = None,
        *,
        content_type: str = "application/octet-stream",
        connect_timeout: float | None = None,
        read_timeout: float | None = None,
        on_retry: RetryCallback | None = None,
        sleep: Callable[[float], None] = time.sleep,
    ) -> tuple[int, Any]:
        """发送受保护的字节流 PUT 请求。"""

        return self._execute(
            lambda: http_client.put_bytes(
                url,
                content,
                headers,
                content_type=content_type,
                connect_timeout=(
                    self.connect_timeout
                    if connect_timeout is None
                    else connect_timeout
                ),
                read_timeout=(
                    self.read_timeout
                    if read_timeout is None
                    else read_timeout
                ),
                require_https=self.require_https,
            ),
            on_retry=on_retry,
            sleep=sleep,
        )

    def post_multipart(
        self,
        url: str,
        fields: Mapping[str, Any],
        file_field: str,
        filename: str,
        content: bytes,
        headers: Mapping[str, str] | None = None,
        *,
        content_type: str = "application/octet-stream",
        connect_timeout: float | None = None,
        read_timeout: float | None = None,
        on_retry: RetryCallback | None = None,
        sleep: Callable[[float], None] = time.sleep,
    ) -> tuple[int, Any]:
        """发送受保护的单文件 multipart POST 请求。"""

        policy = None if self.retry_non_idempotent else _NO_RETRY_POLICY
        return self._execute(
            lambda: http_client.post_multipart(
                url,
                fields,
                file_field,
                filename,
                content,
                headers,
                content_type=content_type,
                connect_timeout=(
                    self.connect_timeout
                    if connect_timeout is None
                    else connect_timeout
                ),
                read_timeout=(
                    self.read_timeout
                    if read_timeout is None
                    else read_timeout
                ),
                require_https=self.require_https,
            ),
            on_retry=on_retry,
            sleep=sleep,
            retry_policy=policy,
        )

    def snapshot(self) -> ProtectedCallSnapshot:
        """返回底层熔断与限流指标。"""

        return self.caller.snapshot()


__all__ = [
    "ProtectedHttpClient",
    "RetryableHttpStatus",
    "is_idempotent_http_method",
]
