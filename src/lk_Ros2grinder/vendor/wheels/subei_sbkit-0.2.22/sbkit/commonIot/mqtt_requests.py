"""RRPC 请求的解析、去重、handler 执行与响应缓存。"""

from __future__ import annotations

import inspect
from collections.abc import Awaitable, Callable, Mapping
from dataclasses import dataclass
from typing import Any

from .mqtt_dedup import RequestDedup
from .mqtt_protocol_codec import parse_rrpc_request
from .mqtt_protocol_types import RrpcMessage, RrpcTopics


@dataclass(frozen=True)
class RrpcProcessedRequest:
    """一次请求处理结果及是否命中重复投递。"""

    request: RrpcMessage
    response: dict[str, Any]
    duplicate: bool


class RrpcRequestProcessor:
    """复用 MQTT RRPC 请求的标准生命周期。

    handler 只处理已解析请求；处理器负责首次缓存、重复消息复用和响应复制。
    业务异常会原样上抛且不会写入去重缓存。
    """

    def __init__(self, dedup: RequestDedup) -> None:
        self.dedup = dedup

    @staticmethod
    def _response_dict(value: Any) -> dict[str, Any]:
        if not isinstance(value, Mapping):
            raise TypeError("RRPC handler must return a mapping")
        return dict(value)

    def process(
        self,
        topic: str,
        raw: str | bytes | bytearray | Mapping[str, Any],
        topics: RrpcTopics,
        handler: Callable[[RrpcMessage], Mapping[str, Any]],
        *,
        require_type: bool = True,
        max_bytes: int = 1024 * 1024,
    ) -> RrpcProcessedRequest:
        """同步处理一条 RRPC 请求。"""

        request = parse_rrpc_request(
            topic,
            raw,
            topics,
            require_type=require_type,
            max_bytes=max_bytes,
        )
        cached = self.dedup.lookup(request.msg_id)
        if cached is not None:
            return RrpcProcessedRequest(
                request=request,
                response=self._response_dict(cached),
                duplicate=True,
            )
        result = handler(request)
        if inspect.isawaitable(result):
            close = getattr(result, "close", None)
            if callable(close):
                close()
            raise TypeError("async RRPC handler requires process_async()")
        response = self._response_dict(result)
        self.dedup.remember(request.msg_id, dict(response))
        return RrpcProcessedRequest(
            request=request,
            response=response,
            duplicate=False,
        )

    async def process_async(
        self,
        topic: str,
        raw: str | bytes | bytearray | Mapping[str, Any],
        topics: RrpcTopics,
        handler: Callable[
            [RrpcMessage],
            Mapping[str, Any] | Awaitable[Mapping[str, Any]],
        ],
        *,
        require_type: bool = True,
        max_bytes: int = 1024 * 1024,
    ) -> RrpcProcessedRequest:
        """异步处理一条 RRPC 请求；handler 可为同步或协程。"""

        request = parse_rrpc_request(
            topic,
            raw,
            topics,
            require_type=require_type,
            max_bytes=max_bytes,
        )
        cached = self.dedup.lookup(request.msg_id)
        if cached is not None:
            return RrpcProcessedRequest(
                request=request,
                response=self._response_dict(cached),
                duplicate=True,
            )
        result = handler(request)
        if inspect.isawaitable(result):
            result = await result
        response = self._response_dict(result)
        self.dedup.remember(request.msg_id, dict(response))
        return RrpcProcessedRequest(
            request=request,
            response=response,
            duplicate=False,
        )


__all__ = ["RrpcProcessedRequest", "RrpcRequestProcessor"]
