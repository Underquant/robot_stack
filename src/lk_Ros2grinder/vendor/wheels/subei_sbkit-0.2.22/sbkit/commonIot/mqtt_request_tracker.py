"""MQTT 请求/响应关联跟踪器。

用于需要主动发出 RRPC 请求并等待对应响应的场景。跟踪器只管理 ``msg_id``
与等待状态，不直接执行网络 I/O；发布和收到回调由调用方接入。
"""

from __future__ import annotations

import threading
import time
import math
from collections import OrderedDict
from collections.abc import Mapping
from dataclasses import dataclass, field
from typing import Any

from .mqtt_protocol_types import MqttMessageIdGenerator

DEFAULT_REQUEST_TIMEOUT = 30.0
DEFAULT_MAX_PENDING = 1000


class RrpcTimeoutError(TimeoutError):
    """等待 RRPC 响应超时。"""

    def __init__(self, msg_id: str, timeout: float) -> None:
        self.msg_id = msg_id
        self.timeout = float(timeout)
        super().__init__(f"RRPC response timeout for {msg_id} after {timeout:.3g}s")


class RrpcRequestCancelled(RuntimeError):
    """等待中的 RRPC 请求被取消。"""


class RrpcTrackerFull(RuntimeError):
    """在途请求数量达到上限。"""


@dataclass
class _Pending:
    event: threading.Event = field(default_factory=threading.Event)
    created_at: float = field(default_factory=time.monotonic)
    response: dict[str, Any] | None = None
    error: BaseException | None = None
    metadata: Any = None


def _pending_count_locked(pending: OrderedDict[str, _Pending]) -> int:
    return sum(not item.event.is_set() for item in pending.values())


@dataclass(frozen=True)
class RrpcPendingSnapshot:
    """单个在途请求的诊断快照。"""

    msg_id: str
    age_seconds: float
    metadata: Any = None


class RrpcRequestTracker:
    """线程安全的在途 RRPC 请求表。"""

    def __init__(
        self,
        *,
        max_pending: int = DEFAULT_MAX_PENDING,
        pending_ttl: float = 300.0,
        id_generator: MqttMessageIdGenerator | None = None,
        clock: Any = time.monotonic,
    ) -> None:
        if isinstance(max_pending, bool) or not isinstance(max_pending, int) or max_pending < 1:
            raise ValueError("max_pending must be an integer >= 1")
        if not math.isfinite(float(pending_ttl)) or pending_ttl <= 0:
            raise ValueError("pending_ttl must be > 0")
        self.max_pending = max_pending
        self.pending_ttl = float(pending_ttl)
        self._clock = clock
        self._ids = id_generator or MqttMessageIdGenerator()
        self._lock = threading.Lock()
        self._condition = threading.Condition(self._lock)
        self._pending: OrderedDict[str, _Pending] = OrderedDict()
        self._resolved = 0
        self._timed_out = 0
        self._cancelled = 0

    def _purge_locked(self, now: float) -> None:
        expired = []
        for msg_id, pending in self._pending.items():
            if now - pending.created_at < self.pending_ttl:
                break
            expired.append((msg_id, pending))
        for msg_id, pending in expired:
            del self._pending[msg_id]
            pending.error = RrpcTimeoutError(msg_id, self.pending_ttl)
            pending.event.set()
        self._timed_out += len(expired)
        if expired:
            self._condition.notify_all()

    def create(self, metadata: Any = None) -> str:
        """创建并登记一个新请求，返回生成的 ``msg_id``。"""

        with self._condition:
            self._purge_locked(self._clock())
            if _pending_count_locked(self._pending) >= self.max_pending:
                raise RrpcTrackerFull(
                    f"pending RRPC request limit reached: {self.max_pending}"
                )
            msg_id = self._ids.next_id()
            while msg_id in self._pending:
                msg_id = self._ids.next_id()
            self._pending[msg_id] = _Pending(
                created_at=self._clock(),
                metadata=metadata,
            )
            return msg_id

    def track(self, msg_id: str, metadata: Any = None) -> None:
        """登记外部生成的 ``msg_id``。"""

        key = str(msg_id or "")
        if not key:
            raise ValueError("msg_id must not be empty")
        with self._condition:
            self._purge_locked(self._clock())
            if key in self._pending:
                raise ValueError(f"msg_id is already pending: {key}")
            if _pending_count_locked(self._pending) >= self.max_pending:
                raise RrpcTrackerFull(
                    f"pending RRPC request limit reached: {self.max_pending}"
                )
            self._pending[key] = _Pending(
                created_at=self._clock(),
                metadata=metadata,
            )

    def resolve(self, msg_id: str, payload: Mapping[str, Any]) -> bool:
        """完成一个在途请求；未知、超时或重复响应返回 ``False``。"""

        with self._condition:
            self._purge_locked(self._clock())
            pending = self._pending.get(msg_id)
            if pending is None or pending.event.is_set():
                return False
            pending.response = dict(payload)
            pending.event.set()
            self._resolved += 1
            self._condition.notify_all()
            return True

    def fail(self, msg_id: str, error: BaseException) -> bool:
        """以指定异常结束一个在途请求。"""

        if not isinstance(error, BaseException):
            raise TypeError("error must be an exception")
        with self._condition:
            pending = self._pending.get(msg_id)
            if pending is None or pending.event.is_set():
                return False
            pending.error = error
            pending.event.set()
            self._condition.notify_all()
            return True

    def cancel(self, msg_id: str) -> bool:
        """取消在途请求，等待方收到 ``RrpcRequestCancelled``。"""

        with self._condition:
            pending = self._pending.get(msg_id)
            if pending is None or pending.event.is_set():
                return False
            pending.error = RrpcRequestCancelled(f"RRPC request cancelled: {msg_id}")
            pending.event.set()
            self._cancelled += 1
            self._condition.notify_all()
            return True

    def wait(self, msg_id: str, timeout: float = DEFAULT_REQUEST_TIMEOUT) -> dict[str, Any]:
        """等待响应并返回 payload 副本。"""

        if not math.isfinite(float(timeout)) or timeout <= 0:
            raise ValueError("timeout must be > 0")
        with self._condition:
            now = self._clock()
            pending = self._pending.get(msg_id)
            if pending is None:
                raise KeyError(f"unknown or completed RRPC request: {msg_id}")
            ttl_remaining = self.pending_ttl - (now - pending.created_at)
            if ttl_remaining <= 0:
                self._pending.pop(msg_id, None)
                self._timed_out += 1
                raise RrpcTimeoutError(msg_id, timeout)
            deadline = now + min(float(timeout), ttl_remaining)
            while not pending.event.is_set():
                remaining = deadline - self._clock()
                if remaining <= 0:
                    self._pending.pop(msg_id, None)
                    self._timed_out += 1
                    raise RrpcTimeoutError(msg_id, timeout)
                self._condition.wait(remaining)
            self._pending.pop(msg_id, None)
            if pending.error is not None:
                raise pending.error
            return dict(pending.response or {})

    def pending(self) -> tuple[RrpcPendingSnapshot, ...]:
        """返回当前在途请求快照。"""

        with self._condition:
            now = self._clock()
            self._purge_locked(now)
            return tuple(
                RrpcPendingSnapshot(
                    msg_id=msg_id,
                    age_seconds=max(0.0, now - pending.created_at),
                    metadata=pending.metadata,
                )
                for msg_id, pending in self._pending.items()
                if not pending.event.is_set()
            )

    def stats(self) -> dict[str, int]:
        with self._lock:
            return {
                "pending": _pending_count_locked(self._pending),
                "resolved": self._resolved,
                "timed_out": self._timed_out,
                "cancelled": self._cancelled,
            }


__all__ = [
    "DEFAULT_MAX_PENDING",
    "DEFAULT_REQUEST_TIMEOUT",
    "RrpcPendingSnapshot",
    "RrpcRequestCancelled",
    "RrpcRequestTracker",
    "RrpcTimeoutError",
    "RrpcTrackerFull",
]
