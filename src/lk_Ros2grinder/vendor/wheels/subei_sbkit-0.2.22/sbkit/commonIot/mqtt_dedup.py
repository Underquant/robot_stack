"""MQTT 下行请求去重。

QoS 1 是 at-least-once，同一条请求可能重复投递。按 ``msg_id`` 缓存首次处理
结果；重复消息直接复用结果，不重复执行副作用。默认保留 1 小时、最多 1000 条。
"""

from __future__ import annotations

import threading
import time
from collections import OrderedDict
from collections.abc import Callable
from typing import Any

DEDUP_TTL_SEC = 3600.0
DEDUP_MAX_ENTRIES = 1000


class RequestDedup:
    """线程安全的 bounded TTL 请求结果表。"""

    def __init__(
        self,
        ttl_sec: float = DEDUP_TTL_SEC,
        max_entries: int = DEDUP_MAX_ENTRIES,
        *,
        clock: Callable[[], float] = time.time,
    ) -> None:
        if ttl_sec <= 0:
            raise ValueError("ttl_sec must be > 0")
        if isinstance(max_entries, bool) or not isinstance(max_entries, int) or max_entries < 1:
            raise ValueError("max_entries must be an integer >= 1")
        self._ttl = float(ttl_sec)
        self._max = max_entries
        self._clock = clock
        self._lock = threading.Lock()
        self._entries: OrderedDict[str, tuple[float, Any]] = OrderedDict()

    def lookup(self, msg_id: str) -> Any | None:
        """返回未过期的首次处理结果；未命中返回 ``None``。"""

        now = self._clock()
        with self._lock:
            self._purge(now)
            entry = self._entries.get(msg_id)
            if entry is None:
                return None
            return entry[1]

    def remember(self, msg_id: str, result: Any) -> None:
        """记录首次结果；同一 msg_id 已存在时保持首次结果不变。"""

        key = str(msg_id or "")
        if not key:
            raise ValueError("msg_id must not be empty")
        now = self._clock()
        with self._lock:
            if key not in self._entries:
                self._entries[key] = (now + self._ttl, result)
            self._purge(now)
            while len(self._entries) > self._max:
                self._entries.popitem(last=False)

    def clear(self) -> None:
        """清空去重表。"""

        with self._lock:
            self._entries.clear()

    def __len__(self) -> int:
        with self._lock:
            self._purge(self._clock())
            return len(self._entries)

    def _purge(self, now: float) -> None:
        while self._entries:
            msg_id, (expire_at, _result) = next(iter(self._entries.items()))
            if expire_at > now:
                break
            del self._entries[msg_id]


__all__ = [
    "DEDUP_MAX_ENTRIES",
    "DEDUP_TTL_SEC",
    "RequestDedup",
]
