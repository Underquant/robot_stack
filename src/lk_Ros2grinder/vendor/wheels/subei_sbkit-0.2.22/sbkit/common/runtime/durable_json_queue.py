"""持久化 JSON FIFO 队列

源：`Ros2/robot-controller/app/utils/durable_json_queue.py`。上提时把
`app.utils.json_io.read_json` 与 `sbCommon.atomic_write_json` 改为库内
`..io.json_io` 的相对导入，行为不变。

用于「逐条入队、单条在途、成功或明确放弃后才出队」的轻量本地上报队列。
队列按进程内锁串行访问，并通过原子替换落盘；跨进程并发写入不在本类的职责范围内。

与 `sbkit.cloud.outbox` 的区别：outbox 是**模块级单例**（全局一条补发队列），
本类可实例化出多条互不干扰的队列（不同 path / name / 容量 / TTL）。
"""

from __future__ import annotations

import math
import threading
import time
from collections.abc import Callable
from typing import Any

from ..io.json_io import atomic_write_json, read_json

LogFn = Callable[[str, str], None]


class DurableJsonQueue:
    """带幂等键、TTL 和容量上限的持久 JSON 队列"""

    def __init__(
        self,
        path: str,
        *,
        name: str,
        max_items: int,
        ttl_seconds: float,
        log_fn: LogFn | None = None,
        clock: Callable[[], float] = time.time,
    ) -> None:
        if (
            isinstance(max_items, bool)
            or not isinstance(max_items, int)
            or max_items <= 0
        ):
            raise ValueError("max_items must be > 0")
        try:
            ttl = float(ttl_seconds)
        except (TypeError, ValueError, OverflowError):
            raise ValueError(
                "ttl_seconds must be a finite number >= 0"
            ) from None
        if not math.isfinite(ttl) or ttl < 0:
            raise ValueError("ttl_seconds must be a finite number >= 0")

        self.path = path
        self.name = name
        self.max_items = int(max_items)
        self.ttl_seconds = ttl
        self._log = log_fn or (lambda _level, _message: None)
        self._clock = clock
        self._lock = threading.RLock()
        self._items: list[dict[str, Any]] = []
        self._loaded = False

    def _emit(self, level: str, message: str) -> None:
        try:
            self._log(level, message)
        except Exception:
            # 日志失败不能影响队列主流程
            pass

    def _load_locked(self) -> None:
        if self._loaded:
            return
        self._loaded = True
        data = read_json(self.path, None)
        if not isinstance(data, list):
            return
        self._items.extend(
            dict(item)
            for item in data
            if isinstance(item, dict) and isinstance(item.get("payload"), dict)
        )
        if self._items:
            self._emit("QUEUE", f"{self.name}队列已恢复: {len(self._items)} 条待上报")

    def _save_locked(self) -> None:
        try:
            atomic_write_json(self.path, self._items, indent=2)
        except OSError as exc:
            self._emit("WARN", f"{self.name}队列落盘失败: {exc}")

    def _purge_expired_locked(self) -> int:
        if not self._items or self.ttl_seconds <= 0:
            return 0
        deadline = self._clock() - self.ttl_seconds
        kept = []
        for item in self._items:
            try:
                queued_at = float(item.get("queued_at") or 0)
            except (TypeError, ValueError, OverflowError):
                queued_at = 0.0
            if queued_at >= deadline:
                kept.append(item)
        dropped = len(self._items) - len(kept)
        if dropped:
            self._items[:] = kept
            self._save_locked()
            ttl_hours = self.ttl_seconds / 3600
            self._emit(
                "WARN",
                f"{self.name}队列丢弃超期(>{ttl_hours:g}h)条目 {dropped} 条",
            )
        return dropped

    def enqueue(self, idem: str, payload: dict[str, Any]) -> bool:
        """入队；空幂等键不去重，重复键返回 `False`"""

        if not isinstance(payload, dict):
            return False
        key = str(idem or "")
        with self._lock:
            self._load_locked()
            self._purge_expired_locked()
            if key and any(item.get("idem") == key for item in self._items):
                return False
            if len(self._items) >= self.max_items:
                oldest = self._items.pop(0)
                self._emit(
                    "WARN",
                    f"{self.name}队列已满({self.max_items})，"
                    f"丢弃最旧条目 {oldest.get('idem')}",
                )
            self._items.append(
                {
                    "idem": key,
                    "payload": payload,
                    "queued_at": self._clock(),
                }
            )
            self._save_locked()
        return True

    def peek(self) -> dict[str, Any] | None:
        """返回队首副本；调用方完成发送后再按幂等键确认出队"""

        with self._lock:
            self._load_locked()
            self._purge_expired_locked()
            if not self._items:
                return None
            return dict(self._items[0])

    def pop_if_head(self, idem: str) -> bool:
        """队首幂等键匹配时出队，避免并发或重入误删新队首"""

        key = str(idem or "")
        with self._lock:
            self._load_locked()
            if not self._items or self._items[0].get("idem") != key:
                return False
            self._items.pop(0)
            self._save_locked()
            return True

    def count(self) -> int:
        """当前有效待上报条数（包含尚未触发的过期清理）"""

        with self._lock:
            self._load_locked()
            self._purge_expired_locked()
            return len(self._items)


__all__ = ["DurableJsonQueue", "LogFn"]
