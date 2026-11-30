"""Low-overhead SQLite timing and slow-query diagnostics."""

from __future__ import annotations

import sqlite3
import threading
import time
from collections import deque
from typing import Any


class DatabaseMetrics:
    """Thread-safe in-process database operation metrics."""

    def __init__(self, *, slow_threshold_ms: float = 100.0, recent_limit: int = 20):
        if slow_threshold_ms < 0:
            raise ValueError("slow_threshold_ms must be >= 0")
        self.slow_threshold_ms = float(slow_threshold_ms)
        self._lock = threading.Lock()
        self._recent = deque(maxlen=max(1, int(recent_limit)))
        self._count = 0
        self._errors = 0
        self._slow = 0
        self._total_ms = 0.0
        self._max_ms = 0.0
        self._by_operation: dict[str, dict[str, float | int]] = {}

    @staticmethod
    def operation_of(sql: str) -> str:
        token = str(sql or "").strip().split(maxsplit=1)
        return token[0].upper() if token else "UNKNOWN"

    def record(self, sql: str, elapsed_ms: float, *, error: bool = False):
        operation = self.operation_of(sql)
        elapsed_ms = max(0.0, float(elapsed_ms))
        with self._lock:
            self._count += 1
            self._errors += int(error)
            self._total_ms += elapsed_ms
            self._max_ms = max(self._max_ms, elapsed_ms)
            item = self._by_operation.setdefault(
                operation, {"count": 0, "errors": 0, "total_ms": 0.0, "max_ms": 0.0}
            )
            item["count"] += 1
            item["errors"] += int(error)
            item["total_ms"] += elapsed_ms
            item["max_ms"] = max(float(item["max_ms"]), elapsed_ms)
            if elapsed_ms >= self.slow_threshold_ms:
                self._slow += 1
                self._recent.append({
                    "operation": operation,
                    "sql": " ".join(str(sql or "").split())[:500],
                    "elapsed_ms": round(elapsed_ms, 3),
                    "error": bool(error),
                    "at": time.time(),
                })

    def reset(self):
        with self._lock:
            self._recent.clear()
            self._count = 0
            self._errors = 0
            self._slow = 0
            self._total_ms = 0.0
            self._max_ms = 0.0
            self._by_operation.clear()

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            count = self._count
            return {
                "slow_threshold_ms": self.slow_threshold_ms,
                "query_count": count,
                "error_count": self._errors,
                "slow_query_count": self._slow,
                "average_ms": round(self._total_ms / count, 3) if count else 0.0,
                "max_ms": round(self._max_ms, 3),
                "by_operation": {
                    name: {
                        "count": int(values["count"]),
                        "errors": int(values["errors"]),
                        "average_ms": (
                            round(float(values["total_ms"]) / int(values["count"]), 3)
                            if int(values["count"])
                            else 0.0
                        ),
                        "max_ms": round(float(values["max_ms"]), 3),
                    }
                    for name, values in sorted(self._by_operation.items())
                },
                "recent_slow": list(self._recent),
            }


DATABASE_METRICS = DatabaseMetrics()


class TimedCursor(sqlite3.Cursor):
    def execute(self, sql, parameters=()):
        started = time.perf_counter()
        failed = False
        try:
            return super().execute(sql, parameters)
        except BaseException:
            failed = True
            raise
        finally:
            DATABASE_METRICS.record(
                str(sql), (time.perf_counter() - started) * 1000.0, error=failed
            )

    def executemany(self, sql, seq_of_parameters):
        started = time.perf_counter()
        failed = False
        try:
            return super().executemany(sql, seq_of_parameters)
        except BaseException:
            failed = True
            raise
        finally:
            DATABASE_METRICS.record(
                str(sql), (time.perf_counter() - started) * 1000.0, error=failed
            )


class TimedConnection(sqlite3.Connection):
    def cursor(self, factory=None):
        return super().cursor(factory or TimedCursor)


__all__ = [
    "DATABASE_METRICS",
    "DatabaseMetrics",
    "TimedConnection",
    "TimedCursor",
]
