"""Generic best-effort and at-least-once report delivery."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from enum import Enum
from typing import Any

from ..common.runtime.durable_json_queue import DurableJsonQueue


class ReportPolicy(str, Enum):
    BEST_EFFORT = "best_effort"
    AT_LEAST_ONCE = "at_least_once"


class ReportSubmission(str, Enum):
    DELIVERED = "delivered"
    QUEUED = "queued"
    DEFERRED = "deferred"
    REJECTED = "rejected"


@dataclass(frozen=True)
class ReportDelivery:
    accepted: bool
    detail: str = ""


class ReportQueue:
    """Combines durable idempotent queueing with an injected sender.

    The sender must be safe to retry. A successful durable send removes the
    queue head only if the same idempotency key is still present.
    """

    def __init__(
        self,
        queue: DurableJsonQueue,
        send: Callable[[dict[str, Any]], bool | ReportDelivery],
    ) -> None:
        if not isinstance(queue, DurableJsonQueue):
            raise ValueError("queue must be a DurableJsonQueue")
        if not callable(send):
            raise ValueError("send must be callable")
        self.queue = queue
        self.send = send

    def submit(
        self,
        payload: dict[str, Any],
        *,
        idempotency_key: str = "",
        policy: ReportPolicy = ReportPolicy.BEST_EFFORT,
    ) -> ReportSubmission:
        if not isinstance(payload, dict):
            raise ValueError("payload must be a dict")
        if not isinstance(policy, ReportPolicy):
            raise ValueError("policy must be a ReportPolicy")
        if policy == ReportPolicy.BEST_EFFORT:
            delivery = self._deliver(payload)
            return (
                ReportSubmission.DELIVERED
                if delivery.accepted
                else ReportSubmission.REJECTED
            )
        accepted = self.queue.enqueue(idempotency_key, payload)
        if not accepted:
            return ReportSubmission.REJECTED
        return (
            ReportSubmission.DELIVERED
            if self.flush(max_items=1) > 0
            else ReportSubmission.QUEUED
        )

    def flush(self, *, max_items: int | None = None) -> int:
        if max_items is not None and max_items < 0:
            raise ValueError("max_items must be >= 0")
        sent = 0
        while max_items is None or sent < max_items:
            item = self.queue.peek()
            if item is None:
                break
            payload = item.get("payload")
            if not isinstance(payload, dict):
                self.queue.pop_if_head(str(item.get("idem") or ""))
                continue
            delivery = self._deliver(payload)
            if not delivery.accepted:
                break
            if not self.queue.pop_if_head(str(item.get("idem") or "")):
                break
            sent += 1
        return sent

    def pending_count(self) -> int:
        return self.queue.count()

    def _deliver(self, payload: dict[str, Any]) -> ReportDelivery:
        try:
            result = self.send(payload)
        except Exception as exc:
            return ReportDelivery(False, str(exc))
        if isinstance(result, ReportDelivery):
            return result
        return ReportDelivery(bool(result))


__all__ = [
    "ReportDelivery",
    "ReportPolicy",
    "ReportQueue",
    "ReportSubmission",
]
