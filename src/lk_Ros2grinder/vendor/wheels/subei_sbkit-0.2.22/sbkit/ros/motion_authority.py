"""Single-writer motion authority for ROS command sources.

Robot controllers commonly expose manual, navigation, and job command paths.
Each path may enforce its own preconditions while still allowing two paths to
own the chassis concurrently.  :class:`MotionAuthority` supplies one small,
transport-neutral authority lease so only one source can publish motion.

The authority deliberately does not pre-empt an active source.  A stop or
emergency path must first release or revoke the lease; priority is diagnostic
and prevents accidental "higher priority wins" behaviour.
"""

from __future__ import annotations

import math
import secrets
import threading
import time
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from typing import Any


SOURCE_MANUAL = "manual"
SOURCE_NAVIGATION = "navigation"
SOURCE_JOB = "job"


def _required_text(name: str, value: Any) -> str:
    text = str(value or "").strip()
    if not text:
        raise ValueError(f"{name} must not be empty")
    return text


@dataclass(frozen=True)
class MotionLease:
    """Opaque proof that one command source currently owns motion."""

    token: str
    source: str
    owner: str
    priority: int
    acquired_at: float
    renewed_at: float
    context: tuple[tuple[str, str], ...] = ()

    def as_dict(self) -> dict[str, Any]:
        return {
            "token": self.token,
            "source": self.source,
            "owner": self.owner,
            "priority": self.priority,
            "acquired_at": self.acquired_at,
            "renewed_at": self.renewed_at,
            "context": dict(self.context),
        }


@dataclass(frozen=True)
class MotionClaim:
    """Result of requesting or renewing motion ownership."""

    granted: bool
    lease: MotionLease | None
    incumbent: MotionLease | None
    reason: str

    def as_dict(self) -> dict[str, Any]:
        return {
            "granted": self.granted,
            "lease": self.lease.as_dict() if self.lease is not None else None,
            "incumbent": (
                self.incumbent.as_dict() if self.incumbent is not None else None
            ),
            "reason": self.reason,
        }


class MotionAuthority:
    """Thread-safe, single-owner, non-pre-empting motion authority."""

    def __init__(self, *, clock: Callable[[], float] = time.monotonic) -> None:
        self._clock = clock
        self._lock = threading.RLock()
        self._current: MotionLease | None = None
        self._last_denied_reason = ""
        self._last_revoke_reason = ""
        self._counts = {
            "granted": 0,
            "renewed": 0,
            "denied": 0,
            "released": 0,
            "revoked": 0,
        }

    @property
    def current(self) -> MotionLease | None:
        with self._lock:
            return self._current

    def _now(self, at: float | None) -> float:
        timestamp = self._clock() if at is None else float(at)
        if not math.isfinite(timestamp) or timestamp < 0:
            raise ValueError("timestamp must be finite and >= 0")
        return timestamp

    @staticmethod
    def _context(
        metadata: Mapping[str, Any] | None,
    ) -> tuple[tuple[str, str], ...]:
        if not metadata:
            return ()
        return tuple(
            sorted(
                (str(key), str(value))
                for key, value in metadata.items()
            )
        )

    def claim(
        self,
        source: str,
        *,
        owner: str,
        priority: int = 0,
        metadata: Mapping[str, Any] | None = None,
        renew_same: bool = True,
        at: float | None = None,
    ) -> MotionClaim:
        """Acquire motion ownership or renew the same source/owner lease.

        A different source is rejected even when it has a higher priority.
        The incumbent must stop and release its lease first. Set
        ``renew_same=False`` for one-shot task starts; this prevents a stale
        Action lease from being mistaken for a new task session.
        """

        source_name = _required_text("source", source)
        owner_name = _required_text("owner", owner)
        timestamp = self._now(at)
        context = self._context(metadata)
        with self._lock:
            current = self._current
            if current is not None and (
                current.source != source_name or current.owner != owner_name
            ):
                reason = (
                    f"motion authority held by {current.source}/{current.owner}"
                )
                self._last_denied_reason = reason
                self._counts["denied"] += 1
                return MotionClaim(
                    granted=False,
                    lease=None,
                    incumbent=current,
                    reason=reason,
                )
            if current is not None and not renew_same:
                reason = (
                    f"motion authority already held by "
                    f"{current.source}/{current.owner}"
                )
                self._last_denied_reason = reason
                self._counts["denied"] += 1
                return MotionClaim(
                    granted=False,
                    lease=None,
                    incumbent=current,
                    reason=reason,
                )

            if (
                current is not None
                and timestamp < current.renewed_at
            ):
                raise ValueError("timestamp moved backwards")

            if current is None:
                acquired_at = timestamp
                token = secrets.token_hex(12)
                self._counts["granted"] += 1
            else:
                acquired_at = current.acquired_at
                token = current.token
                self._counts["renewed"] += 1

            lease = MotionLease(
                token=token,
                source=source_name,
                owner=owner_name,
                priority=int(priority),
                acquired_at=acquired_at,
                renewed_at=timestamp,
                context=context,
            )
            self._current = lease
            return MotionClaim(
                granted=True,
                lease=lease,
                incumbent=None,
                reason="granted" if current is None else "renewed",
            )

    def owns(self, lease: MotionLease | str | None) -> bool:
        token = lease.token if isinstance(lease, MotionLease) else str(lease or "")
        if not token:
            return False
        with self._lock:
            return self._current is not None and self._current.token == token

    def release(self, lease: MotionLease | str | None) -> bool:
        """Release only when the supplied lease is still the current owner."""

        token = lease.token if isinstance(lease, MotionLease) else str(lease or "")
        if not token:
            return False
        with self._lock:
            current = self._current
            if current is None or current.token != token:
                return False
            self._current = None
            self._counts["released"] += 1
            return True

    def revoke(self, reason: str = "revoked") -> MotionLease | None:
        """Force-release the current owner, for shutdown or external stop paths."""

        with self._lock:
            current = self._current
            if current is None:
                return None
            self._current = None
            self._last_revoke_reason = _required_text("reason", reason)
            self._counts["revoked"] += 1
            return current

    def reset(self) -> None:
        """Clear all state and counters; intended for test isolation."""

        with self._lock:
            self._current = None
            self._last_denied_reason = ""
            self._last_revoke_reason = ""
            for key in self._counts:
                self._counts[key] = 0

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            return {
                "current": (
                    self._current.as_dict() if self._current is not None else None
                ),
                "last_denied_reason": self._last_denied_reason,
                "last_revoke_reason": self._last_revoke_reason,
                "counts": dict(self._counts),
            }


MOTION_AUTHORITY = MotionAuthority()


__all__ = [
    "MOTION_AUTHORITY",
    "SOURCE_JOB",
    "SOURCE_MANUAL",
    "SOURCE_NAVIGATION",
    "MotionAuthority",
    "MotionClaim",
    "MotionLease",
]
