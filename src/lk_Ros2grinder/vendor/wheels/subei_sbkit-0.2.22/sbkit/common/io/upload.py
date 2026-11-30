"""Reusable upload response semantics and per-item retry state.

The helpers deliberately do not perform network I/O or persist data. They
define the common interpretation of upload replies so different channels can
share retry behaviour without sharing message formats or storage policies.
"""

from __future__ import annotations

from typing import Any


class UploadAttemptState:
    """Track permanent rejections and the one allowed auth re-sign attempt."""

    def __init__(self) -> None:
        self.key: Any = None
        self.failures = 0
        self.resigned = False

    def begin(self, key: Any) -> None:
        """Start a new item; retries of the same key retain their counters."""

        if self.key == key:
            return
        self.key = key
        self.failures = 0
        self.resigned = False

    def claim_resign(self) -> bool:
        """Claim the single authentication re-sign attempt for the current item."""

        if self.resigned:
            return False
        self.resigned = True
        return True

    def record_rejection(self, maximum: int) -> tuple[int, bool]:
        """Record a permanent client rejection and report the retry threshold."""

        self.failures += 1
        return self.failures, self.failures >= max(1, int(maximum))


def response_message(response: Any, default: str = "") -> str:
    """Extract an error message from a JSON-like response."""

    if isinstance(response, dict):
        return str(response.get("message") or default)
    return default


def is_accepted_response(status: int, response: Any) -> bool:
    """Return whether a response explicitly acknowledges acceptance."""

    return (
        status == 200
        and isinstance(response, dict)
        and bool(response.get("success"))
    )


def is_permanent_client_error(status: int) -> bool:
    """Return whether a 4xx status is non-retryable; 429 is rate limiting."""

    return 400 <= status < 500 and status != 429


def is_retryable_http_status(status: int) -> bool:
    """Return whether a status commonly indicates a transient server condition."""

    return status == 429 or 500 <= status < 600


def accepted_all(response: Any, expected: int) -> bool:
    """Return whether a batch response confirms every submitted item.

    A missing ``accepted`` field means the sender accepts the whole batch.
    Invalid values and counts lower than ``expected`` are treated as pending.
    """

    if not isinstance(response, dict):
        return False
    accepted = response.get("accepted")
    if accepted is None:
        return True
    try:
        return int(accepted) == int(expected)
    except (TypeError, ValueError):
        return False


__all__ = [
    "UploadAttemptState",
    "accepted_all",
    "is_accepted_response",
    "is_permanent_client_error",
    "is_retryable_http_status",
    "response_message",
]
