"""Generic HTTP SDP offer/answer exchange used by WebRTC push clients."""

from __future__ import annotations

import json
from collections.abc import Callable
from dataclasses import dataclass
from typing import Any
from urllib.parse import urlparse
from urllib.request import Request, urlopen


class SdpSignalError(RuntimeError):
    """The HTTP signaling endpoint did not return a usable SDP answer."""


@dataclass(frozen=True)
class SdpAnswer:
    code: int = 0
    sdp: str = ""
    type: str = ""
    id: str = ""
    message: str = ""
    report: str = ""


class HttpSdpSignaler:
    """POST an SDP offer and parse the JSON answer.

    The source application retries indefinitely for transient ``400`` responses.
    This generic implementation bounds retries so a broken signaling endpoint
    cannot create an unbounded request loop.
    """

    def __init__(
        self,
        endpoint: str = "",
        *,
        timeout: float = 8.0,
        max_attempts: int = 3,
        opener: Callable[..., Any] = urlopen,
    ) -> None:
        if timeout <= 0:
            raise ValueError("timeout must be > 0")
        if max_attempts <= 0:
            raise ValueError("max_attempts must be > 0")
        self.endpoint = endpoint.strip()
        self.timeout = float(timeout)
        self.max_attempts = int(max_attempts)
        self._opener = opener
        if self.endpoint:
            self._validate_endpoint(self.endpoint)

    @staticmethod
    def _validate_endpoint(endpoint: str) -> None:
        parsed = urlparse(endpoint)
        if parsed.scheme not in ("http", "https") or not parsed.netloc:
            raise ValueError("SDP signaling endpoint must be an HTTP(S) URL")

    def exchange(self, offer: str, endpoint: str | None = None) -> SdpAnswer:
        if not isinstance(offer, str) or not offer.strip():
            raise ValueError("SDP offer must not be empty")
        target = (endpoint or self.endpoint).strip()
        if not target:
            raise ValueError("SDP signaling endpoint is required")
        self._validate_endpoint(target)

        last_error: Exception | None = None
        for _attempt in range(self.max_attempts):
            request = Request(
                target,
                data=offer.encode("utf-8"),
                headers={
                    "Content-Type": "text/plain; charset=utf-8",
                    "Accept": "application/json",
                },
                method="POST",
            )
            try:
                with self._opener(request, timeout=self.timeout) as response:
                    body = response.read()
            except Exception as exc:
                last_error = exc
                continue

            try:
                payload = json.loads(body.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError) as exc:
                last_error = SdpSignalError("SDP signaling response is not valid UTF-8 JSON")
                continue
            if not isinstance(payload, dict):
                last_error = SdpSignalError("SDP signaling response root must be an object")
                continue

            code = _as_int(payload.get("code"))
            answer = SdpAnswer(
                code=code,
                sdp=str(payload.get("sdp") or ""),
                type=str(payload.get("type") or ""),
                id=str(payload.get("id") or ""),
                message=str(payload.get("message") or ""),
                report=str(payload.get("report") or ""),
            )
            if code in (400, -400) or not answer.sdp:
                last_error = SdpSignalError(
                    f"SDP signaling did not produce an answer (code={code})"
                )
                continue
            return answer

        if isinstance(last_error, SdpSignalError):
            raise last_error
        raise SdpSignalError(
            f"SDP signaling failed after {self.max_attempts} attempts: {last_error}"
        ) from last_error


def _as_int(value: Any) -> int:
    try:
        return int(value)
    except (TypeError, ValueError):
        return 0


__all__ = ["HttpSdpSignaler", "SdpAnswer", "SdpSignalError"]
