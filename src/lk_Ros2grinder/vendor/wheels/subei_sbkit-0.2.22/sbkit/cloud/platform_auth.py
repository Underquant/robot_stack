"""Injected platform sign-in payloads, HMAC signatures and token results."""

from __future__ import annotations

import hashlib
import hmac
import secrets
import time
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from typing import Any

from ..common.io.http_client import endpoint, post_json
from .geo import GeoPoint


def _text(value: Any, name: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{name} must be a non-empty string")
    return value.strip()


@dataclass(frozen=True)
class DeviceCredentials:
    device_no: str
    secret: str = ""

    def __post_init__(self) -> None:
        object.__setattr__(self, "device_no", _text(self.device_no, "device_no"))
        if not isinstance(self.secret, str):
            raise ValueError("secret must be a string")


@dataclass(frozen=True)
class OssProfile:
    enabled: bool = False
    mode: str = "ticket"
    provider: str = ""
    endpoint: str = ""
    bucket: str = ""
    region: str = ""
    path_prefix: str = ""
    public_host: str = ""
    max_file_bytes: int = 0

    @classmethod
    def from_mapping(cls, data: Any) -> OssProfile:
        if not isinstance(data, Mapping):
            return cls()
        try:
            max_file_bytes = int(data.get("max_file_bytes") or 0)
        except (TypeError, ValueError, OverflowError):
            max_file_bytes = 0
        return cls(
            enabled=bool(data.get("enabled")),
            mode=str(data.get("mode") or "ticket").strip().lower(),
            provider=str(data.get("provider") or "").strip(),
            endpoint=str(data.get("endpoint") or "").strip(),
            bucket=str(data.get("bucket") or "").strip(),
            region=str(data.get("region") or "").strip(),
            path_prefix=str(data.get("path_prefix") or "").strip(),
            public_host=str(data.get("public_host") or "").strip(),
            max_file_bytes=max(0, max_file_bytes),
        )

    def as_dict(self) -> dict[str, Any]:
        return {
            "enabled": self.enabled,
            "mode": self.mode,
            "provider": self.provider,
            "endpoint": self.endpoint,
            "bucket": self.bucket,
            "region": self.region,
            "path_prefix": self.path_prefix,
            "public_host": self.public_host,
            "max_file_bytes": self.max_file_bytes,
        }


@dataclass(frozen=True)
class PlatformSignResult:
    token: str
    payload: dict[str, Any]
    status: int
    oss: OssProfile
    response: Any = None


def device_signature(
    credentials: DeviceCredentials,
    timestamp: int,
    nonce: str,
) -> str:
    secret = _text(credentials.secret, "secret")
    if isinstance(timestamp, bool) or not isinstance(timestamp, int):
        raise ValueError("timestamp must be an integer")
    nonce = _text(nonce, "nonce")
    message = f"{credentials.device_no}|{timestamp}|{nonce}"
    return hmac.new(
        secret.encode("utf-8"),
        message.encode("utf-8"),
        hashlib.sha256,
    ).hexdigest()


def build_sign_payload(
    credentials: DeviceCredentials,
    *,
    position: GeoPoint | None = None,
    timestamp: int | None = None,
    nonce: str | None = None,
) -> dict[str, Any]:
    actual_timestamp = int(time.time()) if timestamp is None else timestamp
    actual_nonce = secrets.token_hex(4) if nonce is None else nonce
    payload: dict[str, Any] = {
        "device_no": credentials.device_no,
        "timestamp": actual_timestamp,
        "nonce": actual_nonce,
    }
    if position is not None:
        if not isinstance(position, GeoPoint):
            raise ValueError("position must be a GeoPoint or None")
        payload["lat"] = round(position.latitude, 6)
        payload["lng"] = round(position.longitude, 6)
    if credentials.secret:
        payload["sign"] = device_signature(credentials, actual_timestamp, actual_nonce)
    return payload


def sign_platform_device(
    base_url: str,
    credentials: DeviceCredentials,
    *,
    position: GeoPoint | None = None,
    sign_path: str = "/api/RosDevice/sign",
    timestamp: int | None = None,
    nonce: str | None = None,
    post: Callable[[str, dict[str, Any]], tuple[int, Any]] = post_json,
    timeout: float = 10.0,
) -> PlatformSignResult:
    """Perform one sign-in request using an injected or standard HTTP client."""

    base_url = _text(base_url, "base_url")
    if not base_url.lower().startswith("https://"):
        raise ValueError("platform base_url must use https")
    payload = build_sign_payload(
        credentials,
        position=position,
        timestamp=timestamp,
        nonce=nonce,
    )
    status, response = post(endpoint(base_url, sign_path), payload)
    data = response.get("data") if isinstance(response, Mapping) else None
    token = str(data.get("token") or "").strip() if isinstance(data, Mapping) else ""
    if int(status) != 200 or not token:
        message = (
            str(response.get("msg") or response.get("message") or "")
            if isinstance(response, Mapping)
            else ""
        )
        raise RuntimeError(
            f"platform sign-in failed (HTTP {status}): "
            f"{message or 'response has no token'}"
        )
    return PlatformSignResult(
        token=token,
        payload=payload,
        status=int(status),
        oss=OssProfile.from_mapping(data.get("oss") if isinstance(data, Mapping) else None),
        response=response,
    )


__all__ = [
    "DeviceCredentials",
    "OssProfile",
    "PlatformSignResult",
    "build_sign_payload",
    "device_signature",
    "sign_platform_device",
]
