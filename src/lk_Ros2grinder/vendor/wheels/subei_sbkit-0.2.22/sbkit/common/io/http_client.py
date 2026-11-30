"""Synchronous HTTP transport built on the Python standard library.

The default transport requires HTTPS and keeps connection and read timeouts
independent. JSON responses are decoded when possible; an empty or non-JSON
response is returned as ``None``. Network errors are allowed to propagate as
``OSError`` so callers can apply their own retry policy.
"""

from __future__ import annotations

import http.client
import json
import math
import urllib.parse
import uuid
from collections.abc import Mapping
from typing import Any

DEFAULT_CONNECT_TIMEOUT = 5.0
DEFAULT_READ_TIMEOUT = 15.0


def _set_header(headers: dict[str, str], name: str, value: str) -> None:
    """Set one header without leaving a case-insensitive duplicate behind."""

    for existing in tuple(headers):
        if existing.lower() == name.lower():
            del headers[existing]
    headers[name] = value


def http_ready(base_url: str | None, *, require_https: bool = True) -> bool:
    """Return whether a base URL is configured and usable for HTTP requests."""

    if not isinstance(base_url, str) or not base_url.strip():
        return False
    try:
        parts = urllib.parse.urlsplit(base_url.strip())
    except ValueError:
        return False
    allowed = {"https"} if require_https else {"http", "https"}
    try:
        port = parts.port
    except ValueError:
        return False
    return (
        parts.scheme.lower() in allowed
        and bool(parts.hostname)
        and (port is None or 0 < port <= 65535)
    )


def _validate_timeouts(connect_timeout: float, read_timeout: float) -> tuple[float, float]:
    values = []
    for name, value in (
        ("connect_timeout", connect_timeout),
        ("read_timeout", read_timeout),
    ):
        number = float(value)
        if not math.isfinite(number) or number <= 0:
            raise ValueError(f"{name} must be a finite number > 0")
        values.append(number)
    return values[0], values[1]


def endpoint(base_url: str, path: str) -> str:
    """Join a configured base URL and an absolute endpoint path."""

    base = str(base_url or "").strip().rstrip("/")
    suffix = str(path or "").strip()
    if not base:
        raise ValueError("base_url must not be empty")
    if not suffix:
        return base
    return f"{base}/{suffix.lstrip('/')}"


def _decode_json(raw: bytes) -> Any:
    if not raw:
        return None
    try:
        return json.loads(raw.decode("utf-8"))
    except (UnicodeError, ValueError):
        return None


def request_json(
    method: str,
    url: str,
    body: bytes = b"",
    headers: Mapping[str, str] | None = None,
    *,
    connect_timeout: float = DEFAULT_CONNECT_TIMEOUT,
    read_timeout: float = DEFAULT_READ_TIMEOUT,
    require_https: bool = True,
) -> tuple[int, Any]:
    """Send one request and return ``(status_code, decoded_json_or_none)``.

    ``Content-Length`` is always derived from the actual body, so a caller's
    header cannot accidentally make the request inconsistent.
    """

    if not http_ready(url, require_https=require_https):
        scheme = "HTTPS" if require_https else "HTTP(S)"
        raise ValueError(f"url must be a valid {scheme} URL")
    connect_timeout, read_timeout = _validate_timeouts(
        connect_timeout,
        read_timeout,
    )
    parts = urllib.parse.urlsplit(url)
    target = parts.path or "/"
    if parts.query:
        target = f"{target}?{parts.query}"

    final_headers = dict(headers or {})
    _set_header(final_headers, "Content-Length", str(len(body)))
    default_port = 443 if parts.scheme.lower() == "https" else 80
    connection_type = (
        http.client.HTTPSConnection
        if parts.scheme.lower() == "https"
        else http.client.HTTPConnection
    )
    connection = connection_type(
        parts.hostname,
        parts.port or default_port,
        timeout=connect_timeout,
    )
    try:
        connection.connect()
        if connection.sock is not None:
            connection.sock.settimeout(read_timeout)
        connection.request(method.upper(), target, body=body, headers=final_headers)
        response = connection.getresponse()
        status = response.status
        raw = response.read()
    finally:
        connection.close()
    return status, _decode_json(raw)


def post_json(
    url: str,
    payload: Mapping[str, Any],
    headers: Mapping[str, str] | None = None,
    *,
    connect_timeout: float = DEFAULT_CONNECT_TIMEOUT,
    read_timeout: float = DEFAULT_READ_TIMEOUT,
    require_https: bool = True,
) -> tuple[int, Any]:
    """POST one JSON document and return the decoded response."""

    body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
    final_headers = {"Content-Type": "application/json; charset=utf-8"}
    if headers:
        for name, value in headers.items():
            _set_header(final_headers, name, value)
    return request_json(
        "POST",
        url,
        body,
        final_headers,
        connect_timeout=connect_timeout,
        read_timeout=read_timeout,
        require_https=require_https,
    )


def put_bytes(
    url: str,
    content: bytes,
    headers: Mapping[str, str] | None = None,
    *,
    content_type: str = "application/octet-stream",
    connect_timeout: float = DEFAULT_CONNECT_TIMEOUT,
    read_timeout: float = DEFAULT_READ_TIMEOUT,
    require_https: bool = True,
) -> tuple[int, Any]:
    """PUT one byte sequence, preserving a caller-supplied content type."""

    final_headers = dict(headers or {})
    if content_type and not any(key.lower() == "content-type" for key in final_headers):
        _set_header(final_headers, "Content-Type", content_type)
    return request_json(
        "PUT",
        url,
        content,
        final_headers,
        connect_timeout=connect_timeout,
        read_timeout=read_timeout,
        require_https=require_https,
    )


def build_multipart(
    fields: Mapping[str, Any],
    file_field: str,
    filename: str,
    content: bytes,
    *,
    content_type: str = "application/octet-stream",
) -> tuple[bytes, str]:
    """Build a single-file ``multipart/form-data`` body and content type."""

    boundary = f"----sbkit{uuid.uuid4().hex}"
    chunks: list[bytes] = []
    for key, value in fields.items():
        chunks.append(
            (
                f"--{boundary}\r\n"
                f'Content-Disposition: form-data; name="{key}"\r\n\r\n'
                f"{value}\r\n"
            ).encode("utf-8")
        )
    chunks.append(
        (
            f"--{boundary}\r\n"
            f'Content-Disposition: form-data; name="{file_field}"; '
            f'filename="{filename}"\r\n'
            f"Content-Type: {content_type}\r\n\r\n"
        ).encode("utf-8")
    )
    chunks.append(content)
    chunks.append(f"\r\n--{boundary}--\r\n".encode("utf-8"))
    return b"".join(chunks), f"multipart/form-data; boundary={boundary}"


def post_multipart(
    url: str,
    fields: Mapping[str, Any],
    file_field: str,
    filename: str,
    content: bytes,
    headers: Mapping[str, str] | None = None,
    *,
    content_type: str = "application/octet-stream",
    connect_timeout: float = DEFAULT_CONNECT_TIMEOUT,
    read_timeout: float = DEFAULT_READ_TIMEOUT,
    require_https: bool = True,
) -> tuple[int, Any]:
    """POST one file plus form fields as ``multipart/form-data``."""

    body, multipart_type = build_multipart(
        fields,
        file_field,
        filename,
        content,
        content_type=content_type,
    )
    final_headers = {"Content-Type": multipart_type}
    if headers:
        for name, value in headers.items():
            _set_header(final_headers, name, value)
    return request_json(
        "POST",
        url,
        body,
        final_headers,
        connect_timeout=connect_timeout,
        read_timeout=read_timeout,
        require_https=require_https,
    )


__all__ = [
    "DEFAULT_CONNECT_TIMEOUT",
    "DEFAULT_READ_TIMEOUT",
    "build_multipart",
    "endpoint",
    "http_ready",
    "post_json",
    "post_multipart",
    "put_bytes",
    "request_json",
]
