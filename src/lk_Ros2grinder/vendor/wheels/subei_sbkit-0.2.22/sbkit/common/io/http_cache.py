"""HTTP 响应的可复用编码缓存

源：`Ros2/robot-controller/app/utils/map_response_cache.py`，上提时把机型名
`NavResponseCacheEntry` / `build_nav_response_cache_entry` 改为中性的
`ResponseCacheEntry` / `build_response_cache_entry`，并把响应信封参数化
（默认复用库内 `ok_result`，与 `sbkit.common.api.response` 口径一致）。

适用场景：响应主体是大块重复内容（如 base64 栅格、长列表）。紧凑 JSON 与 gzip
结果只生成一次，后续请求只负责选择编码并发送，避免每次请求重复 gzip，同时支持
ETag / 304 协商缓存。
"""

from __future__ import annotations

import gzip
import hashlib
import json
from dataclasses import dataclass
from typing import Any, Mapping

from ..api.response import ok_result


@dataclass(frozen=True)
class ResponseCacheEntry:
    """一份响应的标准化 HTTP 编码缓存"""

    payload: dict[str, Any]
    etag: str
    json_body: bytes
    gzip_body: bytes


def build_response_cache_entry(
    payload: Mapping[str, Any],
    *,
    envelope: Mapping[str, Any] | None = None,
    compress_level: int = 6,
) -> ResponseCacheEntry:
    """把响应数据编码成紧凑 JSON，并预生成 gzip 与内容 ETag

    [envelope] 传完整响应体外壳时原样使用（如 `{"status": "success", "data": ...}`）；
    为 None 时按库内统一口径 `ok_result(payload)` 包裹。
    """
    data = dict(payload)
    wrapped = dict(envelope) if envelope is not None else ok_result(data)
    body = json.dumps(
        wrapped,
        ensure_ascii=False,
        separators=(",", ":"),
    ).encode("utf-8")
    etag = '"' + hashlib.blake2s(body, digest_size=12).hexdigest() + '"'
    return ResponseCacheEntry(
        payload=data,
        etag=etag,
        json_body=body,
        gzip_body=gzip.compress(body, compresslevel=compress_level, mtime=0),
    )


def accepts_gzip(accept_encoding: str | None) -> bool:
    """判断 Accept-Encoding 是否明确接受 gzip（兼容带 q=0 的拒绝值）"""
    if not accept_encoding:
        return False
    qualities: dict[str, float] = {}
    for item in accept_encoding.split(","):
        parts = [part.strip() for part in item.split(";")]
        coding = parts[0].lower()
        if coding not in ("gzip", "*"):
            continue
        quality = 1.0
        for option in parts[1:]:
            key, _, value = option.partition("=")
            if key.strip().lower() == "q":
                try:
                    quality = float(value)
                except ValueError:
                    pass
        qualities[coding] = quality
    if "gzip" in qualities:
        return qualities["gzip"] > 0
    return qualities.get("*", 0) > 0


__all__ = ["ResponseCacheEntry", "build_response_cache_entry", "accepts_gzip"]
