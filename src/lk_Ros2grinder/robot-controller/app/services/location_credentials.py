"""平台下发的定位服务凭据（协议 10 § 签到换令牌）。

凭据由签到响应的可选字段 `data.location` 下发：

    {"location": {"provider": "tencent", "key": "<腾讯位置服务 Web 服务 key>"}}

协议只支持腾讯位置服务（`provider` 固定 `tencent`），落盘到 `data/platform_location.json`
（0600）。它与 `platform_log_token` 一样由平台动态下发，不进入 `configRead` /
参数上报，也不得写日志。

未收到过平台值时回退 `config.yaml` 的 `tencent_key`，便于现场离线配置；
`location` 缺失或为 `null` 保持原值；空 `key` 清除凭据且不再回退本地值。
"""

from __future__ import annotations

import json
import os
import threading
import time

from sbkit import get_config, log
from sbkit.ros.config import DATA_DIR


_FILE = os.path.join(DATA_DIR, "platform_location.json")
_lock = threading.Lock()
_credentials = None

# provider → config.yaml 里的本地兜底键（协议只支持 tencent）
_CONFIG_KEYS = {"tencent": "tencent_key"}


def _load_locked() -> dict:
    global _credentials
    if _credentials is not None:
        return _credentials
    try:
        with open(_FILE, "r", encoding="utf-8") as handle:
            data = json.load(handle)
    except FileNotFoundError:
        data = {}
    except (OSError, ValueError) as exc:
        log("location", "WARN", f"平台定位凭据读取失败({type(exc).__name__})")
        data = {}
    _credentials = data if isinstance(data, dict) else {}
    return _credentials


def _stored_keys(data: dict) -> dict:
    """当前凭据分槽；兼容 v1 的单个 `tencent_key`。"""
    keys = data.get("keys")
    keys = dict(keys) if isinstance(keys, dict) else {}
    if "tencent_key" in data and "tencent" not in keys:
        keys["tencent"] = str(data.get("tencent_key") or "")
    return keys


def _valid_key(value) -> str:
    if not isinstance(value, str):
        raise ValueError("定位 Key 必须是字符串")
    if value == "":
        return ""
    if len(value) > 256 or any(ch.isspace() for ch in value):
        raise ValueError("定位 Key 格式不合法")
    return value


def _write_locked(data: dict) -> None:
    """原子写入，并保证最终文件与临时文件权限均为 0600。"""
    parent = os.path.dirname(_FILE)
    if parent:
        os.makedirs(parent, exist_ok=True)
    tmp = _FILE + ".tmp"
    fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as handle:
            json.dump(data, handle, ensure_ascii=False, indent=2)
            handle.flush()
            os.fsync(handle.fileno())
        os.chmod(tmp, 0o600)
        os.replace(tmp, _FILE)
        os.chmod(_FILE, 0o600)
    except OSError:
        try:
            os.remove(tmp)
        except OSError:
            pass
        raise


def _pick(location: dict):
    """签到响应的 `location` 块 → `(provider, 原始 key)`；无有效字段返回 `(None, None)`。

    主口径是 `provider` + `key`（协议：`provider` 固定 `tencent`，缺省按 `tencent`）；
    旧固件/早期平台可能只发 `tencentKey`，作为兼容别名按 `tencent` 处理。
    """
    if "key" in location:
        provider = str(location.get("provider") or "").strip().lower() or "tencent"
        return provider, location["key"]
    if "tencentKey" in location:
        return "tencent", location["tencentKey"]
    if "tencent_key" in location:
        return "tencent", location["tencent_key"]
    return None, None


def apply_from_sign(data) -> str:
    """应用签到响应 `data.location` → 发生更新的 `provider`；未更新返回空串。

    缺省 `location` / `key` = 保持原值；空字符串 = 清除该提供方。
    非法值抛 `ValueError`，由签到调用方只记录「格式不合法」。
    非 `tencent` / 未知 `provider` 记一条不含 key 的警告并整块忽略。
    """
    if not isinstance(data, dict):
        return ""
    location = data.get("location")
    if not isinstance(location, dict):
        return ""
    provider, raw = _pick(location)
    if provider is None:
        return ""
    if provider not in _CONFIG_KEYS:
        log("location", "WARN", f"未知定位提供方，已忽略: {provider}")
        return ""
    key = _valid_key(raw)
    global _credentials
    with _lock:
        current = _load_locked()
        keys = _stored_keys(current)
        active = str(current.get("active_provider") or "").strip().lower()
        if keys.get(provider) == key and active == provider:
            return ""
        keys[provider] = key
        updated = {
            "version": 2,
            "active_provider": provider,
            "keys": keys,
            "updated_at": int(time.time()),
        }
        _write_locked(updated)
        _credentials = updated
    return provider


def get_key(provider: str) -> str:
    """当前某提供方的 Key；平台下发值优先，未下发时回退本地配置。"""
    provider = str(provider or "").strip().lower()
    with _lock:
        keys = _stored_keys(_load_locked())
        if provider in keys:
            return str(keys.get(provider) or "")
    config_key = _CONFIG_KEYS.get(provider)
    if not config_key:
        return ""
    return str(get_config(config_key, "") or "").strip()


def get_active_provider() -> str:
    """最近一次平台下发的提供方；旧版凭据文件按已有槽位推断。"""
    with _lock:
        data = _load_locked()
        provider = str(data.get("active_provider") or "").strip().lower()
        if provider in _CONFIG_KEYS:
            return provider
        keys = _stored_keys(data)
    if "tencent" in keys:
        return "tencent"
    return ""


__all__ = ["apply_from_sign", "get_key", "get_active_provider"]
