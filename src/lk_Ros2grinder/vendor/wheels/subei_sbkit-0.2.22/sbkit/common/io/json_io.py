"""JSON 文件读写工具 — 原子落盘 + 统一 UTF-8 / 中文不转义的读取约定。

本模块由多份副本统一上提（`sbRosMqtt/src/atomic_json.py` 的原子写、`app/utils/json_io.py`
的读写封装、`sbCommon/common/file_utils.py` 的文本原子写、`app/utils/json_value.py` 的
文本解析），成为库内唯一的 JSON 读写入口。

两档写入语义，按「写坏了的代价」选用：
  · `write_json`：就地写（可选自动建父目录）—— 允许降级重来的中低价值文件；
  · `atomic_write_json` / `atomic_write_text`：`.tmp` → fsync → `os.replace` ——
    掉电 / 磁盘满 / 中途失败都不留半截文件。

## 为什么需要原子写（`atomic_write_json`）

设备侧这些 JSON 的「落盘」代价远大于"这次没写成"：
  · `map_list.json` 被 App 整表读取、`map_areas.json` 被 nav_server / segment_planner
    按 mtime 热重载（协议 04 § map_point/upsert 的「同步失败**不覆盖**本地」）；
  · `alert_ledger.json` / `task_session.json` 承载**绝不复用**的序号（alert_id / job_id）。
就地 `open(path, "w")` 一旦中途失败（磁盘满 / 掉电 / OOM），留下的是**半截 JSON** ——
下次启动直接读不出来，序号还会从 0 重来。

故统一为三步：
  1. 写同目录 `<path>.tmp` —— 同目录保证 `os.replace` 不跨设备（跨设备会退化成非原子的 copy）；
  2. `flush` + `os.fsync` —— 只有落盘的数据才扛得住掉电，ext4 的 rename 原子性只覆盖目录项；
  3. `os.replace(tmp, path)` —— 目标文件要么是旧内容、要么是新内容，不存在中间态。

失败时清掉 `.tmp` 再抛 `OSError`，由调用方决定是转业务错误码还是仅打 WARN
（配置/队列/台账这类允许降级的文件）。
"""

import json
import os
import stat
import threading
import uuid
from typing import Any


_REPLACE_LOCKS = tuple(threading.RLock() for _ in range(64))


def _prepare_parent(path: str) -> None:
    """创建父目录；裸文件名没有父目录，不能对空串调用 makedirs。"""

    parent = os.path.dirname(os.fspath(path))
    if parent:
        os.makedirs(parent, exist_ok=True)


def _preserve_mode(path: str, tmp: str) -> None:
    """原子替换前继承已有目标文件权限，避免收紧过的配置被放宽。"""

    try:
        mode = stat.S_IMODE(os.stat(path).st_mode)
        os.chmod(tmp, mode)
    except OSError:
        # 首次创建或平台不支持 chmod 时沿用当前默认权限。
        pass


def _fsync_parent(path: str) -> None:
    """Persist the directory entry where the platform supports directory fsync."""

    if os.name == "nt":
        return
    parent = os.path.dirname(path) or "."
    try:
        descriptor = os.open(parent, os.O_RDONLY)
    except OSError:
        return
    try:
        os.fsync(descriptor)
    except OSError:
        pass
    finally:
        os.close(descriptor)


def _replace_lock(path: str) -> threading.RLock:
    """Return a striped in-process lock for the target path."""

    key = os.path.abspath(path)
    return _REPLACE_LOCKS[hash(key) % len(_REPLACE_LOCKS)]


def _atomic_write(path: str, writer) -> None:
    """Write through a unique sibling file and atomically replace the target."""

    target = os.fspath(path)
    _prepare_parent(target)
    parent = os.path.dirname(target)
    name = os.path.basename(target)
    tmp = os.path.join(parent, f".{name}.{uuid.uuid4().hex}.tmp")
    try:
        with open(tmp, "x", encoding="utf-8") as stream:
            writer(stream)
            stream.flush()
            os.fsync(stream.fileno())
        with _replace_lock(target):
            _preserve_mode(target, tmp)
            os.replace(tmp, target)
        _fsync_parent(target)
    except BaseException:
        try:
            os.remove(tmp)
        except OSError:
            pass
        raise


def atomic_write_json(path: str, obj, indent=None) -> None:
    """原子写 JSON，失败时清理临时文件并上抛原始异常。

    [indent] 与 `json.dump` 同义：None = 紧凑单行，2 = 便于 diff / 人工排查。
    """

    _atomic_write(
        path,
        lambda stream: json.dump(
            obj,
            stream,
            ensure_ascii=False,
            indent=indent,
        ),
    )


def read_json(path: str, default: Any = None) -> Any:
    """读取 JSON 文件 → 解析结果；文件不存在或内容非法时返回 default"""
    try:
        with open(path, "r", encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return default


def write_json(path: str, data, indent=2, ensure_parent: bool = True) -> None:
    """写 JSON 文件（UTF-8 + 中文不转义 + 缩进可配，默认 indent=2）

    ensure_parent=True 时自动创建父目录。就地写、**非原子**：中途失败会留下半截文件，
    只适用于允许降级重来的文件；承载不可复用序号 / 需按 mtime 热重载的请用
    `atomic_write_json`。
    """
    if ensure_parent:
        parent = os.path.dirname(os.fspath(path))
        if parent:
            os.makedirs(parent, exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=indent)


def atomic_write_text(path: str, text: str) -> None:
    """原子写文本文件（YAML / launch / shell 等），失败时清理临时文件

    语义同 `atomic_write_json`（唯一 .tmp → fsync → os.replace），供「不保留 inode」的
    就地改写使用。**不适用**于要求保留 inode / 属主（如软链指向的文件）的场景 ——
    那类改写必须原样 `open(path, "w")`。
    """

    _atomic_write(path, lambda stream: stream.write(text))


def json_value(raw: Any, default: Any = None) -> Any:
    """解析 JSON 文本；None、空值或非法内容返回 default

    与 `read_json` 的区别：入参是**内存中的文本/字节**（如数据库列、配置项），
    不是文件路径；非文本入参原样返回。
    """
    if raw is None:
        return default
    if not isinstance(raw, (str, bytes, bytearray)):
        return raw
    if isinstance(raw, (bytes, bytearray)):
        try:
            text = bytes(raw).decode("utf-8").strip()
        except UnicodeError:
            return default
    else:
        text = raw.strip()
    if not text:
        return default
    try:
        return json.loads(text)
    except (TypeError, ValueError, UnicodeError):
        return default


def json_object(raw: Any, default: dict | None = None) -> dict:
    """解析 JSON 对象；解析结果不是对象时返回默认字典"""
    fallback = {} if default is None else default
    value = json_value(raw, fallback)
    return value if isinstance(value, dict) else fallback


__all__ = [
    "atomic_write_json", "atomic_write_text",
    "read_json", "write_json",
    "json_value", "json_object",
]
