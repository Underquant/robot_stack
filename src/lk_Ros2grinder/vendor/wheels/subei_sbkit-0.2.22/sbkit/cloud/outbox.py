"""
离线补发队列（协议 07 § 离线补发的容量与有效期）

断线期间只对**一次性事件**（`taskResult` / `alertReport` / `mapEvent`）入队；`status` / `log`
是实时态，**不入队、不补发**（中间态无回放价值）。

| 项 | 规则 |
|---|---|
| 补发对象 | `taskResult` / `alertReport` / `mapEvent`（由调用方决定是否入队） |
| 容量上限 | `1000` 条，溢出**丢最旧**（保新弃旧），只记设备本地 `warn` 日志 |
| 有效期 | 入队后 `24h` 仍未补发成功即丢弃，不再重试 |
| 顺序 | 按**入队顺序**补发 |
| 幂等键 | `taskResult` 用 `task_id`、`alertReport` 用 `alert_id`、`mapEvent` 用 `session`（本模块只负责按键去重） |
| 不阻塞 | `flush()` 只起后台线程，**不推迟**当前实时 `status` 的节拍 |

持久化 `<数据目录>/push_outbox.json` —— 断线跨进程重启仍能补齐（进程被杀不等于事件消失）。
数据目录默认 `<工程根>/data`，可由调用方经 `set_data_dir()` 注入。
"""

import json
import os
import threading
import time

from ..common import log
from ..common.config.config_utils import get_project_root
from ..common.io.json_io import atomic_write_json
from ..commonIot import is_connected, publish_push

_MAX = 1000                      # 容量上限（协议 07）
_TTL_S = 24 * 3600               # 有效期（协议 07）

_lock = threading.RLock()
_items: list[dict] = []          # [{idem, payload, queued_at}]，按入队顺序
_loaded = False
_flushing = False

# 数据目录注入（默认 <工程根>/data）
_INJECTED_DATA_DIR = ""


def set_data_dir(path: str) -> None:
    """注入数据目录（库内默认 <工程根>/data）"""
    global _INJECTED_DATA_DIR
    _INJECTED_DATA_DIR = path


def _data_dir() -> str:
    """库内数据目录 —— 默认 <工程根>/data，可由调用方注入。"""
    return _INJECTED_DATA_DIR or os.path.join(get_project_root(), "data")


def _file() -> str:
    return os.path.join(_data_dir(), "push_outbox.json")


def _ensure_loaded():
    global _loaded
    if _loaded:
        return
    with _lock:
        if _loaded:
            return
        _loaded = True
        try:
            with open(_file(), "r", encoding="utf-8") as f:
                data = json.load(f)
        except FileNotFoundError:
            return
        except Exception as e:
            log("mqtt", "WARN", f"读取离线补发队列失败: {e}")
            return
        if not isinstance(data, list):
            return
        _items.extend(it for it in data if isinstance(it, dict) and isinstance(it.get("payload"), dict))
        if _items:
            log("mqtt", "OUTBOX", f"离线补发队列已恢复: {len(_items)} 条待补发")


def _save_locked():
    """落盘（调用方必须持有 _lock）"""
    try:
        atomic_write_json(_file(), _items)
    except Exception as e:
        log("mqtt", "WARN", f"保存离线补发队列失败: {e}")


def _drop_expired_locked() -> int:
    """丢弃超期未补发成功的事件（调用方必须持有 _lock）"""
    if not _items:
        return 0
    deadline = time.time() - _TTL_S
    keep = [it for it in _items if float(it.get("queued_at") or 0) >= deadline]
    dropped = len(_items) - len(keep)
    if dropped:
        _items[:] = keep
        log("mqtt", "WARN", f"离线补发队列丢弃超期(>{_TTL_S // 3600}h)事件 {dropped} 条")
    return dropped


def enqueue(payload: dict, idem: str) -> None:
    """入队一条待补发事件；同幂等键已在队列中则跳过（QoS 1 重复投递天然幂等）"""
    if not isinstance(payload, dict):
        return
    key = str(idem or "")
    with _lock:
        _ensure_loaded()
        if key and any(it.get("idem") == key for it in _items):
            return
        if len(_items) >= _MAX:
            oldest = _items.pop(0)
            log("mqtt", "WARN", f"离线补发队列已满({_MAX})，丢弃最旧事件 {oldest.get('idem')}")
        _items.append({"idem": key, "payload": payload, "queued_at": time.time()})
        _save_locked()


def pending_count() -> int:
    """当前待补发条数（观测用）"""
    with _lock:
        _ensure_loaded()
        return len(_items)


def flush() -> None:
    """触发补发（连上 / 定时均可调，只起后台线程，立即返回）"""
    global _flushing
    with _lock:
        _ensure_loaded()
        if _flushing or not _items:
            return
        _flushing = True
    threading.Thread(target=_drain, name="push-outbox", daemon=True).start()


def _drain():
    """按入队顺序补发；遇到断线 / 发送异常即停止（保留剩余待下次）"""
    global _flushing
    sent = 0
    try:
        while is_connected():
            with _lock:
                _drop_expired_locked()
                if not _items:
                    break
                item = _items[0]
            try:
                publish_push(item["payload"], qos=1)
            except Exception as e:
                log("mqtt", "WARN", f"离线补发失败（保留待重试）: {e}")
                break
            with _lock:
                if _items and _items[0] is item:
                    _items.pop(0)
                _save_locked()
            sent += 1
    finally:
        with _lock:
            _flushing = False
    if sent:
        log("mqtt", "OUTBOX", f"离线补发完成 {sent} 条")


__all__ = ["enqueue", "flush", "pending_count", "set_data_dir"]
