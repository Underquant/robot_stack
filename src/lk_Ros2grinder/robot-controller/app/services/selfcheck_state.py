"""自检项状态台账 —— `items[].since` 的持久化 + `items[].related` 组装

协议 10 § items[].since：`since` 是**进入当前 status 的最早时刻**。要跨多次自检连续，
必须把上期的 `(status, since)` 落盘；否则每次只能报「本次采样时刻」，永远算不出「已持续多久」。

落点 `DATA_DIR/selfcheck_state.json`（原子写，与告警台账同目录）。台账**只含
`warn` / `fail` 项**（`pass` / `skip` 无持续语义），key 数上限即检查项数，整份 < 4 KiB。
恢复正常的 key 不在本期台账里，下次再告警时**重新起算** —— 自然淘汰，无需 GC。

作废条件（任一成立即当空台账重建）：
  - `boot_id` 变化 —— 设备重启后硬件状态已中断过，「已持续 3 天」是错的；
  - `checker_version` 变化 —— 检查项集合变了，旧 key 可能已删除 / 改义；
  - 读取或解析失败 —— 辅助数据，绝不让自检失败。

`related`（协议 10 § items[].related）**不新增存储**：`alert_ids` / `err_codes` 都取自
活跃告警台账（[sbRosMqtt.src.p08_alert_handler]，自检项与告警共用同一套码表）；
`log_ids` 因本地日志行无法可靠归因到检查项，按协议留空数组（不伪造）。
"""

import os
import threading

from sbkit import atomic_write_json, log, read_json
from sbkit.ros.config import DATA_DIR

_STATE_FILE = os.path.join(DATA_DIR, "selfcheck_state.json")

_VERSION = 1
_LOCK = threading.Lock()

# 允许携带原生故障码的检查项（故障类；其余项塞同一批码只有噪声）
_FAULT_KEYS = frozenset({
    "chassis_err", "safety", "arm", "lift", "vfd", "chassis_serial",
})

_MAX_ERR_CODES = 5


def _boot_id() -> str:
    """本次开机标识：同一次开机内恒定、重启即变（`since` 的有效范围就是本次开机）"""
    try:
        with open("/proc/sys/kernel/random/boot_id", "r", encoding="ascii") as f:
            return f.read().strip()
    except OSError:
        return ""


def _load(checker_version: str) -> dict:
    """读上期台账；换开机 / 换检查项集 / 读不出来一律当空台账"""
    boot = _boot_id()
    if not boot:
        return {}
    try:
        raw = read_json(_STATE_FILE) or {}
    except Exception:
        return {}
    if not isinstance(raw, dict):
        return {}
    if raw.get("v") != _VERSION:
        return {}
    if raw.get("boot_id") != boot:
        return {}
    if raw.get("checker_version") != checker_version:
        return {}
    items = raw.get("items")
    return items if isinstance(items, dict) else {}


def _save(items: dict, checker_version: str) -> None:
    atomic_write_json(_STATE_FILE, {
        "v": _VERSION,
        "boot_id": _boot_id(),
        "checker_version": checker_version,
        "items": items,
    }, indent=2)


def _active_alerts() -> dict:
    """活跃告警 `协议 code → {alert_id, device_code}`；取不到就当没有（不阻断自检）"""
    try:
        # 延迟导入：避开启动期 sbRosMqtt 与 app.services 的相互依赖
        from sbRosMqtt.src import p08_alert_handler
        return p08_alert_handler.active_alerts() or {}
    except Exception as e:
        log("selfcheck", "WARN", f"读取活跃告警失败: {e}")
        return {}


def _related_of(code: str, key: str, alerts: dict):
    """组装单条 `related`；三子数组都为空时返回 None（整键省略）"""
    if not code:
        return None
    hit = alerts.get(code) or {}
    alert_ids = [hit["alert_id"]] if hit.get("alert_id") else []
    err_codes = []
    if key in _FAULT_KEYS:
        err_codes = list(dict.fromkeys(
            v["device_code"] for v in alerts.values() if v.get("device_code")
        ))[:_MAX_ERR_CODES]
    if not alert_ids and not err_codes:
        return None
    return {"alert_ids": alert_ids, "log_ids": [], "err_codes": err_codes}


def apply(categories, checker_version: str) -> None:
    """给 `warn` / `fail` 项补 `since` 与 `related`，并把本期台账**一次落盘**

    就地修改 `categories[].items[]`（供 `build_body()` 原样透传）。
    整体吞异常 —— 台账是辅助数据，缺了也要照常上报自检结果。
    """
    try:
        with _LOCK:
            prev = _load(checker_version)
            alerts = _active_alerts()
            fresh = {}
            for cat in categories or []:
                if not isinstance(cat, dict):
                    continue
                for it in cat.get("items") or []:
                    if not isinstance(it, dict):
                        continue
                    key = it.get("key") or ""
                    status = it.get("status")
                    if status not in ("warn", "fail"):
                        # pass / skip 无持续语义，机器码与 since 一并清空
                        it.pop("since", None)
                        it.pop("related", None)
                        continue
                    observed = it.get("observed_at") or ""
                    row = prev.get(key)
                    # 与上期同档 → 继承进入时刻；换档 → 从本次采样时刻重新起算
                    if isinstance(row, dict) and row.get("s") == status and row.get("t"):
                        since = row["t"]
                    else:
                        since = observed
                    it["since"] = since
                    fresh[key] = {"s": status, "t": since}
                    rel = _related_of(it.get("code") or "", key, alerts)
                    if rel:
                        it["related"] = rel
                    else:
                        it.pop("related", None)
            _save(fresh, checker_version)
    except Exception as e:
        log("selfcheck", "WARN", f"自检状态台账读写失败: {e}")
