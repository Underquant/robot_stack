"""作业断点（断电/重启后续作）。

移植自 robot_actions/segment_planner.py 的 _save_checkpoint/_restore_checkpoint 思路：
只存“现场”必需的最小信息（区域 + 规划参数 + 当前 step 索引 + 区间上限），
重启后不自动起步——只恢复到 PAUSED，等用户在 App/命令行确认继续或放弃。

与 segment_planner 的差异：这里不存路径点本身（coverage_node 的 CoveragePlanner.plan()
是确定性的重算，只要 region + plan 参数 + robot 起始位姿不变，重算出的 steps 与断点前
一致），避免把可能很大的路径序列整份落盘。
"""
from __future__ import annotations

import json
import os
import time
from typing import Any


def atomic_write_json(path: str, value: Any) -> None:
    """原子写 JSON：同目录临时文件 + os.replace，避免重启时读到半截文件。"""
    tmp = f"{path}.tmp"
    try:
        with open(tmp, 'w', encoding='utf-8') as fh:
            json.dump(value, fh, ensure_ascii=False)
            fh.flush()
            os.fsync(fh.fileno())
        os.replace(tmp, path)
    except OSError:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def read_json_file(path: str, default=None):
    try:
        with open(path, encoding='utf-8') as fh:
            return json.load(fh)
    except (OSError, ValueError):
        return default


class CheckpointStore:
    """落盘节流 + 读写封装。只负责存取，不决定何时该存（由调用方的状态机决定）。"""

    def __init__(self, path: str, min_interval_s: float = 2.0):
        self.path = path
        self.min_interval_s = min_interval_s
        self._last_t = 0.0

    def save(self, data: dict, force: bool = False) -> bool:
        now = time.monotonic()
        if not force and now - self._last_t < self.min_interval_s:
            return False
        self._last_t = now
        payload = dict(data)
        payload['ts'] = time.time()
        try:
            os.makedirs(os.path.dirname(self.path), exist_ok=True)
            atomic_write_json(self.path, payload)
        except OSError:
            return False
        return True

    def load(self):
        ck = read_json_file(self.path, None)
        return ck if isinstance(ck, dict) else None

    def clear(self):
        try:
            if os.path.exists(self.path):
                os.remove(self.path)
        except OSError:
            pass
