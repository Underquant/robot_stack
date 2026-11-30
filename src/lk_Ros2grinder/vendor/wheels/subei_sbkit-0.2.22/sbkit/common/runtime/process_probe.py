"""Linux `/proc` 只读进程探测

源：`Ros2/robot-controller/app/utils/process_probe.py`，仅 stdlib、无工程概念，原样上提。

只用于健康检查和诊断，不包含终止、重启或按模式杀进程的行为。
"""

from __future__ import annotations

import os
import re


def find_matching_processes(
    pattern: str,
    *,
    proc_root: str = "/proc",
) -> list[tuple[str, str]] | None:
    """返回命令行匹配正则的 `[(pid, cmdline)]`

    非 Linux、读不到 `proc_root` 或正则非法时返回 `None`，调用方应把
    `None` 与「没有匹配进程」的空列表区分开。
    """

    if not os.path.isdir(proc_root):
        return None
    try:
        rx = re.compile(pattern)
    except re.error:
        return None

    hits: list[tuple[str, str]] = []
    self_pid = str(os.getpid())
    try:
        names = os.listdir(proc_root)
    except OSError:
        return None

    for name in names:
        if not name.isdigit() or name == self_pid:
            continue
        try:
            with open(os.path.join(proc_root, name, "cmdline"), "rb") as handle:
                cmdline = (
                    handle.read()
                    .replace(b"\x00", b" ")
                    .decode("utf-8", "replace")
                    .strip()
                )
        except OSError:
            continue
        if not cmdline or not rx.search(cmdline):
            continue
        # 排除探测工具自身命令行，避免 pgrep/grep 参数造成误报
        if re.search(r"\b(pgrep|pkill|grep|rg)\b", cmdline):
            continue
        hits.append((name, cmdline))
    return hits


__all__ = ["find_matching_processes"]
