#!/usr/bin/env python3
"""两个外部工作区（hl_ws / livox）的源码指纹，用来判断「这次发版要不要重编」。

为什么不靠 git：现场经常直接改工作区文件、改动未必提交；指纹按文件系统状态
（相对路径 + 大小 + mtime）算，未提交的改动同样能发现。代价是 checkout / 解压
会刷新 mtime，被判成「变了」——方向是保守的（宁可多编一轮），可以接受。

指纹落在 dist/ws-payload/v<版本>.json 的 `source_fingerprints` 里，下一次发版比对：
  · livox 变了 → livox 全量 + hl_ws 连带（hl_ws 的 lidar_tilt_correction 链 livox_ros_driver2）
  · 只有 hl_ws 变 → 只编 hl_ws；ws_livox 那份从上一版归档取成员，不从车上捞
  · 都没变 → 不编，直接复用 dist/ws-payload 里最近一份带 sha256 的归档（不连车机）
  · 要发版但既无改动、也无归档 → 拒绝发版，要求先重编（不接受「拿车上现成 install 凑」）
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

# 仓库 Ros2/ 下的两个工作区（相对 project_root 的上一级）
WS_ROOTS = {
    "hl_ws": "hl_ws",
    "livox": "livox",
}
SKIP_DIRS = {"build", "install", "log", "__pycache__", ".git", ".pytest_cache"}
# livox 一变，hl_ws 必须连带重编：hl_ws 的 lidar_tilt_correction 链接 livox_ros_driver2
_DEPENDENTS = {"livox": ("livox", "hl_ws")}
_ORDER = ("livox", "hl_ws")  # livox 排前面：编 hl_ws 要 source ws_livox


def fingerprint(project_root: Path, ws: str) -> str:
    """算一个工作区的源码指纹（`<sha256 前 16 位>:<文件数>`；目录缺失返回 missing:<路径>）"""
    ros_root = Path(project_root).parent
    base = ros_root / WS_ROOTS[ws]
    if not base.is_dir():
        return f"missing:{WS_ROOTS[ws]}"
    digest = hashlib.sha256()
    files = 0
    for path in base.rglob("*"):
        if path.is_dir():
            continue
        if any(part in SKIP_DIRS for part in path.relative_to(base).parts):
            continue
        stat = path.stat()
        digest.update(
            f"{path.relative_to(ros_root).as_posix()}\0{stat.st_size}\0{stat.st_mtime_ns}\n".encode()
        )
        files += 1
    return f"{digest.hexdigest()[:16]}:{files}"


def _version_key(path: Path) -> tuple[int, ...]:
    try:
        return tuple(int(part) for part in path.stem.lstrip("v").split("."))
    except ValueError:
        return (0,)


def last_fingerprints(project_root: Path) -> dict[str, str]:
    """取最近一次发版记录的工作区指纹（按版本号最大的那份载荷清单）"""
    payload_dir = Path(project_root) / "dist" / "ws-payload"
    if not payload_dir.is_dir():
        return {}
    for path in sorted(payload_dir.glob("v*.json"), key=_version_key, reverse=True):
        try:
            meta = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            continue
        saved = meta.get("source_fingerprints")
        if isinstance(saved, dict) and saved:
            return {str(k): str(v) for k, v in saved.items()}
    return {}


def decide(project_root: Path) -> tuple[list[str], str]:
    """返回 (要重编的工作区列表, 说明)。空列表 = 不用编。"""
    current = {ws: fingerprint(project_root, ws) for ws in WS_ROOTS}
    previous = last_fingerprints(project_root)
    if not previous:
        return list(_ORDER), "没有历史指纹（首次发版或清单已清理），按全量处理"

    changed = [ws for ws in _ORDER if previous.get(ws) != current[ws]]
    if not changed:
        return [], "无改动"

    targets: list[str] = []
    for ws in changed:
        for dep in _DEPENDENTS.get(ws, (ws,)):
            if dep not in targets:
                targets.append(dep)
    targets.sort(key=_ORDER.index)
    return targets, "、".join(changed) + " 有改动"
