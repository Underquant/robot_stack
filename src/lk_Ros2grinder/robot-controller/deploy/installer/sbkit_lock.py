"""Resolve the exact subei-sbkit wheel pinned by SbRos2grinder/common.lock.json."""

from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path


class SbkitLockError(ValueError):
    """Raised when the Common lock is missing, stale, or does not match."""


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _read_runtime_pin(project_root: Path) -> str:
    requirements = project_root / "requirements.txt"
    try:
        lines = requirements.read_text(encoding="utf-8-sig").splitlines()
    except OSError as exc:
        raise SbkitLockError(f"无法读取 {requirements}: {exc}") from exc
    for line in lines:
        value = line.split("#", 1)[0].strip()
        if value.lower().startswith("subei-sbkit=="):
            return value.split("==", 1)[1].strip()
    raise SbkitLockError(f"{requirements} 未固定 subei-sbkit 版本")


def resolve_locked_sbkit_wheel(
    project_root: str | os.PathLike[str],
    explicit: str = "",
) -> tuple[str, str]:
    """Return ``(wheel_path, locked_version)`` and reject every mismatch.

    ``project_root`` is SbRos2grinder/robot-controller. The lock lives one level
    above it at SbRos2grinder/common.lock.json.
    An explicit wheel is accepted only when it has the locked SHA256.
    """

    controller = Path(project_root).resolve()
    sbros_root = controller.parent
    lock_path = sbros_root / "common.lock.json"
    try:
        lock = json.loads(lock_path.read_text(encoding="utf-8-sig"))
    except OSError as exc:
        raise SbkitLockError(f"无法读取 Common 锁文件 {lock_path}: {exc}") from exc
    except json.JSONDecodeError as exc:
        raise SbkitLockError(f"Common 锁文件不是合法 JSON: {exc}") from exc
    if not isinstance(lock, dict):
        raise SbkitLockError("Common 锁文件根节点必须是对象")

    version = str(lock.get("version") or "").strip()
    wheel_value = str(lock.get("wheel") or "").strip()
    expected_hash = str(lock.get("sha256") or "").strip().lower()
    if not version or not wheel_value or not expected_hash:
        raise SbkitLockError("common.lock.json 必须包含 version / wheel / sha256")

    runtime_pin = _read_runtime_pin(controller)
    if runtime_pin != version:
        raise SbkitLockError(
            f"requirements.txt 固定 {runtime_pin}，"
            f"common.lock.json 固定 {version}"
        )

    locked_wheel = (sbros_root / wheel_value).resolve()
    candidate = Path(explicit).resolve() if explicit.strip() else locked_wheel
    if candidate.suffix != ".whl" or not candidate.is_file():
        raise SbkitLockError(f"找不到锁定的 subei-sbkit wheel: {candidate}")

    actual_hash = _sha256_file(candidate)
    if actual_hash != expected_hash:
        raise SbkitLockError(
            f"subei-sbkit wheel SHA256 不匹配: {candidate} "
            f"(expected {expected_hash}, got {actual_hash})"
        )
    return str(candidate), version
