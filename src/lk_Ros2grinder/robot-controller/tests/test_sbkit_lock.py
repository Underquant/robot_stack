"""SbRos2grinder must package the exact Common wheel pinned in common.lock.json."""

from __future__ import annotations

import hashlib
import json
from pathlib import Path

import pytest

from deploy.installer.sbkit_lock import (
    SbkitLockError,
    resolve_locked_sbkit_wheel,
)


def _fixture(tmp_path: Path) -> tuple[Path, Path, Path]:
    sbros = tmp_path / "SbRos2grinder"
    controller = sbros / "robot-controller"
    wheel_dir = tmp_path / "Common" / "python"
    controller.mkdir(parents=True)
    wheel_dir.mkdir(parents=True)
    wheel = wheel_dir / "subei_sbkit-1.2.3-py3-none-any.whl"
    wheel.write_bytes(b"locked wheel")
    digest = hashlib.sha256(wheel.read_bytes()).hexdigest()
    lock = {
        "version": "1.2.3",
        "wheel": "../Common/python/" + wheel.name,
        "sha256": digest,
    }
    (sbros / "common.lock.json").write_text(
        json.dumps(lock),
        encoding="utf-8",
    )
    (controller / "requirements.txt").write_text(
        "subei-sbkit==1.2.3\n",
        encoding="utf-8",
    )
    return controller, lock["wheel"], wheel


def test_locked_wheel_wins_over_newer_unlocked_wheels(tmp_path: Path):
    controller, _, locked = _fixture(tmp_path)
    newer = locked.with_name("subei_sbkit-9.9.9-py3-none-any.whl")
    newer.write_bytes(b"newer but not locked")

    resolved, version = resolve_locked_sbkit_wheel(controller)

    assert Path(resolved) == locked.resolve()
    assert version == "1.2.3"


def test_rebuilt_wheel_with_wrong_hash_is_rejected(tmp_path: Path):
    controller, _, locked = _fixture(tmp_path)
    locked.write_bytes(b"rebuilt with different bytes")

    with pytest.raises(SbkitLockError, match="SHA256"):
        resolve_locked_sbkit_wheel(controller)


def test_runtime_requirement_must_match_lock_version(tmp_path: Path):
    controller, _, _ = _fixture(tmp_path)
    (controller / "requirements.txt").write_text(
        "subei-sbkit==1.2.4\n",
        encoding="utf-8",
    )

    with pytest.raises(SbkitLockError, match="requirements.txt"):
        resolve_locked_sbkit_wheel(controller)
