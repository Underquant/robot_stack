"""Reproducible Common/application version lock generation."""

from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
from typing import Iterable, Mapping

from ..io.json_io import atomic_write_json

LOCK_SCHEMA_VERSION = 1
_SKIP_DIRS = {
    ".git",
    ".gradle",
    ".idea",
    ".kotlin",
    ".pytest_cache",
    "__pycache__",
    "build",
    "dist",
    "node_modules",
}
_SKIP_SUFFIXES = {".pyc", ".pyo"}


def sha256_file(path: str | os.PathLike[str]) -> str:
    source = Path(path)
    digest = hashlib.sha256()
    with source.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _tree_files(root: Path) -> Iterable[Path]:
    for current, dirs, files in os.walk(root):
        dirs[:] = sorted(
            name for name in dirs
            if name not in _SKIP_DIRS and not name.endswith(".egg-info")
        )
        for name in sorted(files):
            path = Path(current, name)
            if path.suffix.lower() in _SKIP_SUFFIXES:
                continue
            yield path


def sha256_tree(root: str | os.PathLike[str]) -> dict:
    """Hash relative paths and bytes without depending on mtimes."""
    base = Path(root).resolve()
    if not base.exists():
        raise FileNotFoundError(str(base))
    if base.is_file():
        return {
            "path": str(base),
            "sha256": sha256_file(base),
            "file_count": 1,
        }

    digest = hashlib.sha256()
    file_count = 0
    for path in _tree_files(base):
        relative = path.relative_to(base).as_posix().encode("utf-8")
        digest.update(relative)
        digest.update(b"\0")
        digest.update(sha256_file(path).encode("ascii"))
        digest.update(b"\n")
        file_count += 1
    return {
        "path": str(base),
        "sha256": digest.hexdigest(),
        "file_count": file_count,
    }


def build_version_lock(
    *,
    version: str,
    wheel: str | os.PathLike[str] | None = None,
    artifacts: Mapping[str, str | os.PathLike[str]] | None = None,
) -> dict:
    """Build a stable lock document for a wheel and named source trees."""
    lock = {
        "schema_version": LOCK_SCHEMA_VERSION,
        "package": "subei-sbkit",
        "version": str(version),
        "wheel": None,
        "artifacts": {
            str(name): sha256_tree(path)
            for name, path in sorted((artifacts or {}).items())
        },
    }
    if wheel:
        wheel_path = Path(wheel).resolve()
        lock["wheel"] = {
            "path": str(wheel_path),
            "sha256": sha256_file(wheel_path),
            "size_bytes": wheel_path.stat().st_size,
        }
    return lock


def write_version_lock(
    lock: Mapping,
    path: str | os.PathLike[str],
) -> None:
    atomic_write_json(str(path), dict(lock))


def check_version_lock(
    lock: Mapping,
    *,
    wheel: str | os.PathLike[str] | None = None,
    artifacts: Mapping[str, str | os.PathLike[str]] | None = None,
) -> dict:
    """Compare a lock with current artifacts and return structured drift."""
    expected_wheel = lock.get("wheel") or {}
    issues = []
    if wheel and expected_wheel:
        current = sha256_file(wheel)
        if current != expected_wheel.get("sha256"):
            issues.append({
                "artifact": "wheel",
                "expected": expected_wheel.get("sha256"),
                "actual": current,
            })

    expected_artifacts = lock.get("artifacts") or {}
    for name, path in sorted((artifacts or {}).items()):
        expected = expected_artifacts.get(str(name))
        if not isinstance(expected, Mapping):
            issues.append({
                "artifact": str(name),
                "expected": None,
                "actual": "missing from lock",
            })
            continue
        current = sha256_tree(path)
        if current["sha256"] != expected.get("sha256"):
            issues.append({
                "artifact": str(name),
                "expected": expected.get("sha256"),
                "actual": current["sha256"],
            })
    return {"ok": not issues, "issues": issues}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--version", required=True)
    parser.add_argument("--wheel")
    parser.add_argument(
        "--dir",
        action="append",
        default=[],
        metavar="NAME=PATH",
        help="named source tree to hash; repeatable",
    )
    parser.add_argument("--output", required=True)
    args = parser.parse_args(argv)

    artifacts = {}
    for item in args.dir:
        name, separator, path = item.partition("=")
        if not separator or not name.strip() or not path.strip():
            parser.error(f"--dir must be NAME=PATH: {item!r}")
        artifacts[name.strip()] = path.strip()
    lock = build_version_lock(
        version=args.version,
        wheel=args.wheel,
        artifacts=artifacts,
    )
    write_version_lock(lock, args.output)
    print(json.dumps(lock, ensure_ascii=False, indent=2))
    return 0


__all__ = [
    "LOCK_SCHEMA_VERSION",
    "build_version_lock",
    "check_version_lock",
    "sha256_file",
    "sha256_tree",
    "write_version_lock",
]


if __name__ == "__main__":
    raise SystemExit(main())
