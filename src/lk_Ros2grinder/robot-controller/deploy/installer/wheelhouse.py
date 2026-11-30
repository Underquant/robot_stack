"""Offline wheelhouse validation shared by packaging tools.

The target is Ubuntu 22.04 / Python 3.10 / aarch64. A wheelhouse must contain
one version per distribution: pip can technically pick the newest from
duplicates, but stale copies make builds non-reproducible and can silently
switch transitive dependency versions between packages.
"""

from __future__ import annotations

import os
import re
import zipfile
from collections import defaultdict
from email import policy
from email.parser import BytesParser
from pathlib import Path


class WheelhouseError(ValueError):
    """Raised when an offline wheelhouse is empty, corrupt, or ambiguous."""


def canonicalize_distribution_name(name: str) -> str:
    return re.sub(r"[-_.]+", "-", name).lower()


def wheel_files(directory: str | os.PathLike[str]) -> list[Path]:
    root = Path(directory)
    if not root.is_dir():
        return []
    return sorted(p for p in root.iterdir() if p.is_file() and p.suffix == ".whl")


def _read_metadata(wheel: Path) -> tuple[str, str]:
    try:
        with zipfile.ZipFile(wheel) as archive:
            metadata_name = next(
                (name for name in archive.namelist() if name.endswith(".dist-info/METADATA")),
                None,
            )
            if not metadata_name:
                raise WheelhouseError("缺少 .dist-info/METADATA")
            message = BytesParser(policy=policy.compat32).parsebytes(
                archive.read(metadata_name)
            )
    except (OSError, zipfile.BadZipFile, KeyError) as exc:
        raise WheelhouseError(f"wheel 无法读取: {exc}") from exc

    name = message.get("Name", "").strip()
    version = message.get("Version", "").strip()
    if not name or not version:
        raise WheelhouseError("METADATA 缺少 Name 或 Version")
    return name, version


def _validate_platform_tag(wheel: Path) -> None:
    stem_parts = wheel.stem.rsplit("-", 3)
    if len(stem_parts) != 4:
        raise WheelhouseError("wheel 文件名不符合 PEP 427")
    platform_tag = stem_parts[-1]
    if platform_tag.endswith("any"):
        return
    if "aarch64" not in platform_tag and "arm64" not in platform_tag:
        raise WheelhouseError(f"目标平台不是 aarch64: {platform_tag}")


def validate_wheelhouse(directory: str | os.PathLike[str]) -> list[str]:
    """Validate every wheel and reject duplicate distribution names.

    Returns sorted wheel filenames so callers can copy exactly the validated
    set. The function is read-only.
    """

    wheels = wheel_files(directory)
    if not wheels:
        raise WheelhouseError(f"wheel 目录为空: {directory}")

    errors: list[str] = []
    distributions: dict[str, list[tuple[str, str]]] = defaultdict(list)
    for wheel in wheels:
        try:
            _validate_platform_tag(wheel)
            name, version = _read_metadata(wheel)
            distributions[canonicalize_distribution_name(name)].append(
                (version, wheel.name)
            )
        except WheelhouseError as exc:
            errors.append(f"{wheel.name}: {exc}")

    for canonical_name, versions in sorted(distributions.items()):
        if len(versions) > 1:
            details = ", ".join(f"{version} ({filename})" for version, filename in versions)
            errors.append(f"{canonical_name} 存在多个版本: {details}")

    if errors:
        raise WheelhouseError("\n".join(errors))
    return [wheel.name for wheel in wheels]
