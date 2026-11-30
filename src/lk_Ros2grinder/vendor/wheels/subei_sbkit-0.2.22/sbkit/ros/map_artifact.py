"""Validation and manifest generation for ROS map artifacts.

The validator is read-only unless :func:`write_map_manifest` is called. It
checks map YAML semantics, validates the referenced PGM image and returns a
stable checksum over both files so App, backend, and ROS nodes can agree on the
same map identity.
"""

from __future__ import annotations

import hashlib
import math
import os
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import yaml

from ..common.io.json_io import atomic_write_json, read_json

MANIFEST_NAME = "map.artifact.json"
MANIFEST_SCHEMA_VERSION = 1
_VALID_MODES = {"trinary", "scale", "raw"}
_WHITESPACE = b" \t\r\n"


@dataclass(frozen=True)
class MapValidationIssue:
    code: str
    message: str
    path: str = ""

    def as_dict(self) -> dict[str, str]:
        return {
            "code": self.code,
            "message": self.message,
            "path": self.path,
        }


@dataclass(frozen=True)
class MapArtifact:
    name: str
    directory: str
    yaml_path: str
    image_path: str
    width: int
    height: int
    resolution: float
    origin: tuple[float, float, float]
    occupied_thresh: float
    free_thresh: float
    mode: str
    image_format: str
    yaml_sha256: str
    image_sha256: str
    artifact_sha256: str

    def as_dict(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "directory": self.directory,
            "yaml_path": self.yaml_path,
            "image_path": self.image_path,
            "width": self.width,
            "height": self.height,
            "resolution": self.resolution,
            "origin": list(self.origin),
            "occupied_thresh": self.occupied_thresh,
            "free_thresh": self.free_thresh,
            "mode": self.mode,
            "image_format": self.image_format,
            "yaml_sha256": self.yaml_sha256,
            "image_sha256": self.image_sha256,
            "artifact_sha256": self.artifact_sha256,
        }


@dataclass(frozen=True)
class MapValidationReport:
    valid: bool
    artifact: MapArtifact | None
    issues: tuple[MapValidationIssue, ...] = ()

    def as_dict(self) -> dict[str, Any]:
        return {
            "valid": self.valid,
            "artifact": self.artifact.as_dict() if self.artifact else None,
            "issues": [issue.as_dict() for issue in self.issues],
        }


class _IssueCollector:
    def __init__(self) -> None:
        self.items: list[MapValidationIssue] = []

    def add(self, code: str, message: str, path: str | os.PathLike[str] = "") -> None:
        self.items.append(MapValidationIssue(code, message, str(path or "")))


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _artifact_sha256(yaml_path: Path, image_path: Path) -> str:
    digest = hashlib.sha256()
    digest.update(yaml_path.name.encode("utf-8"))
    digest.update(b"\0")
    digest.update(yaml_path.read_bytes())
    digest.update(b"\0")
    digest.update(image_path.name.encode("utf-8"))
    digest.update(b"\0")
    digest.update(image_path.read_bytes())
    return digest.hexdigest()


def _read_token(data: bytes, position: int) -> tuple[bytes, int]:
    length = len(data)
    while position < length:
        byte = data[position:position + 1]
        if byte == b"#":
            newline = data.find(b"\n", position)
            position = length if newline < 0 else newline + 1
        elif byte in b" \t\r\n":
            position += 1
        else:
            break
    start = position
    while position < length and data[position:position + 1] not in b" \t\r\n#":
        position += 1
    return data[start:position], position


def _parse_pgm(path: Path) -> tuple[str, int, int, int]:
    data = path.read_bytes()
    magic, position = _read_token(data, 0)
    if magic not in {b"P2", b"P5"}:
        raise ValueError("PGM magic must be P2 or P5")
    width_raw, position = _read_token(data, position)
    height_raw, position = _read_token(data, position)
    maxval_raw, position = _read_token(data, position)
    try:
        width = int(width_raw)
        height = int(height_raw)
        maxval = int(maxval_raw)
    except ValueError as exc:
        raise ValueError("PGM header contains a non-integer value") from exc
    if width <= 0 or height <= 0:
        raise ValueError("PGM width and height must be positive")
    if not 1 <= maxval <= 65535:
        raise ValueError("PGM maxval must be between 1 and 65535")

    if magic == b"P5":
        if position < len(data) and data[position:position + 1] == b"\r":
            position += 1
        if position < len(data) and data[position:position + 1] == b"\n":
            position += 1
        elif position < len(data) and data[position:position + 1] in b" \t":
            position += 1
        pixels = data[position:]
        expected = width * height * (1 if maxval < 256 else 2)
        if len(pixels) < expected:
            raise ValueError(
                f"PGM pixel data truncated: expected {expected}, got {len(pixels)}"
            )
        trailing = pixels[expected:]
        if trailing and trailing.strip(_WHITESPACE):
            raise ValueError(f"PGM has {len(trailing)} unexpected trailing bytes")
    else:
        parts = data[position:].split()
        if len(parts) != width * height:
            raise ValueError(
                f"P2 pixel count mismatch: expected {width * height}, got {len(parts)}"
            )
        try:
            values = [int(value) for value in parts]
        except ValueError as exc:
            raise ValueError("P2 contains a non-integer pixel") from exc
        if any(value < 0 or value > maxval for value in values):
            raise ValueError("P2 pixel value outside maxval")
    return magic.decode("ascii"), width, height, maxval


def _finite_number(value: Any) -> float | None:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def validate_map_artifact(
    source: str | os.PathLike[str],
    *,
    max_pixels: int = 20_000_000,
    allow_external_image: bool = False,
) -> MapValidationReport:
    """Validate ``map.yaml`` plus its referenced PGM image."""

    if max_pixels <= 0:
        raise ValueError("max_pixels must be > 0")
    root = Path(source).expanduser()
    yaml_path = root / "map.yaml" if root.is_dir() else root
    directory = yaml_path.parent
    issues = _IssueCollector()

    if not yaml_path.is_file():
        issues.add("yaml_missing", "map YAML does not exist", yaml_path)
        return MapValidationReport(False, None, tuple(issues.items))

    try:
        metadata = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))
    except (OSError, UnicodeError, yaml.YAMLError) as exc:
        issues.add("yaml_invalid", f"cannot parse map YAML: {exc}", yaml_path)
        return MapValidationReport(False, None, tuple(issues.items))
    if not isinstance(metadata, Mapping):
        issues.add("yaml_invalid", "map YAML root must be a mapping", yaml_path)
        return MapValidationReport(False, None, tuple(issues.items))

    image_raw = metadata.get("image")
    if not isinstance(image_raw, str) or not image_raw.strip():
        issues.add("image_missing", "image must be a non-empty path", yaml_path)
        image_path = directory / "__missing__.pgm"
    else:
        image_path = Path(image_raw)
        if not image_path.is_absolute():
            image_path = directory / image_path
    image_path = image_path.resolve()
    directory_resolved = directory.resolve()
    if not allow_external_image:
        try:
            image_path.relative_to(directory_resolved)
        except ValueError:
            issues.add(
                "image_external",
                "image path escapes the map directory",
                image_path,
            )
    if not image_path.is_file():
        issues.add("image_missing", "map image does not exist", image_path)

    resolution = _finite_number(metadata.get("resolution", 0.05))
    if resolution is None or resolution <= 0:
        issues.add("resolution_invalid", "resolution must be finite and > 0", yaml_path)

    origin_raw = metadata.get("origin")
    origin: tuple[float, float, float] | None = None
    if not isinstance(origin_raw, (list, tuple)) or len(origin_raw) != 3:
        issues.add("origin_invalid", "origin must contain [x, y, theta]", yaml_path)
    else:
        origin_values = tuple(_finite_number(value) for value in origin_raw)
        if any(value is None for value in origin_values):
            issues.add("origin_invalid", "origin values must be finite", yaml_path)
        else:
            origin = origin_values  # type: ignore[assignment]

    occupied = _finite_number(metadata.get("occupied_thresh", 0.65))
    free = _finite_number(metadata.get("free_thresh", 0.196))
    if occupied is None or not 0 <= occupied <= 1:
        issues.add("occupied_thresh_invalid", "occupied_thresh must be in [0, 1]", yaml_path)
    if free is None or not 0 <= free <= 1:
        issues.add("free_thresh_invalid", "free_thresh must be in [0, 1]", yaml_path)
    if occupied is not None and free is not None and free >= occupied:
        issues.add("thresholds_invalid", "free_thresh must be below occupied_thresh", yaml_path)

    mode = str(metadata.get("mode", "trinary")).strip().lower()
    if mode not in _VALID_MODES:
        issues.add("mode_invalid", f"unsupported mode: {mode}", yaml_path)

    width = height = 0
    image_format = ""
    if image_path.is_file():
        try:
            image_format, width, height, _ = _parse_pgm(image_path)
        except (OSError, ValueError) as exc:
            issues.add("image_invalid", str(exc), image_path)
        if width and height and width * height > max_pixels:
            issues.add(
                "image_too_large",
                f"map has {width * height} pixels, limit is {max_pixels}",
                image_path,
            )

    if issues.items:
        return MapValidationReport(False, None, tuple(issues.items))

    yaml_hash = _sha256_file(yaml_path)
    image_hash = _sha256_file(image_path)
    artifact = MapArtifact(
        name=directory.name,
        directory=str(directory_resolved),
        yaml_path=str(yaml_path.resolve()),
        image_path=str(image_path),
        width=width,
        height=height,
        resolution=float(resolution),
        origin=origin,  # type: ignore[arg-type]
        occupied_thresh=float(occupied),
        free_thresh=float(free),
        mode=mode,
        image_format=image_format,
        yaml_sha256=yaml_hash,
        image_sha256=image_hash,
        artifact_sha256=_artifact_sha256(yaml_path, image_path),
    )
    return MapValidationReport(True, artifact)


def write_map_manifest(
    report: MapValidationReport,
    path: str | os.PathLike[str] | None = None,
) -> str:
    """Atomically persist a validated artifact manifest."""

    if not report.valid or report.artifact is None:
        raise ValueError("cannot write a manifest for an invalid map artifact")
    artifact = report.artifact
    target = Path(path) if path is not None else Path(artifact.directory) / MANIFEST_NAME
    payload = {
        "schema_version": MANIFEST_SCHEMA_VERSION,
        "artifact": artifact.as_dict(),
    }
    atomic_write_json(str(target), payload, indent=2)
    return str(target)


def read_map_manifest(path: str | os.PathLike[str]) -> dict[str, Any] | None:
    """Read a map manifest, returning ``None`` for missing or malformed data."""

    data = read_json(str(path), None)
    return dict(data) if isinstance(data, Mapping) else None


def manifest_matches(
    report: MapValidationReport,
    manifest: Mapping[str, Any] | None,
) -> bool:
    """Return whether a manifest describes the same validated artifact."""

    if not report.valid or report.artifact is None or not isinstance(manifest, Mapping):
        return False
    if int(manifest.get("schema_version") or 0) != MANIFEST_SCHEMA_VERSION:
        return False
    artifact = manifest.get("artifact")
    if not isinstance(artifact, Mapping):
        return False
    return str(artifact.get("artifact_sha256") or "") == report.artifact.artifact_sha256


__all__ = [
    "MANIFEST_NAME",
    "MANIFEST_SCHEMA_VERSION",
    "MapArtifact",
    "MapValidationIssue",
    "MapValidationReport",
    "manifest_matches",
    "read_map_manifest",
    "validate_map_artifact",
    "write_map_manifest",
]
