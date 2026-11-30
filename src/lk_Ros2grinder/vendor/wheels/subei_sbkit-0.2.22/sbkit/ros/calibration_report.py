"""Quality assessment and human-readable reports for camera/hand-eye data."""

from __future__ import annotations

import argparse
import html
import json
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping

import yaml

from ..common.io.json_io import atomic_write_text
from .calibration import (
    CameraIntrinsics,
    HandEyeCalibration,
    load_calibration,
)


@dataclass(frozen=True)
class CalibrationQualityPolicy:
    min_samples: int = 10
    max_rotation_rmse_deg: float = 0.5
    max_translation_rmse_m: float = 0.005

    def __post_init__(self) -> None:
        if self.min_samples < 1:
            raise ValueError("min_samples must be >= 1")
        if self.max_rotation_rmse_deg <= 0:
            raise ValueError("max_rotation_rmse_deg must be > 0")
        if self.max_translation_rmse_m <= 0:
            raise ValueError("max_translation_rmse_m must be > 0")


@dataclass(frozen=True)
class CalibrationQualityReport:
    ok: bool
    status: str
    issues: tuple[str, ...]
    warnings: tuple[str, ...]
    intrinsics: CameraIntrinsics | None
    hand_eye: HandEyeCalibration | None
    policy: CalibrationQualityPolicy

    def as_dict(self) -> dict[str, Any]:
        return {
            "schema_version": 1,
            "ok": self.ok,
            "status": self.status,
            "issues": list(self.issues),
            "warnings": list(self.warnings),
            "policy": {
                "min_samples": self.policy.min_samples,
                "max_rotation_rmse_deg": self.policy.max_rotation_rmse_deg,
                "max_translation_rmse_m": self.policy.max_translation_rmse_m,
            },
            "intrinsics": (
                self.intrinsics.as_dict() if self.intrinsics else None
            ),
            "hand_eye": self.hand_eye.as_dict() if self.hand_eye else None,
        }


def assess_calibration(
    *,
    hand_eye: HandEyeCalibration | None = None,
    intrinsics: CameraIntrinsics | None = None,
    policy: CalibrationQualityPolicy | None = None,
) -> CalibrationQualityReport:
    """Evaluate calibration completeness and residual quality."""
    policy = policy or CalibrationQualityPolicy()
    if hand_eye is None and intrinsics is None:
        raise ValueError("at least one calibration result is required")
    if intrinsics is None and hand_eye is not None:
        intrinsics = hand_eye.camera
    issues: list[str] = []
    warnings: list[str] = []

    if hand_eye is not None:
        if hand_eye.sample_count < policy.min_samples:
            issues.append(
                f"sample count {hand_eye.sample_count} is below "
                f"{policy.min_samples}"
            )
        if hand_eye.rotation_rmse_deg is None:
            warnings.append("rotation RMSE is not available")
        elif hand_eye.rotation_rmse_deg > policy.max_rotation_rmse_deg:
            issues.append(
                f"rotation RMSE {hand_eye.rotation_rmse_deg:.6g} deg exceeds "
                f"{policy.max_rotation_rmse_deg:g} deg"
            )
        if hand_eye.translation_rmse_m is None:
            warnings.append("translation RMSE is not available")
        elif hand_eye.translation_rmse_m > policy.max_translation_rmse_m:
            issues.append(
                f"translation RMSE {hand_eye.translation_rmse_m:.6g} m exceeds "
                f"{policy.max_translation_rmse_m:g} m"
            )
        if intrinsics is None:
            warnings.append("camera intrinsics are not attached")
        elif(
            intrinsics.width <= 0
            or intrinsics.height <= 0
            or intrinsics.fx <= 0
            or intrinsics.fy <= 0
        ):
            issues.append("camera intrinsics contain invalid dimensions/focal lengths")

    ok = not issues
    status = "pass" if ok and not warnings else ("warn" if ok else "fail")
    return CalibrationQualityReport(
        ok=ok,
        status=status,
        issues=tuple(issues),
        warnings=tuple(warnings),
        intrinsics=intrinsics,
        hand_eye=hand_eye,
        policy=policy,
    )


def _markdown(report: CalibrationQualityReport) -> str:
    data = report.as_dict()
    lines = [
        "# Calibration Quality Report",
        "",
        f"- Status: **{report.status}**",
        f"- Ready to deploy: **{'yes' if report.ok else 'no'}**",
    ]
    hand = data.get("hand_eye")
    if hand:
        lines.extend([
            f"- Mode: `{hand['mode']}`",
            f"- Frames: `{hand['camera_frame']}` -> "
            f"`{hand['reference_frame']}`",
            f"- Samples: {hand['sample_count']}",
            f"- Rotation RMSE: {hand['rotation_rmse_deg']} deg",
            f"- Translation RMSE: {hand['translation_rmse_m']} m",
        ])
    camera = data.get("intrinsics")
    if camera:
        lines.extend([
            f"- Image: {camera['width']} x {camera['height']}",
            f"- Intrinsics: fx={camera['fx']}, fy={camera['fy']}, "
            f"cx={camera['cx']}, cy={camera['cy']}",
            f"- Distortion: {camera['distortion_model']} "
            f"{camera['distortion']}",
        ])
    lines.extend(["", "## Issues", ""])
    lines.extend([f"- {item}" for item in report.issues] or ["- None"])
    lines.extend(["", "## Warnings", ""])
    lines.extend([f"- {item}" for item in report.warnings] or ["- None"])
    return "\n".join(lines) + "\n"


def _html(report: CalibrationQualityReport) -> str:
    data = report.as_dict()
    payload = html.escape(json.dumps(data, ensure_ascii=False, indent=2))
    status_color = {"pass": "#137333", "warn": "#b06000", "fail": "#b3261e"}[
        report.status
    ]
    issues = "".join(f"<li>{html.escape(item)}</li>" for item in report.issues)
    warnings = "".join(
        f"<li>{html.escape(item)}</li>" for item in report.warnings
    )
    return f"""<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8">
<title>Calibration Quality Report</title>
<style>
body{{font-family:Arial,sans-serif;max-width:960px;margin:40px auto;padding:0 20px}}
.status{{font-size:28px;font-weight:700;color:{status_color}}}
pre{{background:#f5f5f5;padding:16px;overflow:auto}}
</style></head><body>
<h1>Calibration Quality Report</h1>
<div class="status">{html.escape(report.status.upper())}</div>
<h2>Issues</h2><ul>{issues or '<li>None</li>'}</ul>
<h2>Warnings</h2><ul>{warnings or '<li>None</li>'}</ul>
<h2>Data</h2><pre>{payload}</pre>
</body></html>
"""


def write_calibration_report(
    report: CalibrationQualityReport,
    output: str | Path,
) -> None:
    path = Path(output)
    suffix = path.suffix.lower()
    if suffix == ".json":
        text = json.dumps(report.as_dict(), ensure_ascii=False, indent=2) + "\n"
    elif suffix in (".yaml", ".yml"):
        text = yaml.safe_dump(
            report.as_dict(), allow_unicode=True, sort_keys=False
        )
    elif suffix in (".md", ".markdown"):
        text = _markdown(report)
    elif suffix in (".html", ".htm"):
        text = _html(report)
    else:
        raise ValueError("report extension must be json/yaml/md/html")
    atomic_write_text(str(path), text)


def _load_camera(path: str) -> CameraIntrinsics:
    data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    if isinstance(data, Mapping) and "camera" in data:
        data = data["camera"]
    elif isinstance(data, Mapping) and "intrinsics" in data:
        data = data["intrinsics"]
    return CameraIntrinsics.from_mapping(data)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("calibration", nargs="?")
    parser.add_argument("--intrinsics")
    parser.add_argument("--output", required=True)
    parser.add_argument("--min-samples", type=int, default=10)
    parser.add_argument("--max-rotation-rmse-deg", type=float, default=0.5)
    parser.add_argument("--max-translation-rmse-m", type=float, default=0.005)
    args = parser.parse_args(argv)
    hand_eye = load_calibration(args.calibration) if args.calibration else None
    intrinsics = _load_camera(args.intrinsics) if args.intrinsics else None
    report = assess_calibration(
        hand_eye=hand_eye,
        intrinsics=intrinsics,
        policy=CalibrationQualityPolicy(
            min_samples=args.min_samples,
            max_rotation_rmse_deg=args.max_rotation_rmse_deg,
            max_translation_rmse_m=args.max_translation_rmse_m,
        ),
    )
    write_calibration_report(report, args.output)
    print(json.dumps(report.as_dict(), ensure_ascii=False, indent=2))
    return 0 if report.ok else 1


__all__ = [
    "CalibrationQualityPolicy",
    "CalibrationQualityReport",
    "assess_calibration",
    "write_calibration_report",
]


if __name__ == "__main__":
    raise SystemExit(main())
