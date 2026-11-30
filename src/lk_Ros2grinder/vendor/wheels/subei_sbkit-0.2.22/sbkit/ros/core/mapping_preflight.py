"""Mapping sensor preflight without ROS dependencies.

The web process samples LiDAR/IMU messages and passes receipt/source times here.
Keeping the decision logic pure makes the thresholds testable on CI and usable
from the running robot node.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

MIN_LIDAR_HZ = 5.0
MIN_IMU_HZ = 50.0
MAX_SOURCE_SKEW_S = 0.25
MAX_LATEST_AGE_S = 0.50


@dataclass(frozen=True)
class SensorSummary:
    count: int
    hz: float
    max_gap_s: float
    backward_count: int
    latest_age_s: float
    latest_stamp: float

    def as_dict(self) -> dict[str, float | int]:
        return {
            "count": self.count,
            "hz": round(self.hz, 3),
            "max_gap_s": round(self.max_gap_s, 4),
            "backward_count": self.backward_count,
            "latest_age_s": round(self.latest_age_s, 4),
            "latest_stamp": round(self.latest_stamp, 6),
        }


def _summary(samples: list[tuple[float, float]], now: float) -> SensorSummary:
    if not samples:
        return SensorSummary(0, 0.0, math.inf, 0, math.inf, 0.0)
    samples = sorted(samples, key=lambda item: item[0])
    receipt = [item[0] for item in samples]
    stamps = [item[1] for item in samples]
    span = max(0.0, receipt[-1] - receipt[0])
    hz = (len(samples) - 1) / span if len(samples) > 1 and span > 0.0 else 0.0
    gaps = [b - a for a, b in zip(receipt, receipt[1:])]
    backward = sum(1 for a, b in zip(stamps, stamps[1:]) if b + 1e-6 < a)
    return SensorSummary(
        count=len(samples),
        hz=hz,
        max_gap_s=max(gaps, default=math.inf),
        backward_count=backward,
        latest_age_s=max(0.0, now - receipt[-1]),
        latest_stamp=stamps[-1],
    )


def assess_mapping_sensors(
    lidar_samples: list[tuple[float, float]],
    imu_samples: list[tuple[float, float]],
    now: float,
) -> dict:
    """Assess sampled ``(receipt_monotonic, header_stamp)`` sequences."""
    lidar = _summary(lidar_samples, now)
    imu = _summary(imu_samples, now)
    reasons: list[str] = []

    if lidar.count < 5 or lidar.hz < MIN_LIDAR_HZ:
        reasons.append(f"LiDAR频率异常 {lidar.hz:.1f}Hz (要求≥{MIN_LIDAR_HZ:.0f})")
    if imu.count < 25 or imu.hz < MIN_IMU_HZ:
        reasons.append(f"IMU频率异常 {imu.hz:.1f}Hz (要求≥{MIN_IMU_HZ:.0f})")
    if lidar.count and lidar.max_gap_s > max(0.50, 4.0 / max(lidar.hz, 1.0)):
        reasons.append(f"LiDAR最大断流 {lidar.max_gap_s:.2f}s")
    if imu.count and imu.max_gap_s > max(0.25, 5.0 / max(imu.hz, 1.0)):
        reasons.append(f"IMU最大断流 {imu.max_gap_s:.2f}s")
    if lidar.backward_count or imu.backward_count:
        reasons.append(
            f"传感器时间戳倒退 LiDAR={lidar.backward_count}, IMU={imu.backward_count}"
        )
    if lidar.latest_age_s > MAX_LATEST_AGE_S:
        reasons.append(f"LiDAR最新数据已过期 {lidar.latest_age_s:.2f}s")
    if imu.latest_age_s > MAX_LATEST_AGE_S:
        reasons.append(f"IMU最新数据已过期 {imu.latest_age_s:.2f}s")

    source_skew = abs(lidar.latest_stamp - imu.latest_stamp)
    if lidar.count and imu.count and source_skew > MAX_SOURCE_SKEW_S:
        reasons.append(f"LiDAR/IMU时间源相差 {source_skew:.3f}s")

    return {
        "ok": not reasons,
        "reason": "建图前传感器检查通过" if not reasons else "; ".join(reasons),
        "lidar": lidar.as_dict(),
        "imu": imu.as_dict(),
        "source_skew_s": round(source_skew, 4) if lidar.count and imu.count else None,
    }
