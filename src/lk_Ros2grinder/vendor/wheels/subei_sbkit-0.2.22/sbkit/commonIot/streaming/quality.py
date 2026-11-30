"""Adaptive video quality policy extracted from the WebRTC push implementation."""

from __future__ import annotations

import threading
from dataclasses import dataclass, replace


@dataclass(frozen=True)
class VideoProfile:
    width: int
    height: int
    fps: int
    min_bitrate_bps: int
    max_bitrate_bps: int
    upgrade_bandwidth_mbps: float


DEFAULT_VIDEO_PROFILES = (
    VideoProfile(1920, 1080, 30, 3_145_728, 5_242_880, 5.0),
    VideoProfile(1280, 720, 30, 3_145_728, 5_242_880, 5.0),
    VideoProfile(640, 480, 30, 1_048_576, 3_145_728, 3.0),
    VideoProfile(352, 288, 30, 524_288, 1_048_576, 1.2),
)


@dataclass(frozen=True)
class StreamMetrics:
    available_outgoing_mbps: float
    fraction_lost: float = 0.0
    jitter_seconds: float = 0.0
    round_trip_seconds: float = 0.0


@dataclass(frozen=True)
class QualityDecision:
    profile: VideoProfile
    changed: bool
    reason: str
    previous: VideoProfile | None = None


class AdaptiveVideoQuality:
    """Stable quality ladder driven by bandwidth, loss and jitter.

    The policy intentionally requires consecutive observations before changing
    format, preventing transient network spikes from causing visible flapping.
    """

    def __init__(
        self,
        profiles: tuple[VideoProfile, ...] = DEFAULT_VIDEO_PROFILES,
        *,
        start_height: int = 720,
        max_height: int = 720,
        loss_threshold: float = 0.001,
        loss_frames: int = 2,
        jitter_threshold: float = 0.015,
        jitter_frames: int = 2,
        upgrade_frames: int = 4,
    ) -> None:
        ordered = tuple(profiles)
        if not ordered or any(
            left.height <= right.height
            for left, right in zip(ordered, ordered[1:])
        ):
            raise ValueError("profiles must be non-empty and ordered high to low")
        self._profiles = ordered
        self._max_height = max_height
        self._loss_threshold = loss_threshold
        self._loss_frames = max(1, loss_frames)
        self._jitter_threshold = jitter_threshold
        self._jitter_frames = max(1, jitter_frames)
        self._upgrade_frames = max(1, upgrade_frames)
        self._lock = threading.Lock()
        self._index = self._index_for_height(start_height)
        self._loss_count = 0
        self._jitter_count = 0
        self._upgrade_count = 0

    def _index_for_height(self, height: int) -> int:
        for index, profile in enumerate(self._profiles):
            if profile.height <= height:
                return index
        return len(self._profiles) - 1

    @property
    def profile(self) -> VideoProfile:
        with self._lock:
            return self._profiles[self._index]

    def reset(self, height: int | None = None) -> None:
        with self._lock:
            if height is not None:
                self._index = self._index_for_height(height)
            self._loss_count = 0
            self._jitter_count = 0
            self._upgrade_count = 0

    def observe(self, metrics: StreamMetrics) -> QualityDecision:
        with self._lock:
            current = self._profiles[self._index]

            if metrics.fraction_lost > self._loss_threshold:
                self._loss_count += 1
            else:
                self._loss_count = 0

            if metrics.jitter_seconds > self._jitter_threshold:
                self._jitter_count += 1
            else:
                self._jitter_count = 0

            if self._loss_count > self._loss_frames:
                self._loss_count = 0
                self._upgrade_count = 0
                next_index = min(self._index + 1, len(self._profiles) - 1)
                if next_index != self._index:
                    self._index = next_index
                    return QualityDecision(
                        profile=self._profiles[self._index],
                        changed=True,
                        reason="packet_loss",
                        previous=current,
                    )

            if self._jitter_count > self._jitter_frames:
                self._jitter_count = 0
                next_fps = max(5, (current.fps // 2) if current.fps > 10 else current.fps - 1)
                if next_fps != current.fps:
                    updated = replace(current, fps=next_fps)
                    self._profiles = (
                        *self._profiles[: self._index],
                        updated,
                        *self._profiles[self._index + 1 :],
                    )
                    return QualityDecision(
                        profile=updated,
                        changed=True,
                        reason="jitter",
                        previous=current,
                    )

            if metrics.available_outgoing_mbps > current.upgrade_bandwidth_mbps:
                self._upgrade_count += 1
            else:
                self._upgrade_count = 0

            if self._upgrade_count > self._upgrade_frames:
                self._upgrade_count = 0
                previous = current
                if current.fps < 30:
                    updated = replace(current, fps=min(30, current.fps + 5))
                    self._profiles = (
                        *self._profiles[: self._index],
                        updated,
                        *self._profiles[self._index + 1 :],
                    )
                    return QualityDecision(updated, True, "raise_fps", previous)
                if (
                    self._index > 0
                    and self._profiles[self._index - 1].height <= self._max_height
                ):
                    self._index -= 1
                    return QualityDecision(
                        self._profiles[self._index],
                        True,
                        "raise_resolution",
                        previous,
                    )

            return QualityDecision(current, False, "stable")


__all__ = [
    "AdaptiveVideoQuality",
    "DEFAULT_VIDEO_PROFILES",
    "QualityDecision",
    "StreamMetrics",
    "VideoProfile",
]
