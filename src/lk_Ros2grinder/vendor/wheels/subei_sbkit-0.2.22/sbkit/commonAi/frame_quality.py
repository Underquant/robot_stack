"""
取帧质量门 — 在识别/抓取前判定「这一帧能不能用」。

户外最常见的问题不是识别不准，而是用了坏帧：过曝、欠曝、运动模糊、镜头脏污。
与其换算法，不如先把坏帧挡在门外 —— 不合格就不抓取，重新取帧。

用法::

    from sbkit.commonAi import assess_frame_quality

    quality = assess_frame_quality(frame)
    if not quality.usable:
        continue                      # 重新取帧，不要用这一帧做抓取
    result = cam.recognize(frame)

依赖：opencv 与 numpy；两者都在 `subei-sbkit[vision]` extras 中。
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

from ..common import log


@dataclass(frozen=True)
class FrameQuality:
    """单帧质量评估结果。"""

    sharpness: float
    mean_luminance: float
    overexposed_ratio: float
    underexposed_ratio: float
    usable: bool
    reasons: tuple[str, ...]

    def as_dict(self) -> dict[str, Any]:
        return {
            "sharpness": self.sharpness,
            "mean_luminance": self.mean_luminance,
            "overexposed_ratio": self.overexposed_ratio,
            "underexposed_ratio": self.underexposed_ratio,
            "usable": self.usable,
            "reasons": list(self.reasons),
        }


def assess_frame_quality(
    frame: Any,
    *,
    min_sharpness: float = 50.0,
    min_luminance: float = 30.0,
    max_luminance: float = 225.0,
    max_overexposed_ratio: float = 0.05,
    max_underexposed_ratio: float = 0.50,
    overexposed_luminance: float = 200.0,
    underexposed_luminance: float = 55.0,
) -> FrameQuality:
    """
    评估单帧是否可用于识别/抓取

    Args:
        frame:                   灰度或 BGR 图像
        min_sharpness:           拉普拉斯方差下限，低于此值判定为模糊
        min_luminance:           平均亮度下限（0-255）
        max_luminance:           平均亮度上限（0-255）
        max_overexposed_ratio:   过曝（>=250）像素占比上限
        max_underexposed_ratio:  欠曝（<=5）像素占比上限
        overexposed_luminance:   判定过曝所需的整体亮度下限（避免把棋盘格、标记
                                 这类含大片白色的正常图案误判为过曝）
        underexposed_luminance:  判定欠曝所需的整体亮度上限
    """
    try:
        import cv2
        import numpy as np
    except ImportError as exc:  # pragma: no cover - 依赖缺失路径
        raise RuntimeError(
            "frame quality requires NumPy and OpenCV; install "
            "`subei-sbkit[vision]`"
        ) from exc

    if min_sharpness < 0 or min_luminance < 0 or max_luminance > 255.0:
        raise ValueError("quality thresholds are out of range")
    if min_luminance >= max_luminance:
        raise ValueError("min_luminance must be smaller than max_luminance")

    array = np.asarray(frame)
    if array.ndim == 2:
        gray = array
    elif array.ndim == 3 and array.shape[2] >= 3:
        gray = cv2.cvtColor(array[:, :, :3], cv2.COLOR_BGR2GRAY)
    else:
        raise ValueError("frame must be a grayscale or BGR image")

    sharpness = float(cv2.Laplacian(gray, cv2.CV_64F).var())
    mean_luminance = float(gray.mean())
    overexposed = float(np.mean(gray >= 250))
    underexposed = float(np.mean(gray <= 5))

    reasons: list[str] = []
    if sharpness < min_sharpness:
        reasons.append(f"blurry: sharpness {sharpness:.1f} < {min_sharpness:.1f}")
    if mean_luminance < min_luminance:
        reasons.append(f"too dark: luminance {mean_luminance:.1f} < {min_luminance:.1f}")
    if mean_luminance > max_luminance:
        reasons.append(f"too bright: luminance {mean_luminance:.1f} > {max_luminance:.1f}")
    if overexposed > max_overexposed_ratio and mean_luminance >= overexposed_luminance:
        reasons.append(
            f"overexposed: {overexposed:.1%} pixels and "
            f"luminance {mean_luminance:.1f} >= {overexposed_luminance:.1f}"
        )
    if underexposed > max_underexposed_ratio and mean_luminance <= underexposed_luminance:
        reasons.append(
            f"underexposed: {underexposed:.1%} pixels and "
            f"luminance {mean_luminance:.1f} <= {underexposed_luminance:.1f}"
        )

    quality = FrameQuality(
        sharpness=sharpness,
        mean_luminance=mean_luminance,
        overexposed_ratio=overexposed,
        underexposed_ratio=underexposed,
        usable=not reasons,
        reasons=tuple(reasons),
    )
    if not quality.usable:
        log("ai", "WARN", "帧质量不合格，建议重新取帧: " + "; ".join(reasons))
    return quality
