"""相机图像标定工具（依赖 OpenCV，按需导入）。

本模块在 :mod:`sbkit.ros.calibration` 的相机模型之上，提供「图像级」标定能力。
所有 OpenCV / NumPy 导入都延迟到具体函数内部，因此无 OpenCV 时，其它纯 NumPy
能力（如 ``CameraIntrinsics``）仍可正常使用。

功能分区（详见下方 ``# ── N. ... ──`` 注释）：

1. 标定板规格：``ChessboardSpec`` / ``CharucoBoardSpec``，``draw()`` 生成可打印图。
2. 相机内参标定（针孔）：``calibrate_intrinsics_from_chessboard`` /
   ``calibrate_intrinsics_from_points`` / ``calibrate_intrinsics_from_charuco``
   （plumb-bob / rational_polynomial）。
3. 鱼眼标定：``calibrate_fisheye_from_chessboard`` / ``calibrate_fisheye_from_points``
   （equidistant / Kannala-Brandt）。
4. 目标位姿（PnP）：``target_pose_from_correspondences`` / ``target_pose_from_corners`` /
   ``detect_chessboard_target`` / ``detect_charuco_target``。
5. 单标记目标（ArUco / AprilTag）：``MarkerTargetSpec`` / ``detect_marker_corners`` /
   ``detect_marker_target``。
6. 手眼样本与多解算器：``build_hand_eye_sample`` / ``solve_hand_eye_opencv``
   （tsai / park / horaud / andreff / daniilidis）/ ``compare_hand_eye_methods`` /
   ``hand_eye_method_agreement``。
7. 去畸变与深度点云：``optimal_camera_matrix`` / ``undistort_image`` /
   ``depth_to_point_cloud`` / ``write_point_cloud_ply``。
8. 命令行入口：``main()``（``python -m sbkit.ros.camera_calibration``）。

标记检测需要 ``cv2.aruco``；AprilTag 家族还需 ``cv2.aruco.AprilTagDetector``
（opencv-contrib），缺失时给出明确报错。
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from .calibration import (
    EYE_IN_HAND,
    EYE_TO_HAND,
    HandEyeCalibration,
    HandEyeSample,
    CameraIntrinsics,
    RigidTransform4,
    hand_eye_residuals,
)

_HAND_EYE_MODES = {EYE_IN_HAND, EYE_TO_HAND}
_HAND_EYE_METHODS = {
    "tsai": "CALIB_HAND_EYE_TSAI",
    "park": "CALIB_HAND_EYE_PARK",
    "horaud": "CALIB_HAND_EYE_HORAUD",
    "andreff": "CALIB_HAND_EYE_ANDREFF",
    "daniilidis": "CALIB_HAND_EYE_DANIILIDIS",
}


def _cv_modules() -> tuple[Any, Any]:
    try:
        import cv2
        import numpy as np
    except ImportError as exc:
        raise RuntimeError(
            "camera-image calibration requires NumPy and OpenCV; install "
            "`subei-sbkit[calibration-images]`"
        ) from exc
    return cv2, np


# ── 1. 标定板规格 ──
@dataclass(frozen=True)
class ChessboardSpec:
    """Internal-corner count and physical square size."""

    columns: int
    rows: int
    square_size_m: float

    def __post_init__(self) -> None:
        if isinstance(self.columns, bool) or int(self.columns) != self.columns:
            raise ValueError("columns must be an integer")
        if isinstance(self.rows, bool) or int(self.rows) != self.rows:
            raise ValueError("rows must be an integer")
        object.__setattr__(self, "columns", int(self.columns))
        object.__setattr__(self, "rows", int(self.rows))
        if self.columns < 2 or self.rows < 2:
            raise ValueError("chessboard must have at least 2x2 internal corners")
        square_size = float(self.square_size_m)
        if not math.isfinite(square_size) or square_size <= 0:
            raise ValueError("square_size_m must be finite and > 0")
        object.__setattr__(self, "square_size_m", square_size)

    def object_points(self) -> Any:
        """Return board points in metres, row-major on the Z=0 board plane."""

        _, np = _cv_modules()
        points = np.zeros((self.columns * self.rows, 3), dtype=np.float32)
        for row in range(self.rows):
            for column in range(self.columns):
                points[row * self.columns + column, :2] = (
                    column * self.square_size_m,
                    row * self.square_size_m,
                )
        return points


@dataclass(frozen=True)
class CharucoBoardSpec:
    """ChArUco board geometry.

    ChArUco combines chessboard corners with ArUco markers: corners stay
    detectable under partial occlusion and at steep angles, which is common
    for outdoor and eye-in-hand captures.
    """

    columns: int
    rows: int
    square_size_m: float
    marker_size_m: float
    dictionary: str = "DICT_4X4_50"

    def __post_init__(self) -> None:
        for name in ("columns", "rows"):
            value = getattr(self, name)
            if isinstance(value, bool) or int(value) != value:
                raise ValueError(f"{name} must be an integer")
            object.__setattr__(self, name, int(value))
        if self.columns < 2 or self.rows < 2:
            raise ValueError("ChArUco board must be at least 2x2 squares")
        square = float(self.square_size_m)
        marker = float(self.marker_size_m)
        if not math.isfinite(square) or square <= 0:
            raise ValueError("square_size_m must be finite and > 0")
        if not math.isfinite(marker) or marker <= 0:
            raise ValueError("marker_size_m must be finite and > 0")
        if marker >= square:
            raise ValueError("marker_size_m must be smaller than square_size_m")
        object.__setattr__(self, "square_size_m", square)
        object.__setattr__(self, "marker_size_m", marker)
        object.__setattr__(
            self, "dictionary", _text_dictionary(self.dictionary)
        )

    def board(self) -> Any:
        """Build the OpenCV ``CharucoBoard`` object."""

        cv2, _ = _cv_modules()
        if not hasattr(cv2, "aruco"):
            raise RuntimeError("ChArUco support requires cv2.aruco")
        name = self.dictionary.upper()
        if not hasattr(cv2.aruco, name):
            raise ValueError(f"unknown ArUco dictionary: {self.dictionary}")
        dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, name))
        return cv2.aruco.CharucoBoard(
            (self.columns, self.rows),
            self.square_size_m,
            self.marker_size_m,
            dictionary,
        )

    def object_points(self) -> Any:
        """Board corner positions in metres, indexed by corner id."""

        _, np = _cv_modules()
        points = np.asarray(self.board().getChessboardCorners(), dtype=float)
        return points.reshape(-1, 3)

    def draw(self, size: tuple[int, int] = (1200, 900)) -> Any:
        """Render a printable board image (grayscale)."""

        return self.board().generateImage((int(size[0]), int(size[1])))


def _text_dictionary(value: Any) -> str:
    if not isinstance(value, str):
        raise ValueError("dictionary must be a string")
    name = value.strip()
    if not name:
        raise ValueError("dictionary must not be blank")
    return name


@dataclass(frozen=True)
class RejectedCalibrationImage:
    path: str
    reason: str


@dataclass(frozen=True)
class IntrinsicsCalibrationResult:
    camera: CameraIntrinsics
    rms_px: float
    accepted_images: int
    per_view_rms_px: tuple[float, ...]
    rejected_images: tuple[RejectedCalibrationImage, ...] = ()


@dataclass(frozen=True)
class TargetPoseObservation:
    target_to_camera: RigidTransform4
    reprojection_rmse_px: float
    image_path: str = ""


def _calibrate_camera(
    object_views: Sequence[Any],
    image_views: Sequence[Any],
    image_size: tuple[int, int],
    *,
    frame_id: str = "",
) -> tuple[CameraIntrinsics, float]:
    cv2, np = _cv_modules()
    if len(object_views) < 3 or len(object_views) != len(image_views):
        raise ValueError("intrinsics calibration requires at least 3 point views")
    width, height = image_size
    if width <= 0 or height <= 0:
        raise ValueError("image size must be positive")
    rms, matrix, distortion, _, _ = cv2.calibrateCamera(
        list(object_views),
        list(image_views),
        (int(width), int(height)),
        None,
        None,
    )
    matrix = np.asarray(matrix, dtype=float)
    coefficients = tuple(
        float(value) for value in np.asarray(distortion, dtype=float).reshape(-1)
    )
    if len(coefficients) not in {4, 5, 8}:
        coefficients = coefficients[:5]
    camera = CameraIntrinsics(
        width=int(width),
        height=int(height),
        fx=float(matrix[0, 0]),
        fy=float(matrix[1, 1]),
        cx=float(matrix[0, 2]),
        cy=float(matrix[1, 2]),
        distortion=coefficients,
        distortion_model=(
            "rational_polynomial" if len(coefficients) == 8 else "plumb_bob"
        ),
        frame_id=frame_id,
    )
    return camera, float(rms)


# ── 2. 相机内参标定（针孔：棋盘格 / 点）──
def calibrate_intrinsics_from_points(
    object_views: Sequence[Any],
    image_views: Sequence[Any],
    image_size: tuple[int, int],
    *,
    frame_id: str = "",
) -> IntrinsicsCalibrationResult:
    """Calibrate from already detected board corners.

    This lower-level entry is useful for synthetic tests and for applications
    that use a custom board detector.
    """

    cv2, np = _cv_modules()
    camera, rms = _calibrate_camera(
        object_views,
        image_views,
        image_size,
        frame_id=frame_id,
    )
    if len(image_views) < 4:
        per_view = (rms,) * len(image_views)
    else:
        per_view_values = cv2.calibrateCameraExtended(
            list(object_views),
            list(image_views),
            (int(image_size[0]), int(image_size[1])),
            None,
            None,
        )
        per_view_values = np.asarray(per_view_values[-1], dtype=float).reshape(-1)
        per_view = tuple(float(value) for value in per_view_values)
    return IntrinsicsCalibrationResult(
        camera=camera,
        rms_px=rms,
        accepted_images=len(image_views),
        per_view_rms_px=per_view,
    )


def _detect_corners(image: Any, board: ChessboardSpec) -> Any:
    cv2, _ = _cv_modules()
    pattern = (board.columns, board.rows)
    if hasattr(cv2, "findChessboardCornersSB"):
        found, corners = cv2.findChessboardCornersSB(
            image,
            pattern,
            flags=cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY,
        )
    else:
        found, corners = cv2.findChessboardCorners(
            image,
            pattern,
            flags=cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE,
        )
        if found:
            gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
            corners = cv2.cornerSubPix(
                gray,
                corners,
                (11, 11),
                (-1, -1),
                (
                    cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER,
                    30,
                    0.001,
                ),
            )
    return corners if found else None


def _read_image(path: Path, cv2: Any, np: Any) -> Any:
    # np.fromfile + imdecode handles non-ASCII paths on Windows, where
    # cv2.imread can fail even when the file exists.
    try:
        data = np.fromfile(str(path), dtype=np.uint8)
    except OSError:
        return None
    return cv2.imdecode(data, cv2.IMREAD_COLOR) if data.size else None


def collect_chessboard_views(
    image_paths: Sequence[str | Path],
    board: ChessboardSpec,
) -> tuple[list[Any], list[Any], tuple[int, int] | None, tuple[RejectedCalibrationImage, ...]]:
    """Detect the board in each image and expose the point views.

    Returns ``(object_views, image_views, image_size, rejected)`` so custom
    pipelines (fisheye, stereo, custom solvers) can reuse the detection step.
    """

    cv2, np = _cv_modules()
    object_template = board.object_points()
    object_views: list[Any] = []
    image_views: list[Any] = []
    rejected: list[RejectedCalibrationImage] = []
    image_size: tuple[int, int] | None = None
    for raw_path in image_paths:
        path = Path(raw_path)
        image = _read_image(path, cv2, np)
        if image is None:
            rejected.append(
                RejectedCalibrationImage(str(path), "image could not be read")
            )
            continue
        current_size = (int(image.shape[1]), int(image.shape[0]))
        if image_size is None:
            image_size = current_size
        elif current_size != image_size:
            rejected.append(
                RejectedCalibrationImage(
                    str(path),
                    f"image size {current_size} differs from {image_size}",
                )
            )
            continue
        corners = _detect_corners(image, board)
        if corners is None:
            rejected.append(
                RejectedCalibrationImage(str(path), "chessboard not detected")
            )
            continue
        object_views.append(object_template)
        image_views.append(np.asarray(corners, dtype=np.float32).reshape(-1, 2))
    return object_views, image_views, image_size, tuple(rejected)


def calibrate_intrinsics_from_chessboard(
    image_paths: Sequence[str | Path],
    board: ChessboardSpec,
    *,
    frame_id: str = "",
) -> IntrinsicsCalibrationResult:
    """Detect a chessboard in each image and estimate pinhole intrinsics."""

    object_views, image_views, image_size, rejected = collect_chessboard_views(
        image_paths, board
    )
    if image_size is None:
        raise ValueError("no readable calibration images")
    result = calibrate_intrinsics_from_points(
        object_views,
        image_views,
        image_size,
        frame_id=frame_id,
    )
    return IntrinsicsCalibrationResult(
        camera=result.camera,
        rms_px=result.rms_px,
        accepted_images=result.accepted_images,
        per_view_rms_px=result.per_view_rms_px,
        rejected_images=rejected,
    )


# ── 3. 鱼眼标定（equidistant / Kannala-Brandt）──
def calibrate_fisheye_from_chessboard(
    image_paths: Sequence[str | Path],
    board: ChessboardSpec,
    *,
    frame_id: str = "",
) -> IntrinsicsCalibrationResult:
    """Detect a chessboard in each image and fit the equidistant model."""

    object_views, image_views, image_size, rejected = collect_chessboard_views(
        image_paths, board
    )
    if image_size is None:
        raise ValueError("no readable calibration images")
    result = calibrate_fisheye_from_points(
        object_views,
        image_views,
        image_size,
        frame_id=frame_id,
    )
    return IntrinsicsCalibrationResult(
        camera=result.camera,
        rms_px=result.rms_px,
        accepted_images=result.accepted_images,
        per_view_rms_px=result.per_view_rms_px,
        rejected_images=rejected,
    )


# ── 4. 目标位姿（PnP）──
def target_pose_from_correspondences(
    object_points: Any,
    image_points: Any,
    camera: CameraIntrinsics,
    *,
    image_path: str = "",
) -> TargetPoseObservation:
    """Estimate a target pose from 3D-2D correspondences with solvePnP."""

    cv2, np = _cv_modules()
    object_points = np.asarray(object_points, dtype=float).reshape(-1, 3)
    image_points = np.asarray(image_points, dtype=float).reshape(-1, 2)
    if object_points.shape[0] != image_points.shape[0]:
        raise ValueError("object and image point counts must match")
    if object_points.shape[0] < 4:
        raise ValueError("at least 4 correspondences are required")
    matrix = np.asarray(camera.camera_matrix, dtype=float).reshape(3, 3)
    distortion = np.asarray(camera.distortion, dtype=float)
    solve_flag = getattr(cv2, "SOLVEPNP_IPPE", cv2.SOLVEPNP_ITERATIVE)
    success, rvec, tvec = cv2.solvePnP(
        object_points,
        image_points,
        matrix,
        distortion,
        flags=solve_flag,
    )
    if not success:
        raise ValueError("solvePnP did not find a target pose")
    rotation = cv2.Rodrigues(rvec)[0]
    target_to_camera = RigidTransform4(
        rotation=tuple(float(value) for value in rotation.reshape(-1)),
        translation=tuple(float(value) for value in tvec.reshape(-1)),
    )
    projected, _ = cv2.projectPoints(
        object_points,
        rvec,
        tvec,
        matrix,
        distortion,
    )
    projected = projected.reshape(-1, 2)
    error = projected - image_points
    rmse = math.sqrt(float(np.mean(np.sum(error * error, axis=1))))
    return TargetPoseObservation(
        target_to_camera=target_to_camera,
        reprojection_rmse_px=rmse,
        image_path=image_path,
    )


def target_pose_from_corners(
    board: ChessboardSpec,
    camera: CameraIntrinsics,
    corners: Any,
    *,
    image_path: str = "",
) -> TargetPoseObservation:
    """Estimate the chessboard pose in the camera frame with solvePnP."""

    _, np = _cv_modules()
    image_points = np.asarray(corners, dtype=np.float32).reshape(-1, 2)
    expected = board.columns * board.rows
    if image_points.shape != (expected, 2):
        raise ValueError(
            f"expected {expected} chessboard corners, got {len(image_points)}"
        )
    return target_pose_from_correspondences(
        board.object_points(), image_points, camera, image_path=image_path
    )


def detect_chessboard_target(
    image_path: str | Path,
    board: ChessboardSpec,
    camera: CameraIntrinsics,
) -> TargetPoseObservation:
    path = Path(image_path)
    cv2, np = _cv_modules()
    image = _read_image(path, cv2, np)
    if image is None:
        raise ValueError(f"image could not be read: {path}")
    corners = _detect_corners(image, board)
    if corners is None:
        raise ValueError(f"chessboard not detected: {path}")
    return target_pose_from_corners(
        board,
        camera,
        corners,
        image_path=str(path),
    )


def detect_charuco_corners(
    image: Any,
    board: CharucoBoardSpec,
) -> tuple[Any, Any] | None:
    """Detect ChArUco corners; returns ``(points, ids)`` or ``None``."""

    cv2, np = _cv_modules()
    detector = cv2.aruco.CharucoDetector(board.board())
    corners, ids, _, _ = detector.detectBoard(image)
    if corners is None or ids is None or len(ids) < 4:
        return None
    return (
        np.asarray(corners, dtype=float).reshape(-1, 2),
        np.asarray(ids, dtype=int).reshape(-1),
    )


def detect_charuco_target(
    image_path: str | Path,
    board: CharucoBoardSpec,
    camera: CameraIntrinsics,
) -> TargetPoseObservation:
    """Estimate the ChArUco board pose in the camera frame."""

    path = Path(image_path)
    cv2, np = _cv_modules()
    image = _read_image(path, cv2, np)
    if image is None:
        raise ValueError(f"image could not be read: {path}")
    detected = detect_charuco_corners(image, board)
    if detected is None:
        raise ValueError(f"ChArUco board not detected: {path}")
    image_points, ids = detected
    return target_pose_from_correspondences(
        board.object_points()[ids], image_points, camera, image_path=str(path)
    )


@dataclass(frozen=True)
# ── 5. 单标记目标（ArUco / AprilTag）──
class MarkerTargetSpec:
    """Single fiducial marker (ArUco, or AprilTag when available).

    A printed marker plus PnP is the cheapest reliable way to get a 6DoF
    grasp pose outdoors: unlike structured light or ToF it is not washed
    out by sunlight, and unlike learned detectors it does not drift with
    illumination changes.
    """

    marker_id: int
    marker_size_m: float
    dictionary: str = "DICT_4X4_50"
    family: str = ""

    def __post_init__(self) -> None:
        if isinstance(self.marker_id, bool) or int(self.marker_id) != self.marker_id:
            raise ValueError("marker_id must be an integer")
        object.__setattr__(self, "marker_id", int(self.marker_id))
        size = float(self.marker_size_m)
        if not math.isfinite(size) or size <= 0:
            raise ValueError("marker_size_m must be finite and > 0")
        object.__setattr__(self, "marker_size_m", size)
        object.__setattr__(self, "dictionary", _text_dictionary(self.dictionary))
        if not isinstance(self.family, str):
            raise ValueError("family must be a string")
        object.__setattr__(self, "family", self.family.strip())

    def object_points(self) -> Any:
        """Marker corners in the marker frame: centre origin, +Z out of plane."""

        _, np = _cv_modules()
        half = self.marker_size_m / 2.0
        return np.asarray(
            [
                [-half, half, 0.0],
                [half, half, 0.0],
                [half, -half, 0.0],
                [-half, -half, 0.0],
            ],
            dtype=float,
        )

    def draw(self, pixels: int = 400, *, border_ratio: float = 0.12) -> Any:
        """Render a printable marker with a white quiet zone."""

        cv2, np = _cv_modules()
        if self.family:
            raise RuntimeError(
                "AprilTag rendering requires cv2.aruco.AprilTagDetector"
            )
        name = self.dictionary.upper()
        if not hasattr(cv2.aruco, name):
            raise ValueError(f"unknown ArUco dictionary: {self.dictionary}")
        size = int(pixels)
        if size < 32:
            raise ValueError("pixels must be >= 32")
        inner = max(32, int(size * (1.0 - 2.0 * float(border_ratio))))
        dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, name))
        marker = cv2.aruco.generateImageMarker(dictionary, self.marker_id, inner)
        canvas = np.full((size, size), 255, dtype=np.uint8)
        offset = (size - inner) // 2
        canvas[offset:offset + inner, offset:offset + inner] = marker
        return canvas


def detect_marker_corners(
    image: Any,
    spec: MarkerTargetSpec,
) -> tuple[Any, int] | None:
    """Detect one marker; returns ``(corners, marker_id)`` or ``None``."""

    cv2, np = _cv_modules()
    if not hasattr(cv2, "aruco"):
        raise RuntimeError("marker detection requires cv2.aruco")
    if spec.family:
        if not hasattr(cv2.aruco, "AprilTagDetector"):
            raise RuntimeError(
                "AprilTag detection requires cv2.aruco.AprilTagDetector; "
                "install opencv-contrib-python or use an ArUco dictionary"
            )
        detector = cv2.aruco.AprilTagDetector(spec.family)
        corners, ids = detector.detect(image)
    else:
        name = spec.dictionary.upper()
        if not hasattr(cv2.aruco, name):
            raise ValueError(f"unknown ArUco dictionary: {spec.dictionary}")
        dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, name))
        corners, ids, _ = cv2.aruco.ArucoDetector(dictionary).detectMarkers(image)
    if corners is None or ids is None:
        return None
    ids = np.asarray(ids, dtype=int).reshape(-1)
    matches = [
        index for index, value in enumerate(ids) if int(value) == spec.marker_id
    ]
    if not matches:
        return None
    index = matches[0]
    points = np.asarray(corners[index], dtype=float).reshape(4, 2)
    return points, int(ids[index])


def detect_marker_target(
    image_path: str | Path,
    spec: MarkerTargetSpec,
    camera: CameraIntrinsics,
) -> TargetPoseObservation:
    """Estimate the pose of a single marker in the camera frame."""

    path = Path(image_path)
    cv2, np = _cv_modules()
    image = _read_image(path, cv2, np)
    if image is None:
        raise ValueError(f"image could not be read: {path}")
    detected = detect_marker_corners(image, spec)
    if detected is None:
        raise ValueError(f"marker {spec.marker_id} not detected: {path}")
    corners, _ = detected
    return target_pose_from_correspondences(
        spec.object_points(), corners, camera, image_path=str(path)
    )


def calibrate_intrinsics_from_charuco(
    image_paths: Sequence[str | Path],
    board: CharucoBoardSpec,
    *,
    frame_id: str = "",
    min_corners: int = 6,
) -> IntrinsicsCalibrationResult:
    """Detect a ChArUco board in each image and estimate pinhole intrinsics."""

    cv2, np = _cv_modules()
    minimum = int(min_corners)
    if minimum < 4:
        raise ValueError("min_corners must be >= 4")
    board_points = board.object_points()
    object_views: list[Any] = []
    image_views: list[Any] = []
    rejected: list[RejectedCalibrationImage] = []
    image_size: tuple[int, int] | None = None
    for raw_path in image_paths:
        path = Path(raw_path)
        image = _read_image(path, cv2, np)
        if image is None:
            rejected.append(
                RejectedCalibrationImage(str(path), "image could not be read")
            )
            continue
        current_size = (int(image.shape[1]), int(image.shape[0]))
        if image_size is None:
            image_size = current_size
        elif current_size != image_size:
            rejected.append(
                RejectedCalibrationImage(
                    str(path),
                    f"image size {current_size} differs from {image_size}",
                )
            )
            continue
        detected = detect_charuco_corners(image, board)
        if detected is None:
            rejected.append(
                RejectedCalibrationImage(str(path), "ChArUco board not detected")
            )
            continue
        image_points, ids = detected
        if len(ids) < minimum:
            rejected.append(
                RejectedCalibrationImage(
                    str(path), f"only {len(ids)} ChArUco corners"
                )
            )
            continue
        object_views.append(np.asarray(board_points[ids], dtype=np.float32))
        image_views.append(np.asarray(image_points, dtype=np.float32))
    if image_size is None:
        raise ValueError("no readable calibration images")
    result = calibrate_intrinsics_from_points(
        object_views, image_views, image_size, frame_id=frame_id
    )
    return IntrinsicsCalibrationResult(
        camera=result.camera,
        rms_px=result.rms_px,
        accepted_images=result.accepted_images,
        per_view_rms_px=result.per_view_rms_px,
        rejected_images=tuple(rejected),
    )


# ── 6. 手眼样本与多解算器 ──
def build_hand_eye_sample(
    base_to_tool: RigidTransform4,
    target_observation: TargetPoseObservation,
    *,
    sample_id: str = "",
) -> HandEyeSample:
    return HandEyeSample(
        base_to_tool=base_to_tool,
        target_to_camera=target_observation.target_to_camera,
        sample_id=sample_id,
    )


# ── 7. 去畸变与深度点云 ──
def optimal_camera_matrix(
    camera: CameraIntrinsics,
    *,
    alpha: float = 1.0,
) -> CameraIntrinsics:
    """Return the camera model used after undistortion.

    ``alpha`` trades field of view against black borders: 0 crops to the
    valid region only, 1 keeps the whole field of view. Outdoor grab
    applications usually prefer ``alpha=0`` so that no warped border
    pixels leak into the detection window.
    """

    cv2, np = _cv_modules()
    alpha = float(alpha)
    if not 0.0 <= alpha <= 1.0:
        raise ValueError("alpha must be between 0 and 1")
    matrix = np.asarray(camera.camera_matrix, dtype=float).reshape(3, 3)
    distortion = np.asarray(camera.distortion, dtype=float)
    new_matrix, _ = cv2.getOptimalNewCameraMatrix(
        matrix,
        distortion,
        (int(camera.width), int(camera.height)),
        alpha,
    )
    new_matrix = np.asarray(new_matrix, dtype=float)
    return CameraIntrinsics(
        width=int(camera.width),
        height=int(camera.height),
        fx=float(new_matrix[0, 0]),
        fy=float(new_matrix[1, 1]),
        cx=float(new_matrix[0, 2]),
        cy=float(new_matrix[1, 2]),
        distortion=(),
        distortion_model=camera.distortion_model,
        frame_id=camera.frame_id,
    )


def undistort_image(
    image: Any,
    camera: CameraIntrinsics,
    *,
    alpha: float = 1.0,
    new_camera: CameraIntrinsics | None = None,
) -> Any:
    """Rectify a whole image with the calibrated lens model.

    ``CameraIntrinsics`` only inverts the model point by point; this helper
    wraps ``cv2.undistort`` so the pipeline can feed rectified frames to
    detection / calibration without reimplementing the remap.
    """

    cv2, np = _cv_modules()
    target = new_camera or optimal_camera_matrix(camera, alpha=alpha)
    matrix = np.asarray(camera.camera_matrix, dtype=float).reshape(3, 3)
    distortion = (
        np.asarray(camera.distortion, dtype=float) if camera.distortion else None
    )
    new_matrix = np.asarray(target.camera_matrix, dtype=float).reshape(3, 3)
    # cv2.undistort 的 Python 绑定不接受 newMatrix 关键字，只能按位置传。
    return cv2.undistort(image, matrix, distortion, new_matrix)


def depth_to_point_cloud(
    depth: Any,
    camera: CameraIntrinsics,
    *,
    depth_scale: float = 1.0,
    rgb: Any = None,
    rgb_is_bgr: bool = True,
    stride: int = 1,
    max_depth: float | None = None,
    undistort: bool = True,
) -> Any:
    """Convert a depth image to a camera-frame point cloud.

    The returned array has 3 columns (x, y, z in metres) or 6 columns
    (x, y, z, r, g, b) when ``rgb`` is provided. Invalid samples
    (non-finite, <= 0, or beyond ``max_depth``) are dropped.

    ``depth_scale`` converts the raw depth unit to metres: use ``0.001``
    for the millimetre depth images most RGB-D cameras publish.
    ``stride`` subsamples the image (>= 1) to bound the cloud size on
    embedded boards.
    """

    cv2, np = _cv_modules()
    depth_array = np.asarray(depth)
    if depth_array.ndim != 2:
        raise ValueError("depth image must be a 2D array")
    step = int(stride)
    if step < 1:
        raise ValueError("stride must be >= 1")
    scale = float(depth_scale)
    if not math.isfinite(scale) or scale <= 0:
        raise ValueError("depth_scale must be > 0")

    rows, columns = depth_array.shape
    v_grid, u_grid = np.mgrid[0:rows:step, 0:columns:step]
    z_values = depth_array[::step, ::step].astype(float) * scale
    valid = np.isfinite(z_values) & (z_values > 0)
    if max_depth is not None:
        limit = float(max_depth)
        if not math.isfinite(limit) or limit <= 0:
            raise ValueError("max_depth must be > 0")
        valid &= z_values <= limit
    if not bool(np.any(valid)):
        return np.zeros((0, 3), dtype=np.float32)

    u = u_grid[valid].astype(float)
    v = v_grid[valid].astype(float)
    z = z_values[valid]

    if undistort and camera.distortion:
        matrix = np.asarray(camera.camera_matrix, dtype=float).reshape(3, 3)
        distortion = np.asarray(camera.distortion, dtype=float)
        pixels = np.stack((u, v), axis=1).reshape(-1, 1, 2)
        normalized = cv2.undistortPoints(
            pixels, matrix, distortion
        ).reshape(-1, 2)
        x = normalized[:, 0] * z
        y = normalized[:, 1] * z
    else:
        x = (u - camera.cx) / camera.fx * z
        y = (v - camera.cy) / camera.fy * z

    cloud = np.stack((x, y, z), axis=1)
    if rgb is None:
        return cloud.astype(np.float32)

    rgb_array = np.asarray(rgb)
    if rgb_array.shape[:2] != depth_array.shape:
        raise ValueError("rgb image size must match depth image size")
    selected = valid.reshape(-1)
    sampled = rgb_array[::step, ::step]
    if rgb_array.ndim == 3:
        channels = rgb_array.shape[2]
        flat = sampled.reshape(-1, channels)[selected]
        if channels >= 3:
            flat = flat[:, :3]
            if rgb_is_bgr:
                flat = flat[:, ::-1]
        else:
            flat = np.repeat(flat[:, :1], 3, axis=1)
    else:
        flat = np.repeat(sampled.reshape(-1, 1)[selected], 3, axis=1)
    return np.concatenate(
        (cloud, flat.astype(np.float32)), axis=1
    ).astype(np.float32)


def write_point_cloud_ply(
    points: Any,
    path: str | Path,
    *,
    with_color: bool | None = None,
) -> int:
    """Write a point cloud to an ASCII PLY file.

    Accepts the ``(N, 3)`` or ``(N, 6)`` arrays produced by
    :func:`depth_to_point_cloud` so clouds can be inspected in Open3D,
    CloudCompare or MeshLab without extra conversion code. Returns the
    number of written vertices.
    """

    _, np = _cv_modules()
    array = np.asarray(points, dtype=float)
    if array.ndim != 2 or array.shape[1] not in (3, 6):
        raise ValueError("points must be an (N, 3) or (N, 6) array")
    colored = array.shape[1] == 6
    if with_color is not None:
        if bool(with_color) and not colored:
            raise ValueError("with_color=True requires 6-column points")
        colored = colored and bool(with_color)
    header = [
        "ply",
        "format ascii 1.0",
        f"element vertex {len(array)}",
        "property float x",
        "property float y",
        "property float z",
    ]
    if colored:
        header.extend(
            [
                "property uchar red",
                "property uchar green",
                "property uchar blue",
            ]
        )
    header.append("end_header")
    lines: list[str] = []
    for row in array:
        if colored:
            lines.append(
                f"{row[0]:.6f} {row[1]:.6f} {row[2]:.6f} "
                f"{int(min(255.0, max(0.0, row[3])))} "
                f"{int(min(255.0, max(0.0, row[4])))} "
                f"{int(min(255.0, max(0.0, row[5])))}"
            )
        else:
            lines.append(f"{row[0]:.6f} {row[1]:.6f} {row[2]:.6f}")
    from ..common.io.json_io import atomic_write_text

    atomic_write_text(str(path), "\n".join([*header, *lines]) + "\n")
    return len(array)


def calibrate_fisheye_from_points(
    object_views: Sequence[Any],
    image_views: Sequence[Any],
    image_size: tuple[int, int],
    *,
    frame_id: str = "",
) -> IntrinsicsCalibrationResult:
    """Calibrate a fisheye lens (equidistant model) with ``cv2.fisheye``.

    Wide-angle outdoor cameras need this model: fitting them with the
    pinhole ``plumb_bob`` model leaves large residual error near the border,
    which is exactly where grasp targets often appear.
    """

    cv2, np = _cv_modules()
    views = list(object_views)
    points = list(image_views)
    if len(views) < 4 or len(views) != len(points):
        raise ValueError("fisheye calibration requires at least 4 point views")
    width, height = image_size
    if width <= 0 or height <= 0:
        raise ValueError("image size must be positive")
    object_arrays = [
        np.asarray(view, dtype=np.float64).reshape(-1, 1, 3) for view in views
    ]
    image_arrays = [
        np.asarray(view, dtype=np.float64).reshape(-1, 1, 2) for view in points
    ]
    matrix = np.eye(3, dtype=np.float64)
    distortion = np.zeros((4, 1), dtype=np.float64)
    criteria = (
        cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER,
        100,
        1e-6,
    )
    flags = int(getattr(cv2.fisheye, "CALIB_RECOMPUTE_EXTRINSIC", 0))
    rms, matrix, distortion, rvecs, tvecs = cv2.fisheye.calibrate(
        object_arrays,
        image_arrays,
        (int(width), int(height)),
        matrix,
        distortion,
        None,
        None,
        flags,
        criteria,
    )
    coefficients = tuple(
        float(value)
        for value in np.asarray(distortion, dtype=float).reshape(-1)[:4]
    )
    camera = CameraIntrinsics(
        width=int(width),
        height=int(height),
        fx=float(matrix[0, 0]),
        fy=float(matrix[1, 1]),
        cx=float(matrix[0, 2]),
        cy=float(matrix[1, 2]),
        distortion=coefficients,
        distortion_model="equidistant",
        frame_id=frame_id,
    )
    per_view: list[float] = []
    for index, objects in enumerate(object_arrays):
        projected, _ = cv2.fisheye.projectPoints(
            objects,
            rvecs[index],
            tvecs[index],
            np.asarray(matrix, dtype=float),
            np.asarray(distortion, dtype=float),
        )
        error = projected.reshape(-1, 2) - image_arrays[index].reshape(-1, 2)
        per_view.append(
            math.sqrt(float(np.mean(np.sum(error * error, axis=1))))
        )
    return IntrinsicsCalibrationResult(
        camera=camera,
        rms_px=float(rms),
        accepted_images=len(views),
        per_view_rms_px=tuple(per_view),
    )


def solve_hand_eye_opencv(
    samples: Sequence[HandEyeSample],
    *,
    mode: str,
    method: str = "tsai",
    camera_frame: str = "camera",
    reference_frame: str = "",
    camera: CameraIntrinsics | None = None,
) -> HandEyeCalibration:
    """Solve hand-eye with one of OpenCV's classic methods.

    ``method`` is one of tsai / park / horaud / andreff / daniilidis. Park
    and Daniilidis are usually the most stable with noisy detections, and
    agreement between methods is the quickest sanity check on a capture set.
    For eye-to-hand the tool poses are inverted before solving, as OpenCV
    expects the "gripper2base" role to belong to the moving frame.
    """

    cv2, np = _cv_modules()
    if not isinstance(mode, str) or mode.strip().lower() not in _HAND_EYE_MODES:
        raise ValueError(f"mode must be one of {sorted(_HAND_EYE_MODES)}")
    normalized_mode = mode.strip().lower()
    if not isinstance(method, str) or method.strip().lower() not in _HAND_EYE_METHODS:
        raise ValueError(
            f"method must be one of {sorted(_HAND_EYE_METHODS)}"
        )
    method_name = method.strip().lower()
    values = tuple(samples)
    if len(values) < 3:
        raise ValueError("hand-eye calibration requires at least 3 samples")
    if not all(isinstance(sample, HandEyeSample) for sample in values):
        raise ValueError("samples must contain HandEyeSample values")

    gripper_rotations: list[Any] = []
    gripper_translations: list[Any] = []
    target_rotations: list[Any] = []
    target_translations: list[Any] = []
    for sample in values:
        gripper = sample.base_to_tool
        if normalized_mode == EYE_TO_HAND:
            gripper = gripper.inverse()
        gripper_rotations.append(
            np.asarray(gripper.rotation, dtype=float).reshape(3, 3)
        )
        gripper_translations.append(
            np.asarray(gripper.translation, dtype=float).reshape(3, 1)
        )
        target_rotations.append(
            np.asarray(sample.target_to_camera.rotation, dtype=float).reshape(3, 3)
        )
        target_translations.append(
            np.asarray(sample.target_to_camera.translation, dtype=float).reshape(3, 1)
        )
    method_flag = getattr(cv2, _HAND_EYE_METHODS[method_name], None)
    if method_flag is None:
        raise RuntimeError(f"OpenCV does not expose {_HAND_EYE_METHODS[method_name]}")
    rotation, translation = cv2.calibrateHandEye(
        gripper_rotations,
        gripper_translations,
        target_rotations,
        target_translations,
        method=method_flag,
    )
    camera_to_frame = RigidTransform4(
        rotation=tuple(float(value) for value in np.asarray(rotation, dtype=float).reshape(-1)),
        translation=tuple(float(value) for value in np.asarray(translation, dtype=float).reshape(-1)),
    )
    reference = reference_frame or (
        "tool" if normalized_mode == EYE_IN_HAND else "base"
    )
    provisional = HandEyeCalibration(
        mode=normalized_mode,
        camera_frame=camera_frame,
        reference_frame=reference,
        camera_to_frame=camera_to_frame,
        camera=camera,
        sample_count=len(values),
        rotation_rmse_deg=0.0,
        translation_rmse_m=0.0,
        solver=f"cv2_{method_name}",
    )
    residuals = hand_eye_residuals(provisional, values)
    rotation_rmse = math.sqrt(
        sum(item.rotation_deg ** 2 for item in residuals) / len(residuals)
    )
    translation_rmse = math.sqrt(
        sum(item.translation_m ** 2 for item in residuals) / len(residuals)
    )
    return HandEyeCalibration(
        mode=normalized_mode,
        camera_frame=camera_frame,
        reference_frame=reference,
        camera_to_frame=camera_to_frame,
        camera=camera,
        sample_count=len(values),
        rotation_rmse_deg=rotation_rmse,
        translation_rmse_m=translation_rmse,
        solver=f"cv2_{method_name}",
    )


def compare_hand_eye_methods(
    samples: Sequence[HandEyeSample],
    *,
    mode: str,
    methods: Sequence[str] | None = None,
    camera_frame: str = "camera",
    reference_frame: str = "",
    camera: CameraIntrinsics | None = None,
) -> dict[str, HandEyeCalibration]:
    """Solve the same samples with several methods for cross-checking.

    Methods that fail are skipped. Compare the results with
    :func:`hand_eye_method_agreement` — large disagreement means the capture
    set, not the solver, is the problem.
    """

    cv2, _ = _cv_modules()
    names = tuple(methods) if methods else tuple(_HAND_EYE_METHODS)
    results: dict[str, HandEyeCalibration] = {}
    for name in names:
        try:
            results[name] = solve_hand_eye_opencv(
                samples,
                mode=mode,
                method=name,
                camera_frame=camera_frame,
                reference_frame=reference_frame,
                camera=camera,
            )
        except ValueError:
            continue
        except cv2.error:
            continue
    return results


def hand_eye_method_agreement(
    calibrations: dict[str, HandEyeCalibration],
) -> tuple[float, float]:
    """Return ``(max_rotation_deg, max_translation_m)`` between solutions."""

    transforms = [
        calibration.camera_to_frame for calibration in calibrations.values()
    ]
    max_angle = 0.0
    max_translation = 0.0
    for index, first in enumerate(transforms):
        for second in transforms[index + 1:]:
            relative = second.multiply(first.inverse())
            cosine = max(
                -1.0,
                min(
                    1.0,
                    (relative.rotation[0] + relative.rotation[4] + relative.rotation[8] - 1.0) / 2.0,
                ),
            )
            max_angle = max(max_angle, math.degrees(math.acos(cosine)))
            max_translation = max(
                max_translation,
                math.sqrt(sum(value * value for value in relative.translation)),
            )
    return max_angle, max_translation


def _result_dict(result: IntrinsicsCalibrationResult) -> dict[str, Any]:
    return {
        "camera": result.camera.as_dict(),
        "rms_px": result.rms_px,
        "accepted_images": result.accepted_images,
        "per_view_rms_px": list(result.per_view_rms_px),
        "rejected_images": [
            {"path": item.path, "reason": item.reason}
            for item in result.rejected_images
        ],
    }


# ── 8. 命令行入口 ──
def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("images", nargs="+", help="calibration image paths")
    parser.add_argument("--columns", type=int, required=True)
    parser.add_argument("--rows", type=int, required=True)
    parser.add_argument("--square-size", type=float, required=True)
    parser.add_argument(
        "--pattern",
        choices=("chessboard", "charuco"),
        default="chessboard",
        help="board pattern; charuco requires --marker-size",
    )
    parser.add_argument("--marker-size", type=float, help="ChArUco marker size (m)")
    parser.add_argument("--dictionary", default="DICT_4X4_50", help="ArUco dictionary")
    parser.add_argument(
        "--fisheye",
        action="store_true",
        help="fit the equidistant fisheye model (chessboard only)",
    )
    parser.add_argument("--frame-id", default="camera_optical")
    parser.add_argument("--format", choices=("yaml", "json"), default="json")
    parser.add_argument("--out", help="write the result to this file instead of stdout")
    args = parser.parse_args(argv)
    try:
        if args.pattern == "charuco":
            if args.fisheye:
                raise ValueError("--fisheye is only supported with --pattern chessboard")
            if args.marker_size is None:
                raise ValueError("--marker-size is required for --pattern charuco")
            charuco_board = CharucoBoardSpec(
                args.columns,
                args.rows,
                args.square_size,
                args.marker_size,
                args.dictionary,
            )
            result = calibrate_intrinsics_from_charuco(
                args.images, charuco_board, frame_id=args.frame_id
            )
        else:
            chessboard = ChessboardSpec(args.columns, args.rows, args.square_size)
            if args.fisheye:
                result = calibrate_fisheye_from_chessboard(
                    args.images, chessboard, frame_id=args.frame_id
                )
            else:
                result = calibrate_intrinsics_from_chessboard(
                    args.images, chessboard, frame_id=args.frame_id
                )
    except (OSError, ValueError, RuntimeError) as exc:
        print(str(exc), file=sys.stderr)
        return 2
    payload = _result_dict(result)
    if args.format == "json":
        text = json.dumps(payload, ensure_ascii=False, indent=2)
    else:
        import yaml

        text = yaml.safe_dump(payload, allow_unicode=True, sort_keys=False)
    if args.out:
        from ..common.io.json_io import atomic_write_json, atomic_write_text

        if args.format == "json":
            atomic_write_json(args.out, payload, indent=2)
        else:
            atomic_write_text(args.out, text)
        return 0
    print(text, end="" if args.format == "yaml" else "\n")
    return 0


__all__ = [
    "CharucoBoardSpec",
    "ChessboardSpec",
    "IntrinsicsCalibrationResult",
    "RejectedCalibrationImage",
    "TargetPoseObservation",
    "build_hand_eye_sample",
    "calibrate_fisheye_from_chessboard",
    "calibrate_fisheye_from_points",
    "calibrate_intrinsics_from_charuco",
    "calibrate_intrinsics_from_chessboard",
    "calibrate_intrinsics_from_points",
    "collect_chessboard_views",
    "compare_hand_eye_methods",
    "depth_to_point_cloud",
    "detect_charuco_corners",
    "detect_charuco_target",
    "detect_chessboard_target",
    "hand_eye_method_agreement",
    "main",
    "MarkerTargetSpec",
    "detect_marker_corners",
    "detect_marker_target",
    "optimal_camera_matrix",
    "solve_hand_eye_opencv",
    "target_pose_from_corners",
    "target_pose_from_correspondences",
    "undistort_image",
    "write_point_cloud_ply",
]


if __name__ == "__main__":
    sys.exit(main())
