"""Camera intrinsics and rigid robot-camera calibration utilities.

Camera coordinates follow the ROS optical convention: X right, Y down, and
Z forward. Distortion projection and unprojection are pure Python. The hand-eye
solver lazily requires NumPy and accepts samples expressed as:

* ``base_to_tool``: pose of the moving tool in the robot base frame.
* ``target_to_camera``: pose of the calibration target in the camera frame.

For eye-in-hand calibration the solved ``camera_to_frame`` maps camera points
to the tool/flange frame. For eye-to-hand calibration it maps camera points to
the robot base frame. Frame names are always stored with the transform so a
numerically valid matrix cannot silently be interpreted in the wrong frame.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import yaml

from ..common.io.json_io import atomic_write_json, atomic_write_text

CALIBRATION_SCHEMA_VERSION = 1
EYE_IN_HAND = "eye_in_hand"
EYE_TO_HAND = "eye_to_hand"
_HAND_EYE_MODES = {EYE_IN_HAND, EYE_TO_HAND}
_DISTORTION_MODELS = {"plumb_bob", "rational_polynomial", "equidistant"}


def _finite(value: Any, name: str) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError(f"{name} must be numeric") from exc
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _text(value: Any, name: str, *, allow_empty: bool = False) -> str:
    if not isinstance(value, str):
        raise ValueError(f"{name} must be a string")
    text = value.strip()
    if not text and not allow_empty:
        raise ValueError(f"{name} must not be blank")
    return text


@dataclass(frozen=True)
# ── 1. 相机内参 ──
class CameraPoint3D:
    x: float
    y: float
    z: float

    def __post_init__(self) -> None:
        for name in ("x", "y", "z"):
            object.__setattr__(self, name, _finite(getattr(self, name), name))

    def as_tuple(self) -> tuple[float, float, float]:
        return self.x, self.y, self.z


@dataclass(frozen=True)
class CameraIntrinsics:
    """ROS-compatible pinhole camera intrinsics and distortion."""

    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    distortion: tuple[float, ...] = ()
    distortion_model: str = "plumb_bob"
    frame_id: str = ""

    def __post_init__(self) -> None:
        if isinstance(self.width, bool) or int(self.width) != self.width:
            raise ValueError("width must be an integer")
        if isinstance(self.height, bool) or int(self.height) != self.height:
            raise ValueError("height must be an integer")
        object.__setattr__(self, "width", int(self.width))
        object.__setattr__(self, "height", int(self.height))
        if self.width <= 0 or self.height <= 0:
            raise ValueError("camera dimensions must be positive")
        for name in ("fx", "fy", "cx", "cy"):
            object.__setattr__(
                self, name, _finite(getattr(self, name), name)
            )
        if self.fx <= 0 or self.fy <= 0:
            raise ValueError("focal lengths must be > 0")
        model = _text(self.distortion_model, "distortion_model").lower()
        if model not in _DISTORTION_MODELS:
            choices = ", ".join(sorted(_DISTORTION_MODELS))
            raise ValueError(
                f"unsupported distortion_model: {model!r}; choose from {choices}"
            )
        coefficients = tuple(
            _finite(value, f"distortion[{index}]")
            for index, value in enumerate(self.distortion)
        )
        if len(coefficients) not in {0, 4, 5, 8}:
            raise ValueError("distortion must contain 0, 4, 5, or 8 coefficients")
        object.__setattr__(self, "distortion", coefficients)
        object.__setattr__(self, "distortion_model", model)
        object.__setattr__(
            self, "frame_id", _text(self.frame_id, "frame_id", allow_empty=True)
        )

    @property
    def camera_matrix(self) -> tuple[float, ...]:
        return (
            self.fx, 0.0, self.cx,
            0.0, self.fy, self.cy,
            0.0, 0.0, 1.0,
        )

    @property
    def projection_matrix(self) -> tuple[float, ...]:
        return (
            self.fx, 0.0, self.cx, 0.0,
            0.0, self.fy, self.cy, 0.0,
            0.0, 0.0, 1.0, 0.0,
        )

    def _distortion_coefficients(self) -> tuple[float, ...]:
        coefficients = self.distortion + (0.0,) * (8 - len(self.distortion))
        return coefficients[:8]

    def _fisheye_coefficients(self) -> tuple[float, float, float, float]:
        values = list(self.distortion) + [0.0] * (4 - len(self.distortion))
        return values[0], values[1], values[2], values[3]

    def _distort_equidistant(self, x: float, y: float) -> tuple[float, float]:
        """Forward fisheye (equidistant / Kannala-Brandt) projection."""

        k1, k2, k3, k4 = self._fisheye_coefficients()
        radius = math.hypot(x, y)
        if radius <= 1e-12:
            return x, y
        theta = math.atan(radius)
        theta2 = theta * theta
        theta_d = theta * (
            1.0
            + k1 * theta2
            + k2 * theta2 * theta2
            + k3 * theta2 * theta2 * theta2
            + k4 * theta2 * theta2 * theta2 * theta2
        )
        scale = theta_d / radius
        return x * scale, y * scale

    def distort_normalized(self, x: float, y: float) -> tuple[float, float]:
        """Apply the configured forward lens model to normalized coordinates."""

        x = _finite(x, "x")
        y = _finite(y, "y")
        if self.distortion_model == "equidistant":
            return self._distort_equidistant(x, y)
        k1, k2, p1, p2, k3, k4, k5, k6 = self._distortion_coefficients()
        r2 = x * x + y * y
        r4 = r2 * r2
        r6 = r4 * r2
        numerator = 1.0 + k1 * r2 + k2 * r4 + k3 * r6
        if self.distortion_model == "rational_polynomial":
            denominator = 1.0 + k4 * r2 + k5 * r4 + k6 * r6
            if abs(denominator) < 1e-15:
                raise ValueError("distortion denominator is singular")
        else:
            denominator = 1.0
        radial = numerator / denominator
        xd = x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x)
        yd = y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y
        return xd, yd

    def undistort_normalized(
        self,
        x_distorted: float,
        y_distorted: float,
        *,
        iterations: int = 12,
    ) -> tuple[float, float]:
        """Invert the lens model with damped 2D Newton iterations."""

        xd = _finite(x_distorted, "x_distorted")
        yd = _finite(y_distorted, "y_distorted")
        if iterations < 1:
            raise ValueError("iterations must be >= 1")
        x = xd
        y = yd
        epsilon = 1e-7
        for _ in range(iterations):
            predicted_x, predicted_y = self.distort_normalized(x, y)
            error_x = xd - predicted_x
            error_y = yd - predicted_y
            if max(abs(error_x), abs(error_y)) <= 1e-14:
                break
            dx_x, dx_y = self.distort_normalized(x + epsilon, y)
            dy_x, dy_y = self.distort_normalized(x, y + epsilon)
            j11 = (dx_x - predicted_x) / epsilon
            j21 = (dx_y - predicted_y) / epsilon
            j12 = (dy_x - predicted_x) / epsilon
            j22 = (dy_y - predicted_y) / epsilon
            determinant = j11 * j22 - j12 * j21
            if abs(determinant) < 1e-15:
                break
            step_x = (error_x * j22 - error_y * j12) / determinant
            step_y = (j11 * error_y - j21 * error_x) / determinant
            x += step_x
            y += step_y
        residual_x, residual_y = self.distort_normalized(x, y)
        if max(abs(xd - residual_x), abs(yd - residual_y)) > 1e-6:
            raise ValueError("undistortion did not converge")
        return x, y

    def as_ros_camera_info(self, *, frame_id: str = "") -> dict[str, Any]:
        """Return a ``sensor_msgs/CameraInfo`` compatible mapping.

        Useful for publishing intrinsics to ROS 2 or writing a
        ``camera_info.yaml`` file consumed by ``camera_info_manager``.
        """

        return {
            "width": self.width,
            "height": self.height,
            "frame_id": _text(
                frame_id or self.frame_id, "frame_id", allow_empty=True
            ),
            "distortion_model": self.distortion_model,
            "d": list(self.distortion),
            "k": list(self.camera_matrix),
            "r": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            "p": list(self.projection_matrix),
            "binning_x": 0,
            "binning_y": 0,
        }

    def project(self, point: CameraPoint3D) -> tuple[float, float]:
        """Project a camera-frame 3D point to pixel coordinates."""

        if point.z <= 0:
            raise ValueError("camera point z must be > 0")
        x = point.x / point.z
        y = point.y / point.z
        xd, yd = self.distort_normalized(x, y)
        return self.fx * xd + self.cx, self.fy * yd + self.cy

    def unproject(
        self,
        u: float,
        v: float,
        depth: float,
        *,
        undistort: bool = True,
    ) -> CameraPoint3D:
        """Unproject a pixel at a positive optical-axis depth to 3D."""

        u = _finite(u, "u")
        v = _finite(v, "v")
        depth = _finite(depth, "depth")
        if depth <= 0:
            raise ValueError("depth must be > 0")
        xd = (u - self.cx) / self.fx
        yd = (v - self.cy) / self.fy
        x, y = (
            self.undistort_normalized(xd, yd)
            if undistort
            else (xd, yd)
        )
        return CameraPoint3D(x * depth, y * depth, depth)

    @classmethod
    def from_mapping(cls, data: Mapping[str, Any]) -> CameraIntrinsics:
        if not isinstance(data, Mapping):
            raise ValueError("camera intrinsics must be a mapping")
        allowed = {
            "width",
            "height",
            "fx",
            "fy",
            "cx",
            "cy",
            "distortion",
            "distortion_model",
            "frame_id",
        }
        unknown = set(data).difference(allowed)
        if unknown:
            raise ValueError(
                "unknown camera field(s): "
                + ", ".join(sorted(map(str, unknown)))
            )
        try:
            return cls(
                width=data["width"],
                height=data["height"],
                fx=data["fx"],
                fy=data["fy"],
                cx=data["cx"],
                cy=data["cy"],
                distortion=tuple(data.get("distortion") or ()),
                distortion_model=str(data.get("distortion_model", "plumb_bob")),
                frame_id=str(data.get("frame_id", "")),
            )
        except KeyError as exc:
            raise ValueError(f"missing camera field: {exc.args[0]}") from exc

    @classmethod
    def from_ros_camera_info(cls, info: Any) -> CameraIntrinsics:
        """Create intrinsics from a ROS CameraInfo message or equivalent mapping."""

        def read(name: str) -> Any:
            if isinstance(info, Mapping):
                if name in info:
                    return info[name]
            elif hasattr(info, name):
                return getattr(info, name)
            raise ValueError(f"CameraInfo is missing {name}")

        k = tuple(read("k"))
        if len(k) != 9:
            raise ValueError("CameraInfo k must contain 9 values")
        frame_id = ""
        header = getattr(info, "header", None)
        if header is not None:
            frame_id = str(getattr(header, "frame_id", "") or "")
        elif isinstance(info, Mapping):
            frame_id = str(info.get("frame_id", "") or "")
        return cls(
            width=read("width"),
            height=read("height"),
            fx=k[0],
            fy=k[4],
            cx=k[2],
            cy=k[5],
            distortion=tuple(read("d") or ()),
            distortion_model=str(read("distortion_model") or "plumb_bob"),
            frame_id=frame_id,
        )

    def as_dict(self) -> dict[str, Any]:
        return {
            "width": self.width,
            "height": self.height,
            "fx": self.fx,
            "fy": self.fy,
            "cx": self.cx,
            "cy": self.cy,
            "distortion": list(self.distortion),
            "distortion_model": self.distortion_model,
            "frame_id": self.frame_id,
        }


@dataclass(frozen=True)
# ── 2. 刚体变换（RigidTransform4）──
class RigidTransform4:
    """A validated 4x4 rigid transform stored as row-major R and t."""

    rotation: tuple[float, ...]
    translation: tuple[float, float, float]

    def __post_init__(self) -> None:
        rotation = tuple(
            _finite(value, f"rotation[{index}]")
            for index, value in enumerate(self.rotation)
        )
        translation = tuple(
            _finite(value, f"translation[{index}]")
            for index, value in enumerate(self.translation)
        )
        if len(rotation) != 9:
            raise ValueError("rotation must contain 9 row-major values")
        if len(translation) != 3:
            raise ValueError("translation must contain 3 values")
        r = rotation
        products = (
            (sum(r[row * 3 + k] * r[col * 3 + k] for k in range(3)))
            for row in range(3)
            for col in range(3)
        )
        for index, product in enumerate(products):
            expected = 1.0 if index in {0, 4, 8} else 0.0
            if abs(product - expected) > 1e-6:
                raise ValueError("rotation must be orthonormal")
        determinant = (
            r[0] * (r[4] * r[8] - r[5] * r[7])
            - r[1] * (r[3] * r[8] - r[5] * r[6])
            + r[2] * (r[3] * r[7] - r[4] * r[6])
        )
        if abs(determinant - 1.0) > 1e-6:
            raise ValueError("rotation determinant must be +1")
        object.__setattr__(self, "rotation", rotation)
        object.__setattr__(self, "translation", translation)

    @classmethod
    def identity(cls) -> RigidTransform4:
        return cls(
            rotation=(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0),
            translation=(0.0, 0.0, 0.0),
        )

    @classmethod
    def from_matrix(cls, matrix: Sequence[float]) -> RigidTransform4:
        values = tuple(
            _finite(value, f"matrix[{index}]")
            for index, value in enumerate(matrix)
        )
        if len(values) != 16:
            raise ValueError("matrix must contain 16 row-major values")
        if max(
            abs(values[12]),
            abs(values[13]),
            abs(values[14]),
            abs(values[15] - 1.0),
        ) > 1e-9:
            raise ValueError("matrix bottom row must be [0, 0, 0, 1]")
        return cls(
            rotation=(
                values[0], values[1], values[2],
                values[4], values[5], values[6],
                values[8], values[9], values[10],
            ),
            translation=(values[3], values[7], values[11]),
        )

    def matrix(self) -> tuple[float, ...]:
        r = self.rotation
        t = self.translation
        return (
            r[0], r[1], r[2], t[0],
            r[3], r[4], r[5], t[1],
            r[6], r[7], r[8], t[2],
            0.0, 0.0, 0.0, 1.0,
        )

    def multiply(self, other: RigidTransform4) -> RigidTransform4:
        a = self.rotation
        b = other.rotation
        rotated = tuple(
            sum(a[row * 3 + k] * b[k * 3 + col] for k in range(3))
            for row in range(3)
            for col in range(3)
        )
        translated = tuple(
            sum(a[row * 3 + k] * other.translation[k] for k in range(3))
            + self.translation[row]
            for row in range(3)
        )
        return RigidTransform4(rotated, translated)  # type: ignore[arg-type]

    def inverse(self) -> RigidTransform4:
        r = self.rotation
        transposed = (
            r[0], r[3], r[6],
            r[1], r[4], r[7],
            r[2], r[5], r[8],
        )
        translated = tuple(
            -sum(transposed[row * 3 + k] * self.translation[k] for k in range(3))
            for row in range(3)
        )
        return RigidTransform4(transposed, translated)  # type: ignore[arg-type]

    def transform_point(self, point: CameraPoint3D) -> CameraPoint3D:
        r = self.rotation
        t = self.translation
        return CameraPoint3D(
            r[0] * point.x + r[1] * point.y + r[2] * point.z + t[0],
            r[3] * point.x + r[4] * point.y + r[5] * point.z + t[1],
            r[6] * point.x + r[7] * point.y + r[8] * point.z + t[2],
        )

    def as_rpy(self) -> tuple[float, float, float]:
        """Return roll/pitch/yaw for the URDF convention ``Rz(yaw)Ry(pitch)Rx(roll)``."""

        r = self.rotation
        pitch = math.asin(max(-1.0, min(1.0, -r[6])))
        if abs(math.cos(pitch)) > 1e-9:
            roll = math.atan2(r[7], r[8])
            yaw = math.atan2(r[3], r[0])
        else:
            roll = math.atan2(-r[5], r[4])
            yaw = 0.0
        return roll, pitch, yaw

    def as_quaternion(self) -> tuple[float, float, float, float]:
        """Return the rotation as ``(x, y, z, w)`` following the ROS convention."""

        r = self.rotation
        trace = r[0] + r[4] + r[8]
        if trace > 0.0:
            s = math.sqrt(trace + 1.0) * 2.0
            w = 0.25 * s
            x = (r[7] - r[5]) / s
            y = (r[2] - r[6]) / s
            z = (r[3] - r[1]) / s
        elif r[0] > r[4] and r[0] > r[8]:
            s = math.sqrt(1.0 + r[0] - r[4] - r[8]) * 2.0
            w = (r[7] - r[5]) / s
            x = 0.25 * s
            y = (r[1] + r[3]) / s
            z = (r[2] + r[6]) / s
        elif r[4] > r[8]:
            s = math.sqrt(1.0 + r[4] - r[0] - r[8]) * 2.0
            w = (r[2] - r[6]) / s
            x = (r[1] + r[3]) / s
            y = 0.25 * s
            z = (r[5] + r[7]) / s
        else:
            s = math.sqrt(1.0 + r[8] - r[0] - r[4]) * 2.0
            w = (r[3] - r[1]) / s
            x = (r[2] + r[6]) / s
            y = (r[5] + r[7]) / s
            z = 0.25 * s
        norm = math.sqrt(x * x + y * y + z * z + w * w)
        if norm <= 0.0:
            raise ValueError("rotation cannot be converted to a quaternion")
        return x / norm, y / norm, z / norm, w / norm

    @classmethod
    def from_quaternion(
        cls,
        quaternion: Sequence[float],
        translation: Sequence[float] = (0.0, 0.0, 0.0),
    ) -> RigidTransform4:
        """Build a transform from ``(x, y, z, w)`` and an optional translation."""

        values = tuple(_finite(value, f"quaternion[{index}]") for index, value in enumerate(quaternion))
        if len(values) != 4:
            raise ValueError("quaternion must contain 4 values (x, y, z, w)")
        qx, qy, qz, qw = values
        norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
        if norm <= 0.0:
            raise ValueError("quaternion must not be zero")
        qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
        rotation = (
            1.0 - 2.0 * (qy * qy + qz * qz),
            2.0 * (qx * qy - qz * qw),
            2.0 * (qx * qz + qy * qw),
            2.0 * (qx * qy + qz * qw),
            1.0 - 2.0 * (qx * qx + qz * qz),
            2.0 * (qy * qz - qx * qw),
            2.0 * (qx * qz - qy * qw),
            2.0 * (qy * qz + qx * qw),
            1.0 - 2.0 * (qx * qx + qy * qy),
        )
        return cls(rotation, tuple(_finite(value, f"translation[{index}]") for index, value in enumerate(translation)))  # type: ignore[arg-type]

    @classmethod
    def from_mapping(cls, data: Mapping[str, Any]) -> RigidTransform4:
        if not isinstance(data, Mapping):
            raise ValueError("transform must be a mapping")
        allowed = {"rotation", "translation", "matrix", "matrix_4x4"}
        unknown = set(data).difference(allowed)
        if unknown:
            raise ValueError(
                "unknown transform field(s): "
                + ", ".join(sorted(map(str, unknown)))
            )
        if "matrix_4x4" in data:
            matrix = cls.from_matrix(tuple(data["matrix_4x4"]))
            if "rotation" in data or "translation" in data:
                if "rotation" not in data or "translation" not in data:
                    raise ValueError(
                        "rotation and translation must be provided together"
                    )
                redundant = cls(
                    rotation=tuple(data["rotation"]),
                    translation=tuple(data["translation"]),
                )
                if redundant != matrix:
                    raise ValueError("matrix_4x4 disagrees with R/t values")
            return matrix
        if "matrix" in data:
            if set(data) != {"matrix"}:
                raise ValueError("transform matrix cannot be combined with R/t")
            return cls.from_matrix(tuple(data["matrix"]))
        try:
            return cls(
                rotation=tuple(data["rotation"]),
                translation=tuple(data["translation"]),
            )
        except KeyError as exc:
            raise ValueError(f"missing transform field: {exc.args[0]}") from exc

    def as_dict(self) -> dict[str, Any]:
        return {
            "rotation": list(self.rotation),
            "translation": list(self.translation),
            "matrix_4x4": list(self.matrix()),
        }


@dataclass(frozen=True)
# ── 3. 手眼样本与标定结果 ──
class HandEyeSample:
    """One synchronized robot pose and calibration-target pose."""

    base_to_tool: RigidTransform4
    target_to_camera: RigidTransform4
    sample_id: str = ""

    def __post_init__(self) -> None:
        if not isinstance(self.base_to_tool, RigidTransform4):
            raise ValueError("base_to_tool must be a RigidTransform4")
        if not isinstance(self.target_to_camera, RigidTransform4):
            raise ValueError("target_to_camera must be a RigidTransform4")
        object.__setattr__(
            self, "sample_id", _text(self.sample_id, "sample_id", allow_empty=True)
        )

    @classmethod
    def from_mapping(cls, data: Mapping[str, Any]) -> HandEyeSample:
        if not isinstance(data, Mapping):
            raise ValueError("hand-eye sample must be a mapping")
        allowed = {"base_to_tool", "target_to_camera", "sample_id"}
        unknown = set(data).difference(allowed)
        if unknown:
            raise ValueError(
                "unknown hand-eye sample field(s): "
                + ", ".join(sorted(map(str, unknown)))
            )
        try:
            return cls(
                base_to_tool=RigidTransform4.from_mapping(data["base_to_tool"]),
                target_to_camera=RigidTransform4.from_mapping(
                    data["target_to_camera"]
                ),
                sample_id=str(data.get("sample_id", "")),
            )
        except KeyError as exc:
            raise ValueError(
                f"missing hand-eye sample field: {exc.args[0]}"
            ) from exc

    def as_dict(self) -> dict[str, Any]:
        return {
            "base_to_tool": self.base_to_tool.as_dict(),
            "target_to_camera": self.target_to_camera.as_dict(),
            "sample_id": self.sample_id,
        }


@dataclass(frozen=True)
class HandEyeResidual:
    """Residual of one motion pair against a hand-eye solution."""

    pair: str
    rotation_deg: float
    translation_m: float

    def __post_init__(self) -> None:
        object.__setattr__(self, "pair", _text(self.pair, "pair"))
        object.__setattr__(
            self, "rotation_deg", _finite(self.rotation_deg, "rotation_deg")
        )
        translation = _finite(self.translation_m, "translation_m")
        if translation < 0:
            raise ValueError("translation_m must be >= 0")
        object.__setattr__(self, "translation_m", translation)


@dataclass(frozen=True)
class HandEyeCalibration:
    mode: str
    camera_frame: str
    reference_frame: str
    camera_to_frame: RigidTransform4
    camera: CameraIntrinsics | None = None
    sample_count: int = 0
    rotation_rmse_deg: float | None = None
    translation_rmse_m: float | None = None
    solver: str = "external"

    def __post_init__(self) -> None:
        mode = _text(self.mode, "mode").lower()
        if mode not in _HAND_EYE_MODES:
            raise ValueError(f"mode must be one of {sorted(_HAND_EYE_MODES)}")
        object.__setattr__(self, "mode", mode)
        object.__setattr__(
            self, "camera_frame", _text(self.camera_frame, "camera_frame")
        )
        object.__setattr__(
            self,
            "reference_frame",
            _text(self.reference_frame, "reference_frame"),
        )
        if not isinstance(self.camera_to_frame, RigidTransform4):
            raise ValueError("camera_to_frame must be a RigidTransform4")
        if self.camera is not None and not isinstance(
            self.camera, CameraIntrinsics
        ):
            raise ValueError("camera must be CameraIntrinsics or None")
        if isinstance(self.sample_count, bool) or int(self.sample_count) != self.sample_count:
            raise ValueError("sample_count must be an integer")
        if self.sample_count < 0:
            raise ValueError("sample_count must be >= 0")
        object.__setattr__(self, "sample_count", int(self.sample_count))
        for name in ("rotation_rmse_deg", "translation_rmse_m"):
            value = getattr(self, name)
            if value is not None:
                number = _finite(value, name)
                if number < 0:
                    raise ValueError(f"{name} must be >= 0")
                object.__setattr__(self, name, number)
        object.__setattr__(self, "solver", _text(self.solver, "solver"))

    def camera_point_to_reference(self, point: CameraPoint3D) -> CameraPoint3D:
        return self.camera_to_frame.transform_point(point)

    def reference_point_to_camera(self, point: CameraPoint3D) -> CameraPoint3D:
        return self.camera_to_frame.inverse().transform_point(point)

    def as_dict(self) -> dict[str, Any]:
        return {
            "schema_version": CALIBRATION_SCHEMA_VERSION,
            "mode": self.mode,
            "camera_frame": self.camera_frame,
            "reference_frame": self.reference_frame,
            "camera_to_frame": self.camera_to_frame.as_dict(),
            "camera": self.camera.as_dict() if self.camera else None,
            "sample_count": self.sample_count,
            "rotation_rmse_deg": self.rotation_rmse_deg,
            "translation_rmse_m": self.translation_rmse_m,
            "solver": self.solver,
        }

    @classmethod
    def from_mapping(cls, data: Mapping[str, Any]) -> HandEyeCalibration:
        if not isinstance(data, Mapping):
            raise ValueError("hand-eye calibration must be a mapping")
        allowed = {
            "schema_version",
            "mode",
            "camera_frame",
            "reference_frame",
            "camera_to_frame",
            "camera",
            "sample_count",
            "rotation_rmse_deg",
            "translation_rmse_m",
            "solver",
        }
        unknown = set(data).difference(allowed)
        if unknown:
            raise ValueError(
                "unknown calibration field(s): "
                + ", ".join(sorted(map(str, unknown)))
            )
        schema = data.get("schema_version", CALIBRATION_SCHEMA_VERSION)
        if schema != CALIBRATION_SCHEMA_VERSION:
            raise ValueError(f"unsupported calibration schema_version: {schema!r}")
        try:
            camera = data.get("camera")
            return cls(
                mode=str(data["mode"]),
                camera_frame=str(data["camera_frame"]),
                reference_frame=str(data["reference_frame"]),
                camera_to_frame=RigidTransform4.from_mapping(
                    data["camera_to_frame"]
                ),
                camera=(
                    None
                    if camera is None
                    else CameraIntrinsics.from_mapping(camera)
                ),
                sample_count=int(data.get("sample_count", 0)),
                rotation_rmse_deg=data.get("rotation_rmse_deg"),
                translation_rmse_m=data.get("translation_rmse_m"),
                solver=str(data.get("solver", "external")),
            )
        except KeyError as exc:
            raise ValueError(f"missing calibration field: {exc.args[0]}") from exc


def _as_numpy_transform(transform: RigidTransform4, np: Any) -> Any:
    values = np.asarray(transform.matrix(), dtype=float).reshape(4, 4)
    return values


def _rotation_from_numpy(rotation: Any, np: Any) -> RigidTransform4:
    # The SVD null vector has an arbitrary sign. Flip a reflected candidate
    # before projection; projecting -R directly can select an unrelated
    # 180-degree rotation because its singular values are equal.
    candidate = np.asarray(rotation, dtype=float).reshape(3, 3)
    if np.linalg.det(candidate) < 0:
        candidate = -candidate
    u, _, vt = np.linalg.svd(candidate)
    normalized = u @ vt
    if np.linalg.det(normalized) < 0:
        u[:, -1] *= -1
        normalized = u @ vt
    return RigidTransform4(
        rotation=tuple(float(value) for value in normalized.reshape(-1)),
        translation=(0.0, 0.0, 0.0),
    )


def _rotation_angle_degrees(a: RigidTransform4, b: RigidTransform4) -> float:
    relative = b.inverse().multiply(a).rotation
    cosine = max(-1.0, min(1.0, (relative[0] + relative[4] + relative[8] - 1.0) / 2.0))
    return math.degrees(math.acos(cosine))


def _solve_ax_xb(
    a_transforms: Sequence[RigidTransform4],
    b_transforms: Sequence[RigidTransform4],
) -> tuple[RigidTransform4, float, float]:
    try:
        import numpy as np
    except ImportError as exc:
        raise RuntimeError(
            "hand-eye solving requires NumPy; install "
            "`subei-sbkit[calibration]` or `pip install numpy`"
        ) from exc
    if len(a_transforms) < 2 or len(a_transforms) != len(b_transforms):
        raise ValueError("hand-eye solving requires at least 2 motion pairs")

    rows: list[Any] = []
    for a, b in zip(a_transforms, b_transforms):
        ra = np.asarray(a.rotation, dtype=float).reshape(3, 3)
        rb = np.asarray(b.rotation, dtype=float).reshape(3, 3)
        rows.append(
            np.kron(np.eye(3), ra) - np.kron(rb.T, np.eye(3))
        )
    matrix = np.vstack(rows)
    _, singular_values, vh = np.linalg.svd(matrix, full_matrices=False)
    if (
        singular_values.size < 2
        or singular_values[-2] <= max(1e-9, singular_values[0] * 1e-8)
    ):
        raise ValueError(
            "motion is degenerate; capture at least two distinct rotation axes"
        )
    raw_rotation = vh[-1].reshape((3, 3), order="F")
    rotation = _rotation_from_numpy(raw_rotation, np).rotation

    rotation_matrix = np.asarray(rotation, dtype=float).reshape(3, 3)
    translation_rows: list[Any] = []
    translation_values: list[Any] = []
    for a, b in zip(a_transforms, b_transforms):
        ra = np.asarray(a.rotation, dtype=float).reshape(3, 3)
        rb = np.asarray(b.rotation, dtype=float).reshape(3, 3)
        ta = np.asarray(a.translation, dtype=float)
        tb = np.asarray(b.translation, dtype=float)
        translation_rows.append(ra - np.eye(3))
        translation_values.append(rotation_matrix @ tb - ta)
    translation = np.linalg.lstsq(
        np.vstack(translation_rows),
        np.concatenate(translation_values),
        rcond=None,
    )[0]
    solution = RigidTransform4(
        rotation=rotation,
        translation=tuple(float(value) for value in translation),
    )

    rotation_errors: list[float] = []
    translation_errors: list[float] = []
    for a, b in zip(a_transforms, b_transforms):
        left = a.multiply(solution)
        right = solution.multiply(b)
        residual = left.inverse().multiply(right)
        rotation_errors.append(
            math.degrees(
                math.acos(
                    max(
                        -1.0,
                        min(
                            1.0,
                            (
                                residual.rotation[0]
                                + residual.rotation[4]
                                + residual.rotation[8]
                                - 1.0
                            )
                            / 2.0,
                        ),
                    )
                )
            )
        )
        translation_errors.append(
            math.sqrt(sum(value * value for value in residual.translation))
        )
    return (
        solution,
        math.sqrt(sum(value * value for value in rotation_errors) / len(rotation_errors)),
        math.sqrt(
            sum(value * value for value in translation_errors)
            / len(translation_errors)
        ),
    )


# ── 4. 手眼求解（SVD 解 AX=XB）──
def solve_hand_eye(
    samples: Sequence[HandEyeSample],
    *,
    mode: str,
    camera_frame: str = "camera",
    reference_frame: str = "",
    camera: CameraIntrinsics | None = None,
) -> HandEyeCalibration:
    """Solve camera-to-tool or camera-to-base from synchronized poses."""

    normalized_mode = _text(mode, "mode").lower()
    if normalized_mode not in _HAND_EYE_MODES:
        raise ValueError(f"mode must be one of {sorted(_HAND_EYE_MODES)}")
    values = tuple(samples)
    if len(values) < 3:
        raise ValueError("hand-eye calibration requires at least 3 samples")
    if not all(isinstance(sample, HandEyeSample) for sample in values):
        raise ValueError("samples must contain HandEyeSample values")
    a_relative: list[RigidTransform4] = []
    b_relative: list[RigidTransform4] = []
    for first, second in zip(values, values[1:]):
        a_relative.append(
            second.base_to_tool.inverse().multiply(first.base_to_tool)
        )
        b_relative.append(
            second.target_to_camera.multiply(
                first.target_to_camera.inverse()
            )
        )

    if normalized_mode == EYE_IN_HAND:
        solution, rotation_rmse, translation_rmse = _solve_ax_xb(
            a_relative, b_relative
        )
        reference = reference_frame or "tool"
    else:
        camera_relative: list[RigidTransform4] = []
        tool_relative: list[RigidTransform4] = []
        for first, second in zip(values, values[1:]):
            camera_relative.append(
                first.target_to_camera.multiply(
                    second.target_to_camera.inverse()
                )
            )
            tool_relative.append(
                first.base_to_tool.multiply(
                    second.base_to_tool.inverse()
                )
            )
        solution, rotation_rmse, translation_rmse = _solve_ax_xb(
            camera_relative, tool_relative
        )
        reference = reference_frame or "base"

    return HandEyeCalibration(
        mode=normalized_mode,
        camera_frame=camera_frame,
        reference_frame=reference,
        camera_to_frame=solution,
        camera=camera,
        sample_count=len(values),
        rotation_rmse_deg=rotation_rmse,
        translation_rmse_m=translation_rmse,
        solver="ax_xb_svd",
    )


def _rotation_angle_deg(rotation: Sequence[float]) -> float:
    values = list(rotation)
    cosine = max(-1.0, min(1.0, (values[0] + values[4] + values[8] - 1.0) / 2.0))
    return math.degrees(math.acos(cosine))


# ── 5. 残差诊断与离群剔除 ──
def hand_eye_residuals(
    calibration: HandEyeCalibration,
    samples: Sequence[HandEyeSample],
) -> tuple[HandEyeResidual, ...]:
    """Break a hand-eye solution down per motion pair.

    Large residuals point at a bad board detection, a robot pose captured
    before/after the image, or a target that moved between captures — the
    usual suspects when a calibration "looks fine" but grabs are off.
    """

    values = tuple(samples)
    if len(values) < 2:
        raise ValueError("residual analysis requires at least 2 samples")
    if not all(isinstance(sample, HandEyeSample) for sample in values):
        raise ValueError("samples must contain HandEyeSample values")
    solution = calibration.camera_to_frame
    residuals: list[HandEyeResidual] = []
    for index, (first, second) in enumerate(zip(values, values[1:])):
        if calibration.mode == EYE_IN_HAND:
            a = second.base_to_tool.inverse().multiply(first.base_to_tool)
            b = second.target_to_camera.multiply(
                first.target_to_camera.inverse()
            )
        else:
            a = first.target_to_camera.multiply(
                second.target_to_camera.inverse()
            )
            b = first.base_to_tool.multiply(second.base_to_tool.inverse())
        residual = a.multiply(solution).inverse().multiply(
            solution.multiply(b)
        )
        residuals.append(
            HandEyeResidual(
                pair=f"{index}-{index + 1}",
                rotation_deg=_rotation_angle_deg(residual.rotation),
                translation_m=math.sqrt(
                    sum(value * value for value in residual.translation)
                ),
            )
        )
    return tuple(residuals)


def recalibrate_without_outliers(
    samples: Sequence[HandEyeSample],
    *,
    mode: str,
    camera_frame: str = "camera",
    reference_frame: str = "",
    camera: CameraIntrinsics | None = None,
    max_rotation_deg: float = 2.0,
    max_translation_m: float = 0.005,
    rounds: int = 2,
) -> HandEyeCalibration:
    """Solve, drop the worst capture, and solve again.

    A single bad capture can dominate a hand-eye solution, so each round drops
    the samples belonging to the largest motion-pair residual and re-solves.
    The returned calibration reports the surviving ``sample_count``.
    """

    current = tuple(samples)
    calibration = solve_hand_eye(
        current,
        mode=mode,
        camera_frame=camera_frame,
        reference_frame=reference_frame,
        camera=camera,
    )
    rotation_limit = _finite(max_rotation_deg, "max_rotation_deg")
    translation_limit = _finite(max_translation_m, "max_translation_m")
    if rotation_limit <= 0 or translation_limit <= 0:
        raise ValueError("outlier thresholds must be > 0")
    for _ in range(max(0, int(rounds))):
        if len(current) <= 3:
            break
        worst = max(
            hand_eye_residuals(calibration, current),
            key=lambda item: (item.translation_m, item.rotation_deg),
        )
        if (
            worst.translation_m <= translation_limit
            and worst.rotation_deg <= rotation_limit
        ):
            break
        flagged = sorted({int(part) for part in worst.pair.split("-")})
        if len(current) - len(flagged) < 3:
            flagged = flagged[:1]
        keep = set(flagged)
        kept = tuple(
            sample for index, sample in enumerate(current)
            if index not in keep
        )
        if len(kept) < 3:
            break
        current = kept
        calibration = solve_hand_eye(
            current,
            mode=mode,
            camera_frame=camera_frame,
            reference_frame=reference_frame,
            camera=camera,
        )
    return calibration


# ── 6. 坐标 / 位姿导出（TF / URDF / camera_info）──
def hand_eye_to_static_tf(
    calibration: HandEyeCalibration,
    *,
    parent: str = "",
    child: str = "",
) -> dict[str, Any]:
    """Describe a solved hand-eye transform as a ROS 2 static transform.

    ``camera_to_frame`` maps camera points into the reference frame, so the
    transform is published as ``parent = reference_frame`` ->
    ``child = camera_frame``, ready for ``static_transform_publisher``.
    """

    transform = calibration.camera_to_frame
    return {
        "parent": parent or calibration.reference_frame,
        "child": child or calibration.camera_frame,
        "translation": list(transform.translation),
        "quaternion": list(transform.as_quaternion()),
        "rpy": list(transform.as_rpy()),
        "mode": calibration.mode,
        "solver": calibration.solver,
    }


def static_tf_to_urdf(
    tf: Mapping[str, Any],
    *,
    joint_name: str = "camera_joint",
) -> str:
    """Render a static transform as a URDF fixed-joint snippet."""

    if not isinstance(tf, Mapping):
        raise ValueError("tf must be a mapping")
    name = _text(joint_name, "joint_name")
    parent = _text(str(tf.get("parent", "")), "parent")
    child = _text(str(tf.get("child", "")), "child")
    translation = " ".join(
        f"{_finite(value, 'translation'):.9g}"
        for value in tf.get("translation", ())
    )
    rpy = " ".join(
        f"{_finite(value, 'rpy'):.9g}" for value in tf.get("rpy", ())
    )
    return (
        f'<joint name="{name}" type="fixed">\n'
        f'  <parent link="{parent}"/>\n'
        f'  <child link="{child}"/>\n'
        f'  <origin xyz="{translation}" rpy="{rpy}"/>\n'
        "</joint>\n"
    )


def camera_info_yaml(
    camera: CameraIntrinsics,
    *,
    camera_name: str = "camera",
) -> str:
    """Render intrinsics as the YAML consumed by ``camera_info_manager``."""

    name = _text(camera_name, "camera_name")
    info = camera.as_ros_camera_info()
    coefficients = list(info["d"])
    payload = {
        "image_width": info["width"],
        "image_height": info["height"],
        "camera_name": name,
        "camera_matrix": {"rows": 3, "cols": 3, "data": info["k"]},
        "distortion_model": info["distortion_model"],
        "distortion_coefficients": {
            "rows": 1,
            "cols": len(coefficients),
            "data": coefficients,
        },
        "rectification_matrix": {"rows": 3, "cols": 3, "data": info["r"]},
        "projection_matrix": {"rows": 3, "cols": 4, "data": info["p"]},
    }
    return yaml.safe_dump(payload, allow_unicode=True, sort_keys=False)


def pair_samples_by_timestamp(
    image_stamps: Sequence[float],
    pose_stamps: Sequence[float],
    *,
    tolerance_s: float = 0.05,
) -> tuple[tuple[int, int, float], ...]:
    """Pair image and robot-pose timestamps by nearest neighbour.

    Images and joint states must be aligned before solving; pairs further
    apart than ``tolerance_s`` are dropped. Both sequences must be sorted
    ascending. Returns ``(image_index, pose_index, delta_s)`` triples.
    """

    stamps_a = [_finite(value, f"image_stamps[{index}]") for index, value in enumerate(image_stamps)]
    stamps_b = [_finite(value, f"pose_stamps[{index}]") for index, value in enumerate(pose_stamps)]
    tolerance = _finite(tolerance_s, "tolerance_s")
    if tolerance <= 0:
        raise ValueError("tolerance_s must be > 0")
    if not stamps_a or not stamps_b:
        return ()
    pairs: list[tuple[int, int, float]] = []
    cursor = 0
    for index, stamp in enumerate(stamps_a):
        while (
            cursor + 1 < len(stamps_b)
            and abs(stamps_b[cursor + 1] - stamp) <= abs(stamps_b[cursor] - stamp)
        ):
            cursor += 1
        delta = abs(stamps_b[cursor] - stamp)
        if delta <= tolerance:
            pairs.append((index, cursor, delta))
    return tuple(pairs)


# ── 7. 解析与序列化 ──
def parse_hand_eye_samples(source: Mapping[str, Any] | str | bytes) -> tuple[HandEyeSample, ...]:
    data: Any = source
    if not isinstance(source, Mapping):
        try:
            data = yaml.safe_load(source)
        except (UnicodeError, yaml.YAMLError) as exc:
            raise ValueError(f"invalid hand-eye sample YAML: {exc}") from exc
    if not isinstance(data, Mapping):
        raise ValueError("hand-eye sample root must be a mapping")
    unknown = set(data).difference({"schema_version", "samples"})
    if unknown:
        raise ValueError(
            "unknown sample document field(s): "
            + ", ".join(sorted(map(str, unknown)))
        )
    schema = data.get("schema_version", CALIBRATION_SCHEMA_VERSION)
    if schema != CALIBRATION_SCHEMA_VERSION:
        raise ValueError(f"unsupported sample schema_version: {schema!r}")
    raw_samples = data.get("samples")
    if not isinstance(raw_samples, Sequence) or isinstance(
        raw_samples, (str, bytes)
    ):
        raise ValueError("samples must be a list")
    if not raw_samples:
        raise ValueError("samples must not be empty")
    return tuple(
        HandEyeSample.from_mapping(item)
        for item in raw_samples
    )


def load_hand_eye_samples(path: str | Path) -> tuple[HandEyeSample, ...]:
    return parse_hand_eye_samples(Path(path).read_text(encoding="utf-8"))


def write_hand_eye_samples(
    samples: Iterable[HandEyeSample],
    path: str | Path,
) -> None:
    values = tuple(samples)
    if not values:
        raise ValueError("samples must not be empty")
    if not all(isinstance(sample, HandEyeSample) for sample in values):
        raise ValueError("samples must contain HandEyeSample values")
    parsed = parse_hand_eye_samples(
        {"schema_version": CALIBRATION_SCHEMA_VERSION, "samples": [s.as_dict() for s in values]}
    )
    text = yaml.safe_dump(
        {
            "schema_version": CALIBRATION_SCHEMA_VERSION,
            "samples": [sample.as_dict() for sample in parsed],
        },
        allow_unicode=True,
        sort_keys=False,
    )
    atomic_write_text(str(path), text)


def parse_calibration(
    source: Mapping[str, Any] | str | bytes,
) -> HandEyeCalibration:
    data: Any = source
    if not isinstance(source, Mapping):
        try:
            data = yaml.safe_load(source)
        except (UnicodeError, yaml.YAMLError) as exc:
            raise ValueError(f"invalid calibration YAML: {exc}") from exc
    if not isinstance(data, Mapping):
        raise ValueError("calibration root must be a mapping")
    return HandEyeCalibration.from_mapping(data)


def load_calibration(path: str | Path) -> HandEyeCalibration:
    return parse_calibration(Path(path).read_text(encoding="utf-8"))


def write_calibration(
    calibration: HandEyeCalibration,
    path: str | Path,
) -> None:
    if not isinstance(calibration, HandEyeCalibration):
        raise ValueError("calibration must be a HandEyeCalibration")
    text = yaml.safe_dump(
        calibration.as_dict(),
        allow_unicode=True,
        sort_keys=False,
    )
    atomic_write_text(str(path), text)


def write_calibration_json(
    calibration: HandEyeCalibration,
    path: str | Path,
) -> None:
    if not isinstance(calibration, HandEyeCalibration):
        raise ValueError("calibration must be a HandEyeCalibration")
    atomic_write_json(str(path), calibration.as_dict())


def solve_samples_file(
    path: str | Path,
    *,
    mode: str,
    camera_frame: str = "camera",
    reference_frame: str = "",
    camera_path: str | Path | None = None,
) -> HandEyeCalibration:
    camera = None
    if camera_path:
        camera_data = yaml.safe_load(
            Path(camera_path).read_text(encoding="utf-8")
        )
        if isinstance(camera_data, Mapping) and "camera" in camera_data:
            camera_data = camera_data["camera"]
        camera = CameraIntrinsics.from_mapping(camera_data)
    return solve_hand_eye(
        load_hand_eye_samples(path),
        mode=mode,
        camera_frame=camera_frame,
        reference_frame=reference_frame,
        camera=camera,
    )


# ── 8. 命令行入口 ──
def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("samples", help="YAML/JSON hand-eye samples; '-' for stdin")
    parser.add_argument(
        "--mode",
        choices=sorted(_HAND_EYE_MODES),
        required=True,
    )
    parser.add_argument("--output", help="write calibration YAML; default stdout")
    parser.add_argument("--camera-frame", default="camera")
    parser.add_argument("--reference-frame", default="")
    parser.add_argument("--camera", help="optional camera intrinsics YAML/JSON")
    parser.add_argument(
        "--format",
        choices=("yaml", "json"),
        help="output format; inferred from --output suffix, default yaml",
    )
    args = parser.parse_args(argv)
    try:
        if args.samples == "-":
            samples = parse_hand_eye_samples(sys.stdin.read())
            camera = None
            if args.camera:
                camera_data = yaml.safe_load(
                    Path(args.camera).read_text(encoding="utf-8")
                )
                if isinstance(camera_data, Mapping) and "camera" in camera_data:
                    camera_data = camera_data["camera"]
                camera = CameraIntrinsics.from_mapping(camera_data)
            calibration = solve_hand_eye(
                samples,
                mode=args.mode,
                camera_frame=args.camera_frame,
                reference_frame=args.reference_frame,
                camera=camera,
            )
        else:
            calibration = solve_samples_file(
                args.samples,
                mode=args.mode,
                camera_frame=args.camera_frame,
                reference_frame=args.reference_frame,
                camera_path=args.camera,
            )
        output_format = args.format or (
            "json"
            if args.output and Path(args.output).suffix.lower() == ".json"
            else "yaml"
        )
        if args.output and output_format == "json":
            write_calibration_json(calibration, args.output)
        elif args.output:
            write_calibration(calibration, args.output)
        elif output_format == "json":
            print(json.dumps(calibration.as_dict(), ensure_ascii=False, indent=2))
        else:
            print(
                yaml.safe_dump(
                    calibration.as_dict(),
                    allow_unicode=True,
                    sort_keys=False,
                ),
                end="",
            )
    except (OSError, ValueError, RuntimeError) as exc:
        print(str(exc), file=sys.stderr)
        return 2
    return 0


__all__ = [
    "CALIBRATION_SCHEMA_VERSION",
    "EYE_IN_HAND",
    "EYE_TO_HAND",
    "CameraIntrinsics",
    "CameraPoint3D",
    "HandEyeCalibration",
    "HandEyeResidual",
    "HandEyeSample",
    "RigidTransform4",
    "camera_info_yaml",
    "hand_eye_residuals",
    "hand_eye_to_static_tf",
    "load_calibration",
    "load_hand_eye_samples",
    "main",
    "pair_samples_by_timestamp",
    "parse_calibration",
    "parse_hand_eye_samples",
    "recalibrate_without_outliers",
    "solve_hand_eye",
    "static_tf_to_urdf",
    "solve_samples_file",
    "write_calibration",
    "write_calibration_json",
    "write_hand_eye_samples",
]


if __name__ == "__main__":
    sys.exit(main())
