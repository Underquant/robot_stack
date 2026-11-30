"""
标记目标 → 抓取位姿规划（眼在手外）。

把 ``detect_marker_target`` 得到的标记位姿，转换成机械臂末端（TCP）应到达的
「接近位姿」与「抓取位姿」。本模块只做位姿数学，不涉及逆运动学或具体机械臂
驱动；机械臂侧拿到目标位姿后自行做逆解与运动。

坐标系约定（ROS / OpenCV 光学约定）：
- 相机光轴 +Z 朝前，+X 右，+Y 下
- 假设 TCP 的 +Z 是夹爪接近 / 开合轴（多数夹爪如此）
- 抓取时让 TCP 的 +Z 对齐标记平面法线（标记局部 +Z），沿该法线接近
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Literal

from .calibration import HandEyeCalibration, RigidTransform4

_AXES = {
    "x": (1.0, 0.0, 0.0),
    "-x": (-1.0, 0.0, 0.0),
    "y": (0.0, 1.0, 0.0),
    "-y": (0.0, -1.0, 0.0),
    "z": (0.0, 0.0, 1.0),
    "-z": (0.0, 0.0, -1.0),
}


@dataclass(frozen=True)
class MarkerGraspPlan:
    """一次标记抓取的位姿方案。"""

    marker_in_camera: RigidTransform4
    pre_grasp: RigidTransform4
    grasp: RigidTransform4
    marker_in_base: RigidTransform4 | None = None


def _rotate(rotation: tuple[float, ...], vector: tuple[float, float, float]):
    return (
        rotation[0] * vector[0] + rotation[1] * vector[1] + rotation[2] * vector[2],
        rotation[3] * vector[0] + rotation[4] * vector[1] + rotation[5] * vector[2],
        rotation[6] * vector[0] + rotation[7] * vector[1] + rotation[8] * vector[2],
    )


def plan_marker_grasp_pose(
    marker_in_camera: RigidTransform4,
    *,
    pre_grasp_distance: float = 0.08,
    grasp_offset: tuple[float, float, float] = (0.0, 0.0, 0.0),
    approach_axis: Literal["x", "-x", "y", "-y", "z", "-z"] = "z",
) -> tuple[RigidTransform4, RigidTransform4]:
    """
    由标记在相机系的位姿，计算 (pre_grasp, grasp)，均在相机系下。

    Args:
        marker_in_camera:   标记相对相机的位姿
        pre_grasp_distance: 接近位姿相对抓取位姿沿法线后退的距离（米）
        grasp_offset:       抓取点相对标记中心的局部偏移（米）；如抬高到标记上方
        approach_axis:      沿标记的哪个局部轴接近，默认 ``z``（标记法线）
    """
    if pre_grasp_distance < 0:
        raise ValueError("pre_grasp_distance must be >= 0")
    if approach_axis not in _AXES:
        raise ValueError(f"unknown approach_axis: {approach_axis}")
    if len(grasp_offset) != 3:
        raise ValueError("grasp_offset must be a 3-tuple")

    marker_r = marker_in_camera.rotation
    marker_t = marker_in_camera.translation
    offset = tuple(float(value) for value in grasp_offset)
    world_offset = _rotate(marker_r, offset)
    grasp_t = (
        marker_t[0] + world_offset[0],
        marker_t[1] + world_offset[1],
        marker_t[2] + world_offset[2],
    )
    grasp = RigidTransform4(marker_r, grasp_t)

    retreat = _rotate(marker_r, _AXES[approach_axis])
    pre_t = (
        grasp_t[0] - retreat[0] * pre_grasp_distance,
        grasp_t[1] - retreat[1] * pre_grasp_distance,
        grasp_t[2] - retreat[2] * pre_grasp_distance,
    )
    pre_grasp = RigidTransform4(marker_r, pre_t)
    return pre_grasp, grasp


def plan_marker_grasp(
    marker_in_camera: RigidTransform4,
    *,
    base_transform: RigidTransform4 | HandEyeCalibration | None = None,
    pre_grasp_distance: float = 0.08,
    grasp_offset: tuple[float, float, float] = (0.0, 0.0, 0.0),
    approach_axis: Literal["x", "-x", "y", "-y", "z", "-z"] = "z",
) -> MarkerGraspPlan:
    """
    规划一次标记抓取。

    Args:
        marker_in_camera: 标记相对相机的位姿（来自 ``detect_marker_target``）
        base_transform:   相机系 → 基座系的变换；传 ``RigidTransform4`` 或
                          ``HandEyeCalibration``（取其 ``camera_to_frame``）。
                          眼在手内时，请传入「当前」相机→基座变换。
        pre_grasp_distance: 接近位姿相对抓取位姿沿法线后退距离（米）
        grasp_offset:     抓取点相对标记中心的局部偏移（米）
        approach_axis:    沿标记哪个局部轴接近，默认 ``z``（标记法线）
    """
    pre_grasp, grasp = plan_marker_grasp_pose(
        marker_in_camera,
        pre_grasp_distance=pre_grasp_distance,
        grasp_offset=grasp_offset,
        approach_axis=approach_axis,
    )
    marker_in_base = None
    if base_transform is not None:
        transform = (
            base_transform.camera_to_frame
            if isinstance(base_transform, HandEyeCalibration)
            else base_transform
        )
        if not isinstance(transform, RigidTransform4):
            raise TypeError(
                "base_transform must be RigidTransform4 or HandEyeCalibration"
            )
        marker_in_base = transform.multiply(marker_in_camera)
    return MarkerGraspPlan(
        marker_in_camera=marker_in_camera,
        pre_grasp=pre_grasp,
        grasp=grasp,
        marker_in_base=marker_in_base,
    )
