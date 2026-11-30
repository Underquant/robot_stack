"""速贝ROS2功能包 — 状态管理、Action、核心桥接、SLAM

每个子模块 .py 文件编译为独立 .so，本包 __init__.py 保持源码作为入口。
"""

# Windows 无 ROS2 环境：先安装 rclpy / ROS 消息模拟桩（真实 rclpy 存在时无副作用），
# 使 SIMULATION_MODE 下 Web 后端可在本机启动。
from . import _roscompat  # noqa: F401

# ── config 常量 ──
from .config import (
    DEVICE_ID, ROBOT_NAME, ROBOT_TYPE, ROBOT_MODEL,
    DEVICE_NO,
    DATA_DIR, MAP_SAVE_DIR, LOG_DIR, ROS_LOG_DIR,
    APP_VERSION,
    MapPointsFileName, MapAreasFileName, MapBoundaryFileName,
    MapPointType, MapAreaType,
    SIMULATION_MODE,
    init_config, config_file, set_config_file,
    apply_robot_type, on_robot_type_change, set_device_no,
)

# ── state（状态管理）──
from .state import (
    robot_state, RobotMode, RobotStatus,
    robot_err, ErrorLevel,
    robot_msg,
    build_status_data, log_move_action, log_stop_action,
    quaternion_to_yaw, get_mode_direction,
    sanitize_float, sanitize_floats,
)

# ── utils（工具函数）──
from .utils.map_converter import (
    parse_pgm, pgm_to_occupancy, encode_occupancy, parse_map_yaml,
    parse_origin, DEFAULT_MAP_ORIGIN, DEFAULT_MAP_RESOLUTION,
    pixel_to_world, world_to_pixel,
    downsample_occupancy, fit_occupancy_size,
    generate_thumbnail, generate_all_thumbnails,
)
from .utils.map_post_gen import run_post_gen

# ── QoS / 就绪等待 / 诊断 ──
from .qos import (
    QOS_COMMAND, QOS_MAP, QOS_SENSOR_DATA, QOS_STATUS, QosSpec,
    qos_compatibility_issues, qos_compatible, qos_for_name,
)
from .waits import (
    normalize_ros_name, wait_until, wait_for_action_server,
    wait_for_graph_node, wait_for_graph_service, wait_for_graph_topic,
)
from .diagnostics import (
    RosGraphSnapshot, RosHealthReport, collect_graph_snapshot, diagnose_ros,
    diagnose_endpoint_profile_live,
)
from .endpoints import (
    ENDPOINT_PROFILE_SCHEMA_VERSION,
    RosActionBinding, RosEndpointProfile, RosServiceBinding, RosTopicBinding,
    load_endpoint_profiles, parse_endpoint_profiles, write_endpoint_profiles,
)
from .freshness import TopicFreshnessTracker
from .calibration import (
    CALIBRATION_SCHEMA_VERSION, EYE_IN_HAND, EYE_TO_HAND,
    CameraIntrinsics, CameraPoint3D, HandEyeCalibration, HandEyeResidual,
    HandEyeSample, RigidTransform4, camera_info_yaml, hand_eye_residuals,
    hand_eye_to_static_tf, load_calibration, load_hand_eye_samples,
    pair_samples_by_timestamp, parse_calibration, parse_hand_eye_samples,
    recalibrate_without_outliers, solve_hand_eye, solve_samples_file,
    static_tf_to_urdf, write_calibration, write_calibration_json,
    write_hand_eye_samples,
)
from .camera_calibration import (
    CharucoBoardSpec, ChessboardSpec, IntrinsicsCalibrationResult,
    MarkerTargetSpec, RejectedCalibrationImage, TargetPoseObservation,
    build_hand_eye_sample, detect_marker_corners, detect_marker_target,
    calibrate_fisheye_from_chessboard, calibrate_fisheye_from_points,
    calibrate_intrinsics_from_charuco, calibrate_intrinsics_from_chessboard,
    calibrate_intrinsics_from_points, collect_chessboard_views,
    compare_hand_eye_methods, depth_to_point_cloud, detect_charuco_corners,
    detect_charuco_target, detect_chessboard_target,
    hand_eye_method_agreement, optimal_camera_matrix, solve_hand_eye_opencv,
    target_pose_from_corners, target_pose_from_correspondences,
    undistort_image, write_point_cloud_ply,
)
from .grasp_planning import (
    MarkerGraspPlan, plan_marker_grasp, plan_marker_grasp_pose,
)
from .arm_plane_trajectory import (
    MM_PER_M, PlanePath, PlanePoint, PlaneShape, PlaneTrajectory,
    PlaneTrajectoryPoint, build_plane_trajectory, cumulative_distances,
    plane_point_from_mm, plane_time_table,
)
from .action_protocol import (
    ActionFeedback, ActionOutcome, ActionProtocolAdapter, JsonActionAdapter,
    decode_action_feedback, decode_action_outcome,
)
from .map_artifact import (
    MANIFEST_NAME, MANIFEST_SCHEMA_VERSION, MapArtifact, MapValidationIssue,
    MapValidationReport, manifest_matches, read_map_manifest,
    validate_map_artifact, write_map_manifest,
)
from .hardware import (
    ActuatorController, ActuatorState, ChassisController, ChassisState,
    HardwareRegistry, MockActuator, MockChassisController, Pose2D,
    VelocityCommand,
)
from .motion_safety import (
    MotionLimits, MotionSafetyDecision, MotionSafetySupervisor,
    apply_safety_command,
)
from .motion_authority import (
    MOTION_AUTHORITY, SOURCE_JOB, SOURCE_MANUAL, SOURCE_NAVIGATION,
    MotionAuthority, MotionClaim, MotionLease,
)

# ── actions（Action 客户端）──
from .actions import (
    ActionClientBase,
    send_loc_command, CMD_LOC_START, CMD_LOC_CANCEL, CMD_LOC_SWITCH, CMD_LOC_REPUBLISH,
    send_nav_command, CMD_NAV_GOTO, CMD_NAV_STOP,
    send_region_command,
    CMD_REGION_PUBLISH, CMD_REGION_VARIANT, CMD_REGION_START, CMD_REGION_STOP,
    CMD_REGION_RESUME, CMD_REGION_CLEAR, CMD_REGION_PARAMS, CMD_REGION_OBSTACLE,
    CMD_REGION_ABORT,
    send_slam_command,
    CMD_START_MAPPING, CMD_STOP_MAPPING, CMD_SAVE_MAP,
    load_map_from_file,
    check_action_timeout,
)

# ── core 核心层 ──
from .core import (
    ros_bridge, ros_lifecycle, ros_twist,
)
from .core.ros_bridge import (
    get_map_pose, get_raw_map_pose, get_odom, get_chassis_fb,
    set_nav_goal, cancel_nav,
)
from .core.ros_bridge import set_robot_mode as set_mode
from .core.ros_lifecycle import (
    init_ros, start_executor, stop_executor, is_ros_healthy, restart_ros,
    get_ros_health_report, get_ros2_info,
)
from .core.ros_slam import (
    get_slam_status, get_save_status, start_slam, stop_slam, stop_slam_without_save, save_map, list_maps, delete_map, rename_map,
    update_map_cache_counts, add_start_end_points,
)
from .core.mapping_preflight import assess_mapping_sensors
from .core.slam_pose import ResolvedPose, read_slam_functional_start, resolve_end_pose, resolve_start_pose

__all__ = [
    # ── 配置 / 状态 / 地图常量 ──
    'DEVICE_ID', 'ROBOT_NAME', 'ROBOT_TYPE', 'ROBOT_MODEL', 'DEVICE_NO',
    'DATA_DIR', 'MAP_SAVE_DIR', 'LOG_DIR', 'ROS_LOG_DIR', 'APP_VERSION',
    'SIMULATION_MODE',
    'MapPointsFileName', 'MapAreasFileName', 'MapBoundaryFileName',
    'MapPointType', 'MapAreaType',
    'robot_state', 'RobotMode', 'RobotStatus',
    'robot_err', 'ErrorLevel', 'robot_msg',
    'build_status_data', 'log_move_action', 'log_stop_action',
    'quaternion_to_yaw', 'get_mode_direction',
    'sanitize_float', 'sanitize_floats',

    # ── 地图 / PGM 工具 ──
    'parse_pgm', 'pgm_to_occupancy', 'encode_occupancy', 'parse_map_yaml',
    'parse_origin', 'DEFAULT_MAP_ORIGIN', 'DEFAULT_MAP_RESOLUTION',
    'pixel_to_world', 'world_to_pixel',
    'downsample_occupancy', 'fit_occupancy_size',
    'generate_thumbnail', 'generate_all_thumbnails',

    # ── QoS / 等待 / 图诊断 ──
    'QosSpec', 'QOS_SENSOR_DATA', 'QOS_COMMAND', 'QOS_STATUS', 'QOS_MAP',
    'qos_for_name', 'qos_compatible', 'qos_compatibility_issues',
    'normalize_ros_name', 'wait_until', 'wait_for_graph_topic',
    'wait_for_graph_service', 'wait_for_graph_node', 'wait_for_action_server',
    'RosGraphSnapshot', 'RosHealthReport', 'collect_graph_snapshot', 'diagnose_ros',
    'diagnose_endpoint_profile_live',
    'get_ros_health_report', 'get_ros2_info',
    'RosTopicBinding', 'RosServiceBinding', 'RosActionBinding', 'RosEndpointProfile',
    'ENDPOINT_PROFILE_SCHEMA_VERSION', 'parse_endpoint_profiles',
    'load_endpoint_profiles', 'write_endpoint_profiles',
    'TopicFreshnessTracker',

    # ── Action 客户端 ──
    'ActionClientBase',
    'send_loc_command', 'CMD_LOC_START', 'CMD_LOC_CANCEL', 'CMD_LOC_SWITCH', 'CMD_LOC_REPUBLISH',
    'send_nav_command', 'CMD_NAV_GOTO', 'CMD_NAV_STOP',
    'send_region_command',
    'CMD_REGION_PUBLISH', 'CMD_REGION_VARIANT', 'CMD_REGION_START', 'CMD_REGION_STOP',
    'CMD_REGION_RESUME', 'CMD_REGION_CLEAR', 'CMD_REGION_PARAMS', 'CMD_REGION_OBSTACLE',
    'CMD_REGION_ABORT',
    'send_slam_command', 'CMD_START_MAPPING', 'CMD_STOP_MAPPING', 'CMD_SAVE_MAP',
    'load_map_from_file', 'check_action_timeout',

    # ── core 桥接（地图/里程计/模式/SLAM 生命周期）──
    'ros_bridge', 'ros_lifecycle', 'ros_twist',
    'get_map_pose', 'get_raw_map_pose', 'get_odom', 'get_chassis_fb',
    'init_ros', 'start_executor', 'stop_executor', 'is_ros_healthy', 'restart_ros',
    'get_slam_status', 'get_save_status', 'start_slam', 'stop_slam', 'stop_slam_without_save',
    'save_map', 'list_maps', 'delete_map', 'rename_map', 'update_map_cache_counts',
    'add_start_end_points', 'assess_mapping_sensors',
    'ResolvedPose', 'read_slam_functional_start', 'resolve_start_pose', 'resolve_end_pose',
    'set_nav_goal', 'cancel_nav', 'set_mode',

    # ── 相机内参 / 手眼标定核心（calibration.py）──
    'CALIBRATION_SCHEMA_VERSION', 'EYE_IN_HAND', 'EYE_TO_HAND',
    'CameraPoint3D', 'CameraIntrinsics', 'RigidTransform4',
    'HandEyeSample', 'HandEyeCalibration', 'HandEyeResidual', 'solve_hand_eye',
    'parse_hand_eye_samples', 'load_hand_eye_samples',
    'write_hand_eye_samples', 'parse_calibration', 'load_calibration',
    'write_calibration', 'solve_samples_file', 'write_calibration_json',
    'camera_info_yaml', 'hand_eye_residuals', 'hand_eye_to_static_tf',
    'recalibrate_without_outliers', 'pair_samples_by_timestamp', 'static_tf_to_urdf',

    # ── 相机图像标定（camera_calibration.py）──
    'ChessboardSpec', 'CharucoBoardSpec', 'IntrinsicsCalibrationResult',
    'RejectedCalibrationImage', 'TargetPoseObservation',
    'calibrate_intrinsics_from_chessboard',
    'calibrate_intrinsics_from_points', 'collect_chessboard_views',
    'calibrate_intrinsics_from_charuco',
    'calibrate_fisheye_from_chessboard', 'calibrate_fisheye_from_points',
    'target_pose_from_corners', 'target_pose_from_correspondences',
    'detect_chessboard_target', 'detect_charuco_corners', 'detect_charuco_target',
    'MarkerTargetSpec', 'detect_marker_corners', 'detect_marker_target',
    'optimal_camera_matrix', 'undistort_image',
    'depth_to_point_cloud', 'write_point_cloud_ply',
    'build_hand_eye_sample', 'solve_hand_eye_opencv',
    'compare_hand_eye_methods', 'hand_eye_method_agreement',

    # ── 抓取规划（grasp_planning.py）──
    'MarkerGraspPlan', 'plan_marker_grasp', 'plan_marker_grasp_pose',

    # ── 机械臂墙面平面轨迹（arm_plane_trajectory.py：纯几何 / 节拍，SI）──
    'MM_PER_M', 'PlanePath', 'PlanePoint', 'PlaneShape', 'PlaneTrajectory',
    'PlaneTrajectoryPoint', 'build_plane_trajectory', 'cumulative_distances',
    'plane_point_from_mm', 'plane_time_table',

    # ── 动作协议 / 地图产物 ──
    'ActionFeedback', 'ActionOutcome', 'ActionProtocolAdapter', 'JsonActionAdapter',
    'decode_action_feedback', 'decode_action_outcome',
    'MANIFEST_NAME', 'MANIFEST_SCHEMA_VERSION', 'MapArtifact',
    'MapValidationIssue', 'MapValidationReport', 'validate_map_artifact',
    'write_map_manifest', 'read_map_manifest', 'manifest_matches',

    # ── 硬件 / 运动安全 / 运动权限 ──
    'Pose2D', 'VelocityCommand', 'ChassisState', 'ActuatorState',
    'ChassisController', 'ActuatorController', 'MockChassisController',
    'MockActuator', 'HardwareRegistry',
    'MotionLimits', 'MotionSafetyDecision', 'MotionSafetySupervisor',
    'apply_safety_command',
    'MOTION_AUTHORITY', 'SOURCE_MANUAL', 'SOURCE_NAVIGATION', 'SOURCE_JOB',
    'MotionAuthority', 'MotionClaim', 'MotionLease',

    # ── 配置 / 工作区（延迟导入，见 __getattr__）──
    'init_config', 'config_file', 'set_config_file',
    'apply_robot_type', 'on_robot_type_change', 'set_device_no',
    'run_post_gen',
    'CalibrationQualityPolicy', 'CalibrationQualityReport',
    'assess_calibration', 'write_calibration_report',
    'RosPackageInfo', 'RosWorkspaceIssue', 'RosWorkspaceReport',
    'discover_package_files', 'validate_ros_workspace',
]


_WORKSPACE_EXPORTS = {
    'RosPackageInfo',
    'RosWorkspaceIssue',
    'RosWorkspaceReport',
    'discover_package_files',
    'validate_ros_workspace',
}

_CALIBRATION_REPORT_EXPORTS = {
    'CalibrationQualityPolicy',
    'CalibrationQualityReport',
    'assess_calibration',
    'write_calibration_report',
}


def __getattr__(name):
    if name in _CALIBRATION_REPORT_EXPORTS:
        from . import calibration_report

        value = getattr(calibration_report, name)
        globals()[name] = value
        return value
    if name in _WORKSPACE_EXPORTS:
        from . import workspace

        value = getattr(workspace, name)
        globals()[name] = value
        return value
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


def __dir__():
    return sorted(set(globals()) | set(__all__))
