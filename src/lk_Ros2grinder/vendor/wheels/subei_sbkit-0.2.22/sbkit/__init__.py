"""sbkit —— 机器人主控后端通用库。

按能力域分为 10 个子包：
    common  日志 / 配置 / 认证 / 响应 / 时间 / 后台任务 / HTTP / 通用工具
    commonDb 自研 ORM（SQLite）
    commonIot MQTT 客户端 + 设备号 + 报文信封
    commonAi LLM / TTS / Vision / YOLO / Pipeline
    ros     ROS2 交互骨架
    cloud   云端协议框架（RRPC / 字段元数据 / 离线补发 / 告警 / OTA）
    web     FastAPI 工程骨架
    models  机型 profile 加载 + 业务模块插件注册表
    ros_pkg ROS2 侧包骨架
    deploy  Cython 保护 / OTA / 一键安装 / 打包工具

本库不得出现机型名词，不得 import 上层工程模块；配置一律由调用方注入。

导入代价：`import sbkit` **不加载任何子包**，对外符号按 PEP 562 惰性解析
（首次取用时才 import 对应子包并缓存）。只用 `sbkit.log` 的 deploy 脚本、
车机小工具不再被迫拉起 FastAPI / MQTT / ROS2 栈。
`from sbkit import *`、`sbkit.<子包>`、`from sbkit import <符号>` 三种用法语义不变。
"""

import importlib

__version__ = "0.2.22"

# ── 可直接取用的子包（含未列入 __all__ 的 ros_pkg / deploy）──
_SUBMODULES = frozenset({
    "common",
    "commonDb",
    "commonIot",
    "commonAi",
    "ros",
    "cloud",
    "web",
    "models",
    "ros_pkg",
    "deploy",
})

# 顶层星号导出只收录高频入口；领域内的完整 API 仍从对应子包获取。
_STAR_EXPORT_SUBMODULES = ("ros", "cloud", "web")

# ── 符号 → 所属子包；这张表是顶层公开导出的唯一事实来源 ──
_LAZY: dict[str, str] = {}


def _bind(names: str, sub: str) -> None:
    for _n in names.split():
        owner = _LAZY.get(_n)
        if owner is not None:
            raise RuntimeError(
                f"duplicate sbkit export {_n!r}: declared by {owner!r} and {sub!r}"
            )
        _LAZY[_n] = sub


_bind("""log log_exception ok_result err_result page_result node_unavailable
         hash_password verify_password create_access_token decode_token
         get_current_user get_optional_user get_current_user_safe
         CONFIG_FILE_ENV ConfigError current_config_path
         get_config get_config_int get_config_float get_config_bool get_config_path
         get_config_path_relative get_project_root set_project_root
         set_config_file reload_config reset_config_cache read_config_file
         atomic_write_json atomic_write_text read_json write_json
         json_value json_object
         DATETIME_FMT fmt_datetime to_local_iso
         ExponentialBackoff RetryPolicy retry_sync retry_async
         CircuitBreaker CircuitOpenError CircuitSnapshot CircuitState
         TokenBucket RateLimitTimeout RateLimitSnapshot
         ProtectedCaller ProtectedCallSnapshot
         ProtectedHttpClient RetryableHttpStatus is_idempotent_http_method
         retry_upload_loop DurableJsonQueue
         find_matching_processes
         ParameterCompletion ParameterCompleter ParameterIssue
         coerce_parameter_value validate_parameter_value
         ResponseCacheEntry build_response_cache_entry accepts_gzip
         DEFAULT_CONNECT_TIMEOUT DEFAULT_READ_TIMEOUT
         http_ready endpoint request_json post_json put_bytes build_multipart post_multipart
         UploadAttemptState response_message is_accepted_response
         is_permanent_client_error is_retryable_http_status accepted_all
         NetworkManagerWifi WifiManagerError
         LocationFix LocationResolver parse_nmea_fix scan_wifi_access_points
         split_nmcli_line valid_coordinate wifi_signal_to_dbm
         LOCK_SCHEMA_VERSION build_version_lock check_version_lock
         sha256_file sha256_tree write_version_lock""", "common")

_bind("""Table Column ColumnDescriptor get_entity_columns EntityUtils get_entity_utils
         get_db BaseEntity IdGenerator generate_id DatabaseManager QueryBuilder Queryable
         DATABASE_METRICS DatabaseMetrics
         query UserEntity SysLogEntity SysLogErrEntity SysAppCrashEntity
         backup_database restore_database database_report
         SysParamEntity SysParamGroupEntity COMMON_ENTITIES""", "commonDb")

_bind("""generate_device_no get_device_no MqttSettings init_mqtt stop_mqtt is_connected
         is_offline get_link_status set_message_callback set_connect_callback
         set_robot_name set_robot_type set_device_no subscribe_raw publish_raw
         publish_push subscribe publish publish_status publish_online util_iso_time
         MqttMessageType MqttResponse util_section util_group util_field
         util_sel_field util_status_field
         DEFAULT_MAX_PAYLOAD_BYTES MqttCommandCapability MqttCommandKind
         MqttCommandRoute MqttErrorCode MqttIdentity
         MqttMessageIdGenerator MqttPublishCapability MqttProtocolError
         MqttPushType MqttSubscriptionCapability
         RrpcDirection RrpcMessage RrpcTopics decode_mqtt_payload
         build_mqtt_envelope build_subscribe_list_data classify_mqtt_command
         mqtt_iso_time
         parse_rrpc_message parse_rrpc_request parse_rrpc_response
         DEDUP_MAX_ENTRIES DEDUP_TTL_SEC RequestDedup
         RrpcProcessedRequest RrpcRequestProcessor
         MAX_MQTT_TOPIC_BYTES MqttTopicError MqttTopicRouter mqtt_topic_matches
         validate_mqtt_topic validate_mqtt_topic_filter
         DEFAULT_MAX_PENDING DEFAULT_REQUEST_TIMEOUT RrpcPendingSnapshot
         RrpcRequestCancelled RrpcRequestTracker RrpcTimeoutError RrpcTrackerFull
         MqttSubscription MqttSubscriptionRegistry
         AdaptiveVideoQuality HttpSdpSignaler MqttPushSession PushCommandResult PushSnapshot
         PushState PushTransport QualityDecision StreamMetrics StreamPushCommand
         SdpAnswer SdpSignalError VideoProfile parse_stream_push_command""", "commonIot")

_bind("""LLMClient create_llm_client get_llm_client util_summarize util_translate
         util_sentiment SpeechClient create_speech_client get_speech_client
         VisionClient create_vision_client get_vision_client YoloClient
         create_yolo_client get_yolo_client GraspDetector create_grasp_detector
         get_grasp_detector PipelineStep PipelineConfig PipelineRunner grasp_preset
         load_config_from_json load_config_from_file create_pipeline
         VisionRecognizer CameraVision""", "commonAi")

_bind("""apply_profile current_profile current_robot_type lidars_file load_lidars
         models_dir resolve_lidar resolve_model rollback_profile set_models_dir
         register_module get_module enabled_modules all_modules clear_modules""", "models")

_bind("""ROBOT_TYPE ROBOT_MODEL SIMULATION_MODE APP_VERSION init_config config_file
         apply_robot_type robot_state RobotMode RobotStatus robot_err
         build_status_data init_ros start_executor stop_executor is_ros_healthy
         restart_ros send_loc_command send_nav_command send_region_command
         send_slam_command set_nav_goal cancel_nav set_mode
         QosSpec QOS_SENSOR_DATA QOS_COMMAND QOS_STATUS QOS_MAP
         qos_for_name qos_compatible qos_compatibility_issues
         normalize_ros_name wait_until wait_for_graph_topic wait_for_graph_service
         wait_for_graph_node wait_for_action_server
         RosGraphSnapshot RosHealthReport collect_graph_snapshot diagnose_ros
         get_ros_health_report diagnose_endpoint_profile_live
         RosTopicBinding RosServiceBinding RosActionBinding RosEndpointProfile
         ENDPOINT_PROFILE_SCHEMA_VERSION parse_endpoint_profiles
         load_endpoint_profiles write_endpoint_profiles TopicFreshnessTracker
         CALIBRATION_SCHEMA_VERSION EYE_IN_HAND EYE_TO_HAND CameraPoint3D
         CameraIntrinsics RigidTransform4 HandEyeSample HandEyeCalibration
         solve_hand_eye parse_hand_eye_samples load_hand_eye_samples
         write_hand_eye_samples parse_calibration load_calibration
         write_calibration write_calibration_json solve_samples_file
         CalibrationQualityPolicy CalibrationQualityReport assess_calibration
         write_calibration_report
         ChessboardSpec IntrinsicsCalibrationResult RejectedCalibrationImage
         TargetPoseObservation calibrate_intrinsics_from_chessboard
         calibrate_intrinsics_from_points detect_chessboard_target
         target_pose_from_corners build_hand_eye_sample
         ActionFeedback ActionOutcome ActionProtocolAdapter JsonActionAdapter
         decode_action_feedback decode_action_outcome ActionClientBase
         MANIFEST_NAME MANIFEST_SCHEMA_VERSION MapArtifact MapValidationIssue
         MapValidationReport validate_map_artifact write_map_manifest
         read_map_manifest manifest_matches
         Pose2D VelocityCommand ChassisState ActuatorState
         ChassisController ActuatorController MockChassisController
         MockActuator HardwareRegistry MotionLimits MotionSafetyDecision
         MotionSafetySupervisor MOTION_AUTHORITY MotionAuthority MotionClaim
         MotionLease SOURCE_MANUAL SOURCE_NAVIGATION SOURCE_JOB apply_safety_command
         RosPackageInfo RosWorkspaceIssue RosWorkspaceReport
         discover_package_files validate_ros_workspace""", "ros")

_bind("""register handle_robot_command ModuleBase start_mqtt_service stop_mqtt_service
         settings_from_config publish_robot_status publish_online_notice
         set_operation_log set_lidar_apply set_envelope_context topic_prefix
         envelope GeoPoint distance_meters gcj02_to_wgs84 wgs84_to_gcj02
         is_in_china parse_gpsd_tpv DeviceCredentials OssProfile
         PlatformSignResult build_sign_payload device_signature sign_platform_device
         ReportDelivery ReportPolicy ReportQueue ReportSubmission""", "cloud")

_bind("""create_app WebSettings from_config register_routers register_ws make_lifespan
         run_selfcheck run_repair ProbeResult ReadinessReport ReadinessRegistry
         create_health_router install_runtime_probes collect_runtime_metrics
         create_observability_router render_prometheus create_diagnostic_bundle
         redact redact_text""", "web")

__all__ = [*_LAZY, *_STAR_EXPORT_SUBMODULES]


def __getattr__(name: str):
    """PEP 562 惰性解析：子包直接导入；符号按需从子包取出并缓存到模块全局。"""
    if name in _SUBMODULES:
        mod = importlib.import_module(f".{name}", __name__)
        globals()[name] = mod
        return mod

    sub = _LAZY.get(name)
    if sub is None:
        raise AttributeError(f"module {__name__!r} has no attribute {name!r}")

    mod = importlib.import_module(f".{sub}", __name__)
    try:
        value = getattr(mod, name)
    except AttributeError:
        # 子包尚未导出该符号时，给出可定位的报错而不是裸 AttributeError
        raise AttributeError(
            f"module {__name__!r} has no attribute {name!r} "
            f"（子包 sbkit.{sub} 未导出该符号）"
        ) from None
    globals()[name] = value
    return value


def __dir__():
    return sorted(set(globals()) | set(__all__) | _SUBMODULES)
