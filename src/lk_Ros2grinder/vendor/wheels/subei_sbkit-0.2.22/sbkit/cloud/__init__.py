"""sbkit.cloud —— 云端协议框架（源：`Ros2/robot-controller/sbRosMqtt/src/`）

职责 / 对外接口 / 依赖 / 同源 / 已知差异 见同目录 `README.md`。

库内**不注册任何业务 handler**：业务 action 与配置读写 handler 由上层工程在启动时经
`registry.register(name, handler)` 注册；handler 约定为 `handler(payload, ctx)`，
协程函数与普通函数均可（见 `dispatch.handle_robot_command`）。
"""

from .alert import handle_alert
from .context import set_lidar_apply, set_operation_log
from .dedup import RequestDedup, request_dedup
from .dispatch import handle_robot_command
from .firmware import handle_firmware
from .geo import (
    GeoPoint,
    distance_meters,
    gcj02_to_wgs84,
    is_in_china,
    parse_gpsd_tpv,
    wgs84_to_gcj02,
)
from .module_base import ModuleBase, cmd_of, code_for_message, err, merge_actions, ok, page_args
from .outbox import enqueue, flush, pending_count
from .push_util import envelope, set_envelope_context, topic_prefix
from .platform_auth import (
    DeviceCredentials,
    OssProfile,
    PlatformSignResult,
    build_sign_payload,
    device_signature,
    sign_platform_device,
)
from .registry import clear, get, names, register, snapshot
from .reporting import ReportDelivery, ReportPolicy, ReportQueue, ReportSubmission
from .service import (
    settings_from_config,
    start_mqtt_service,
    stop_mqtt_service,
)
from .status import publish_online_notice, publish_robot_status

__all__ = [
    # RRPC 注册表
    'register', 'get', 'names', 'snapshot', 'clear',
    # 分派
    'handle_robot_command',
    # 服务启停 / 配置来源 / 推送
    'start_mqtt_service', 'stop_mqtt_service', 'settings_from_config',
    'publish_robot_status', 'publish_online_notice',
    # 注入契约（库内不 import 上层工程）
    'set_operation_log', 'set_lidar_apply', 'set_envelope_context', 'topic_prefix',
    # 模块基类与应答口径
    'ModuleBase', 'merge_actions', 'cmd_of', 'ok', 'err', 'page_args', 'code_for_message',
    # 离线补发 / 去重 / 信封
    'enqueue', 'flush', 'pending_count',
    'RequestDedup', 'request_dedup',
    'envelope',
    # 库内自带的域 handler（由上层工程按 async 适配后注册，见 README「已知差异」）
    'handle_alert', 'handle_firmware',
    # 定位与平台签到
    'GeoPoint', 'distance_meters', 'gcj02_to_wgs84', 'wgs84_to_gcj02',
    'is_in_china', 'parse_gpsd_tpv',
    'DeviceCredentials', 'OssProfile', 'PlatformSignResult',
    'build_sign_payload', 'device_signature', 'sign_platform_device',
    'ReportDelivery', 'ReportPolicy', 'ReportQueue', 'ReportSubmission',
]
