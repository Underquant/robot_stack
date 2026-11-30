"""
全局配置 — Web服务器、版本信息等应用级配置

配置来源优先级：
  1. 环境变量（最高优先级）
  2. config.yaml（用户可手动编辑）
  3. 默认值（最低优先级）

路径配置已统一到:
  - sbkit.ros.config: ROS 专用配置（DATA_DIR、MAP_SAVE_DIR、ROS_LOG_DIR）
  - sbkit.common.runtime.logging: 应用日志固定路径 项目根/logs/
"""

import os
from sbkit import get_config, get_config_int, get_config_bool
from sbkit.ros import APP_VERSION
from sbkit.ros.config import init_config as _init_model_config
from sbkit.ros.config import PLATFORM_HTTP_HOST

# 机型 / 雷达 profile 落成模块常量（PARAMS_PREFIX、MODEL_HEADS、MODEL_LIDAR_TOPIC 等）。
# sbkit 的 config 常量默认是空态，必须由调用方在启动时初始化一次；漏了这步，
# 参数页取不到模板、start.sh 也派生不出点云主题。
_init_model_config()

SERVER_PORT = get_config_int("server_port", 8000, "ROBOT_SERVER_PORT")
SERVER_HOST = get_config("server_host", "0.0.0.0", "ROBOT_SERVER_HOST")

# 默认值必须与 deploy/update.sh 的 APP_NAME 及 deploy/env.template 的 ROBOT_APP_NAME 一致：
# env 文件缺失时（service 的 EnvironmentFile=- 是可选的）三者若不同，后端上报的 app_name
# 与升级脚本查询的 app_name 不一致，升级服务器按 app_name 匹配时互相看不到。
APP_NAME = os.environ.get("ROBOT_APP_NAME", "robot-controller")
UPGRADE_API_URL = get_config("app_upgrade_api_url", "", "ROBOT_UPGRADE_API_URL")

# ── 平台 HTTP 域名与 OTA 端点前缀（协议 10 § 端点与鉴权 / § OTA 端点）──
# 设备侧 HTTP 只配 `platform_http_host` 一个域名（必须 https://、不带路径），域下路径
# 全由协议固定、设备不拼路径 —— 部署模板里旧的 `platform_ota_base`（写死完整 URL）已废弃
# （协议 10 § 协议登记的配置键）。留空 = 关闭全部 HTTP 能力，OTA 随之不可用。
# 供 /api/v1/system/update/check 与 /update/apply 经车机中转调用（App 的「检查更新 /
# 立即升级」按钮）。与 UPGRADE_API_URL 是**两套**契约：那条是 update.sh 的 app 包更新
# 服务器（?device_id=&app_name=&app_version=），这条是平台按设备硬件号下发固件的通道。
PLATFORM_OTA_BASE = f"{PLATFORM_HTTP_HOST}/api/RosDeviceOta" if PLATFORM_HTTP_HOST else ""


class TaskStatus:
    IDLE = 0
    PENDING = 1
    RUNNING = 2
    PAUSED = 3
    COMPLETED = 4
    FAILED = 5
    CANCELLED = 6
    INTERRUPTED = 7


class TaskType:
    ONCE = 1
    SCHEDULED = 2
    RECURRING = 3


# ── 日志配置 ──
LOG_LEVEL = get_config("log_level", "INFO", "ROBOT_LOG_LEVEL").upper()
