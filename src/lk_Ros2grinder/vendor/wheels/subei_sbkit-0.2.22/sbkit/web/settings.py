"""Web 骨架设置 —— 由调用方注入，库内不读上层工程配置文件。

源：`Ros2/robot-controller/app/config.py`（只取 Web 服务相关项；`APP_NAME` /
`UPGRADE_API_URL` / `PLATFORM_OTA_BASE` / `TaskStatus` / `TaskType` / `LOG_LEVEL`
属业务或部署或已在 `sbkit.common.runtime.logging` 覆盖，均不迁入，见 README「已知差异」）。
"""

import os
from dataclasses import dataclass

from ..common.config.config_utils import get_config, get_config_int


@dataclass
class WebSettings:
    """FastAPI 骨架设置。

    调用方可直接构造，或用 `from_config()` 按 config.yaml / 环境变量组装。
    """

    host: str = ""
    port: int = 0
    title: str = "Robot Controller"
    version: str = "0.0.0"
    cors_origins: tuple = ()


def from_config() -> WebSettings:
    """按 config.yaml / 环境变量组装默认设置（键名与现有主控一致，便于对照）"""
    return WebSettings(
        host=os.environ.get("SERVER_HOST") or get_config("server_host", "0.0.0.0", "SERVER_HOST"),
        port=int(os.environ.get("SERVER_PORT") or get_config_int("server_port", 8000, "SERVER_PORT")),
    )
