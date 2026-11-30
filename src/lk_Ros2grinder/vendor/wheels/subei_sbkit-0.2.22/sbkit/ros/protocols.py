"""注入契约 —— 库内需要、但只能由上层工程提供的能力面。

库不得 import 上层工程（边界原则 6），故这些能力以 Protocol 声明 + 构造器/函数参数注入。
未注入时库内记一条 WARN 并跳过对应能力，**不静默降级到某个具体实现**。
"""

from typing import Protocol


class OperationLogProtocol(Protocol):
    """操作日志 —— 上层工程的操作日志能力面"""
    def log_operation(self, user: str, action: str, detail: str = "") -> None: ...
    def log_error(self, source: str, message: str, detail: str = "") -> None: ...


class LidarApplyProtocol(Protocol):
    """雷达点云主题落地 —— 上层工程的雷达点云应用能力面"""
    def derive_model_lidar_topic(self, robot_type: str) -> str: ...


class MapConverterProtocol(Protocol):
    """PGM 解析 —— 供 ros_pkg 使用（见 Task 4 Step 5）"""
    def parse_pgm(self, path: str) -> dict: ...
    def pgm_to_occupancy(self, data: dict) -> list: ...
