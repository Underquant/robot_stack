"""
机器人错误管理 — 单例模式
管理运行时的错误/告警列表，按等级分：一般(warning) / 严重(severe) / 故障(fault)

预定义错误代码表：所有可能出现的错误码，包含名称、等级，运行时标记有/无及开始时间。

持久化：活跃错误通过 err.json 持久化，启动时自动恢复。
"""
import logging
import time
import threading
from dataclasses import dataclass, field
from enum import Enum

_log = logging.getLogger("robot_err")


class ErrorLevel(Enum):
    """错误等级"""
    WARNING = "warning"    # 一般告警，不影响运行
    SEVERE = "severe"      # 严重错误，部分功能受影响
    FAULT = "fault"        # 故障，机器人不可用


# ── 预定义错误代码表 ──
# 所有可能出现的错误码，每个条目: (code, 中文名称, 等级)
ERROR_DEFS: list[tuple[str, str, ErrorLevel]] = [
    # 故障级 — 机器人不可用
    ("E_ROSCRASH",      "ROS Executor 崩溃",       ErrorLevel.FAULT),
    ("E_RESTARTFAIL",   "ROS 重启失败",             ErrorLevel.FAULT),
    ("E_NODE_INITFAIL", "ROS 节点初始化失败",       ErrorLevel.FAULT),
    ("E_LOW_BATTERY",   "电量过低",                 ErrorLevel.FAULT),
    ("E_BLOCKED",       "机器人被阻挡",             ErrorLevel.FAULT),
    # 严重级 — 部分功能受影响
    ("E_SLAM_UNAVAIL",  "SLAM 服务不可用",          ErrorLevel.SEVERE),
    ("E_NAV_FAIL",      "导航执行失败",             ErrorLevel.SEVERE),
    ("E_LOC_FAIL",      "定位服务失败",             ErrorLevel.SEVERE),
    ("E_CHASSIS_ERR",   "底盘故障反馈",             ErrorLevel.SEVERE),
    # 一般告警级 — 不影响运行
    ("W_SLAM_TIMEOUT",  "SLAM 指令超时",            ErrorLevel.WARNING),
    ("W_NAV_TIMEOUT",   "导航指令超时",             ErrorLevel.WARNING),
    ("W_MAP_SAVE_FAIL", "地图保存失败",             ErrorLevel.WARNING),
    ("W_ODOM_STALE",    "里程计数据超时",           ErrorLevel.WARNING),
]


@dataclass
class RobotError:
    """单条错误记录"""
    code: str               # 错误码，如 "E001", "W_ROSLOST"
    level: ErrorLevel
    message: str
    timestamp: float = field(default_factory=time.time)

    def to_dict(self) -> dict:
        return {
            "code": self.code,
            "level": self.level.value,
            "message": self.message,
            "timestamp": self.timestamp,
            "time_str": time.strftime("%H:%M:%S", time.localtime(self.timestamp)),
        }


class RobotErrorManager:
    """机器人错误管理器 — 单例，线程安全"""

    def __init__(self):
        self._errors: list[RobotError] = []
        self._lock = threading.RLock()
        self._on_error = None  # 错误入库回调，(code, level, message) -> None

    def set_on_error_callback(self, callback):
        """设置错误回调（由 app 层在启动时注册，将错误写入 sys_log_err）"""
        self._on_error = callback

    # ── 增 ──

    def add(self, code: str, level: ErrorLevel, message: str):
        """添加一条错误，自动去重（同 code 只保留最新）。
        如果 code 不在预定义表中，仍会记录（动态错误）。
        """
        err = RobotError(code=code, level=level, message=message)
        with self._lock:
            # 去掉同 code 的旧记录
            self._errors = [e for e in self._errors if e.code != code]
            self._errors.append(err)
            self._save()
        # 回调通知 app 层入库
        if self._on_error:
            try:
                self._on_error(code, level, message)
            except Exception:
                pass

    def add_warning(self, code: str, message: str):
        """快捷方法：添加一般告警"""
        self.add(code, ErrorLevel.WARNING, message)

    def add_severe(self, code: str, message: str):
        """快捷方法：添加严重错误"""
        self.add(code, ErrorLevel.SEVERE, message)

    def add_fault(self, code: str, message: str):
        """快捷方法：添加故障"""
        self.add(code, ErrorLevel.FAULT, message)

    # ── 删 ──

    def remove(self, code: str):
        """按错误码移除一条错误"""
        with self._lock:
            self._errors = [e for e in self._errors if e.code != code]
            self._save()

    def clear(self):
        """清空全部错误"""
        with self._lock:
            self._errors.clear()
            self._save()

    # ── 查 ──

    def get_all(self) -> list[dict]:
        """获取全部错误码表（预定义项 + 活跃状态 + 动态错误）

        返回格式：
        [
            {"code": "E_ROSCRASH", "name": "ROS Executor 崩溃", "level": "fault", "active": false,
             "message": "", "timestamp": null, "time_str": null},
            ...
        ]
        """
        with self._lock:
            # 活跃错误按 code 索引
            active_map = {e.code: e for e in self._errors}
            result = []
            # 1) 预定义项
            for code, name, level in ERROR_DEFS:
                if code in active_map:
                    err = active_map.pop(code)
                    result.append({
                        "code": err.code,
                        "name": name,
                        "level": err.level.value,
                        "active": True,
                        "message": err.message,
                        "timestamp": err.timestamp,
                        "time_str": err.to_dict()["time_str"],
                    })
                else:
                    result.append({
                        "code": code,
                        "name": name,
                        "level": level.value,
                        "active": False,
                        "message": "",
                        "timestamp": None,
                        "time_str": None,
                    })
            # 2) 剩余不在预定义表中的动态错误
            for err in active_map.values():
                result.append({
                    "code": err.code,
                    "name": err.code,
                    "level": err.level.value,
                    "active": True,
                    "message": err.message,
                    "timestamp": err.timestamp,
                    "time_str": err.to_dict()["time_str"],
                })
            return result

    def highest_level(self) -> ErrorLevel | None:
        """当前最高错误等级"""
        with self._lock:
            if not self._errors:
                return None
            if any(e.level == ErrorLevel.FAULT for e in self._errors):
                return ErrorLevel.FAULT
            if any(e.level == ErrorLevel.SEVERE for e in self._errors):
                return ErrorLevel.SEVERE
            return ErrorLevel.WARNING

    def full_snapshot(self) -> dict:
        """全量错误码快照：只列出预定义表中的错误码，标记是否报警 + 开始时间。
        供前端实时展示用。只更新，不新增动态错误码。
        """
        with self._lock:
            active_map: dict[str, RobotError] = {e.code: e for e in self._errors}

            items: list[dict] = []
            for code, name, level in ERROR_DEFS:
                err = active_map.get(code)
                items.append({
                    "code": code,
                    "name": name,
                    "level": level.value,
                    "active": err is not None,
                    "message": err.message if err else "",
                    "time_str": time.strftime("%H:%M:%S", time.localtime(err.timestamp)) if err else "-",
                })

            highest = self.highest_level()
            return {
                "count": len(self._errors),
                "highest_level": highest.value if highest else "none",
                "errors": items,
            }

    def to_dict(self) -> dict:
        """返回结构化字典，与 robot_state.to_dict() 风格统一"""
        return self.full_snapshot()

    # ──────────────── 持久化（JSON 文件）───────────────

    @staticmethod
    def _get_error_file() -> str:
        """获取错误文件路径"""
        from ..config import DATA_DIR
        import os
        return os.path.join(DATA_DIR, "err.json")

    def _save(self):
        """内部：写入 JSON 文件（活跃错误列表）"""
        try:
            import json
            err_file = self._get_error_file()
            data = [
                {
                    "code": e.code,
                    "level": e.level.value,
                    "message": e.message,
                    "timestamp": e.timestamp,
                }
                for e in self._errors
            ]
            with open(err_file, "w", encoding="utf-8") as f:
                json.dump(data, f, ensure_ascii=False, indent=2)
        except Exception as e:
            _log.warning(f"保存错误到文件失败: {e}")

    def load_from_json(self):
        """从 JSON 文件恢复活跃错误"""
        try:
            import json
            err_file = self._get_error_file()
            import os
            if not os.path.exists(err_file):
                return
            with open(err_file, "r", encoding="utf-8") as f:
                rows = json.load(f)
        except Exception:
            _log.warning("从JSON文件加载错误列表失败")
            return

        with self._lock:
            self._errors.clear()
            for item in rows:
                try:
                    level = ErrorLevel(item.get("level", "warning"))
                except ValueError:
                    level = ErrorLevel.WARNING
                self._errors.append(RobotError(
                    code=item.get("code", "?"),
                    level=level,
                    message=item.get("message", ""),
                    timestamp=item.get("timestamp", time.time()),
                ))


# ── 全局单例 ──
robot_err = RobotErrorManager()