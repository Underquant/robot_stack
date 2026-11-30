"""Status-based alert rule evaluation and ledger synchronization."""

from __future__ import annotations

import time

from ..common import log
from ..commonIot import util_iso_time
from ..ros.utils.robot_ops import vfd_faults
from . import alert_state as state

INTERNAL_MAP = {
    "E_ROSCRASH": ("robot", "ROS_CRASH", "ROS 运行环境崩溃"),
    "E_RESTARTFAIL": ("robot", "ROS_RESTART_FAILED", "ROS 重启失败"),
    "E_NODE_INITFAIL": ("robot", "NODE_INIT_FAILED", "ROS 节点初始化失败"),
    "E_LOW_BATTERY": ("battery", "BATT_CRITICAL", "严重低电，强制回充"),
    "E_BLOCKED": ("robot", "NAV_UNREACHABLE", "机器人被阻挡"),
    "E_SLAM_UNAVAIL": ("robot", "LOC_LOST", "SLAM 服务不可用"),
    "E_NAV_FAIL": ("robot", "NAV_UNREACHABLE", "导航执行失败"),
    "E_LOC_FAIL": ("robot", "LOC_LOST", "定位服务失败"),
    "E_CHASSIS_ERR": ("robot", "CHASSIS_FAULT", "底盘故障"),
    "W_SLAM_TIMEOUT": ("robot", "SLAM_TIMEOUT", "SLAM 指令超时"),
    "W_NAV_TIMEOUT": ("robot", "NAV_UNREACHABLE", "导航指令超时"),
    "W_MAP_SAVE_FAIL": ("robot", "MAP_SAVE_FAILED", "地图保存失败"),
    "W_ODOM_STALE": (
        "connection",
        "CHASSIS_LINK_LOST",
        "里程计数据超时（底盘链路异常）",
    ),
}

BATTERY_LOW_SOC = 20
BATTERY_CRITICAL_SOC = 10


def _spec(
    level: str,
    source_level: str,
    text: str,
    extra: dict | None = None,
) -> dict:
    return {
        "level": level,
        "source_level": source_level,
        "text": text,
        "extra": dict(extra or {}),
    }


def evaluate_rules(data: dict) -> dict[tuple, dict]:
    result: dict[tuple, dict] = {}
    chassis = data.get("chassis_fb") or {}
    bms = chassis.get("bms_fb") or {}
    try:
        voltage = float(bms.get("voltage") or 0.0)
        soc = float(bms.get("soc") or 0)
    except (TypeError, ValueError):
        voltage, soc = 0.0, 0.0
    if voltage > 0:
        if soc < BATTERY_CRITICAL_SOC:
            result[("battery", "BATT_CRITICAL")] = _spec(
                "critical",
                "critical",
                f"严重低电（{soc:.0f}%），强制回充",
                {"soc": soc},
            )
        elif soc < BATTERY_LOW_SOC:
            result[("battery", "BATT_LOW")] = _spec(
                "warn",
                "warn",
                f"电量低于 {BATTERY_LOW_SOC}%",
                {"soc": soc},
            )

    try:
        error_level = int(
            (chassis.get("error_fb") or {}).get("error_fb_level") or 0
        )
    except (TypeError, ValueError):
        error_level = 0
    if error_level != 0:
        result[("robot", "CHASSIS_FAULT")] = _spec(
            "critical",
            "critical",
            f"底盘故障（等级 {error_level}）",
            {"error_fb_level": error_level},
        )

    vfd = data.get("vfd") or {}
    motor_fault, bus_fault = vfd_faults(vfd)
    if motor_fault:
        result[("grind", "MOTOR_FAULT")] = _spec(
            "critical",
            "critical",
            "左右驱动电机故障",
            {
                "left_fault": int(vfd.get("left_fault") or 0),
                "right_fault": int(vfd.get("right_fault") or 0),
            },
        )
    if bus_fault:
        result[("grind", "VFD_FAULT")] = _spec(
            "critical",
            "critical",
            "磨盘变频器 / 母线异常",
            {
                "vfd_status": "FAULT",
                "bus_voltage_v": vfd.get("bus_voltage_v"),
                "current_a": vfd.get("current_a"),
            },
        )
    return result


def evaluate_internal(data: dict) -> dict[tuple, dict]:
    result: dict[tuple, dict] = {}
    for item in (data.get("robot_err") or {}).get("errors") or []:
        if not item.get("active"):
            continue
        internal = str(item.get("code") or "")
        mapped = INTERNAL_MAP.get(internal)
        if mapped is None:
            category, code, text = "robot", internal, internal
        else:
            category, code, text = mapped
        source_level = str(item.get("level") or "warning")
        result.setdefault(
            (category, code),
            _spec(
                state.to_platform_level(source_level),
                source_level,
                str(item.get("message") or text),
                {"source_code": internal},
            ),
        )
    return result


def sync_alerts(data: dict) -> None:
    state.ensure_loaded()
    if not isinstance(data, dict):
        return

    desired = evaluate_rules(data)
    for key, spec in evaluate_internal(data).items():
        desired.setdefault(key, spec)

    raised: list[dict] = []
    recovered: list[dict] = []
    with state.LOCK:
        for key, spec in desired.items():
            if state.find_locked(key) is None:
                raised.append(
                    state.raise_locked(
                        key[0],
                        key[1],
                        spec["level"],
                        spec["source_level"],
                        spec["text"],
                        spec["extra"],
                        time.time(),
                    )
                )
        for record in state.records:
            if record.get("recovered_at"):
                continue
            if (record.get("category"), record.get("code")) not in desired:
                record["recovered_at"] = util_iso_time()
                state.recovered_ids.append(record["alert_id"])
                recovered.append(record)
        if raised or recovered:
            state.trim_locked()
            state.save_locked()

    for record in raised:
        state.push_alert_report(record, False)
        log(
            "mqtt",
            "ALARM",
            f"告警产生 {record['category']}/{record['code']} "
            f"level={record['level']} id={record['alert_id']} {record['text']}",
        )
    for record in recovered:
        state.push_alert_report(record, True)
        log(
            "mqtt",
            "ALARM",
            f"告警恢复 {record['category']}/{record['code']} "
            f"id={record['alert_id']}",
        )


__all__ = [
    "BATTERY_CRITICAL_SOC",
    "BATTERY_LOW_SOC",
    "INTERNAL_MAP",
    "evaluate_internal",
    "evaluate_rules",
    "sync_alerts",
]
