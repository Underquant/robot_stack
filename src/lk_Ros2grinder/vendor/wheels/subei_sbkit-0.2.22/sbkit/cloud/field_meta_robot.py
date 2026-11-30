"""Robot state and writable configuration metadata."""

from ..commonIot import (
    util_field as field,
    util_group as group,
    util_sel_field as sel_field,
    util_status_field as status_field,
)
from ..models import list_models
from .field_meta_options import LIFT_OPTIONS, MODE_OPTIONS


def uptime_fields() -> list:
    return [
        field("uptime.hours", "number", "已运行小时", False, "h", step=1, precision=0),
        field("uptime.minutes", "number", "分钟", False, "min", step=1, precision=0),
        field("uptime.seconds", "number", "秒", False, "s", step=1, precision=0),
        field("uptime.total", "number", "总时长", False, "s", precision=1),
    ]


def robot_config_groups() -> list:
    models = list_models()
    fields = [field("robot_name", "string", "机器人名称", True, max_length=32)]
    if models:
        fields.append(
            sel_field(
                "robot_type",
                "机型",
                True,
                [{"value": model, "label": model} for model in models],
            )
        )
    fields.extend([
        field(
            "max_linear_speed",
            "number",
            "最大线速度",
            True,
            "m/s",
            0.05,
            2.0,
            step=0.05,
            precision=2,
        ),
        field(
            "max_angular_speed",
            "number",
            "最大角速度",
            True,
            "rad/s",
            0.1,
            2.0,
            step=0.1,
            precision=2,
        ),
        field("device_no", "string", "设备编号", True, max_length=15),
    ])
    return [group("可写配置", 1, fields)]


def robot_state_groups() -> list:
    return [
        group("基本信息", 1, [
            sel_field("robot_mode", "运行模式", True, MODE_OPTIONS),
            status_field(),
            field(
                "robot_status_reason",
                "string",
                "状态说明",
                False,
                max_length=100,
            ),
        ]),
        group("运行时长", 2, uptime_fields()),
        group("里程计", 2, [
            field("odom.x", "number", "X坐标", False, "m", precision=2),
            field("odom.y", "number", "Y坐标", False, "m", precision=2),
            field("odom.yaw", "number", "朝向角", False, "rad", precision=4),
            field(
                "odom.yaw_deg",
                "number",
                "朝向角(度)",
                False,
                "°",
                -180,
                180,
                precision=1,
            ),
            field(
                "odom.linear_actual",
                "number",
                "实际线速度",
                False,
                "m/s",
                precision=2,
            ),
            field(
                "odom.angular_actual",
                "number",
                "实际角速度",
                False,
                "rad/s",
                precision=4,
            ),
        ]),
        group("底盘状态", 2, [
            field("chassis.soc", "number", "电量", False, "%", 0, 100, precision=0),
            field("chassis.voltage", "number", "总电压", False, "V", precision=1),
            field("chassis.current", "number", "电流", False, "A", precision=1),
            field("chassis.charging", "boolean", "充电中", False),
            field("chassis.velocity", "number", "速度", False, "m/s", precision=2),
            field("chassis.gear", "number", "档位", False, step=1, precision=0),
            field("chassis.steering", "number", "转向角", False, "°", precision=1),
            field("chassis.brake", "number", "刹车值", False, precision=1),
            field(
                "chassis.error_level",
                "number",
                "故障等级",
                False,
                step=1,
                precision=0,
            ),
        ]),
        group("导航信息", 2, [
            field("nav.active", "boolean", "导航激活", False),
            field("nav.stage", "string", "导航阶段", False, max_length=50),
            field("nav.goal_x", "number", "目标X", False, "m", precision=2),
            field("nav.goal_y", "number", "目标Y", False, "m", precision=2),
            field("nav.progress", "number", "进度", False, "%", 0, 100, precision=0),
            field("nav.obstacle_detected", "boolean", "检测到障碍", False),
        ]),
        group("建图状态", 1, [
            field("slam.server_online", "boolean", "SLAM服务", False),
            field(
                "slam.selected_map",
                "string",
                "当前地图",
                False,
                max_length=100,
            ),
        ]),
        group("升降平台", 1, [
            sel_field("lift.state", "升降状态", False, LIFT_OPTIONS),
        ]),
        group("系统信息", 1, [
            field(
                "system.cpu_usage",
                "number",
                "CPU占用",
                False,
                "%",
                0,
                100,
                precision=0,
            ),
            field(
                "system.memory_usage",
                "number",
                "内存占用",
                False,
                "%",
                0,
                100,
                precision=0,
            ),
        ]),
    ]


__all__ = [
    "robot_config_groups",
    "robot_state_groups",
    "uptime_fields",
]
