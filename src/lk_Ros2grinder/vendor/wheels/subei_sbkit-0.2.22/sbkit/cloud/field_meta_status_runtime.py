"""Status metadata for robot runtime, motion and ROS state."""

from ..commonIot import (
    util_field as field,
    util_group as group,
    util_sel_field as sel_field,
    util_status_field as status_field,
)
from .field_meta_options import LIFT_OPTIONS, MODE_OPTIONS
from .field_meta_robot import uptime_fields


def runtime_groups() -> list:
    return [
        group("运行概览", 2, [
            sel_field("robot_mode", "运行模式", False, MODE_OPTIONS),
            status_field(),
            field("robot_status_reason", "string", "状态说明", False, max_length=100),
            field("motion_state", "string", "运动状态", False, max_length=20),
            field("robot_direction", "string", "运动方向", False, max_length=20),
        ]),
        group("运动指令", 2, [
            field("linear_x", "number", "线速度指令", False, "m/s", precision=2),
            field("angular_z", "number", "角速度指令", False, "rad/s", precision=4),
            field("wheel_rpm[0]", "number", "左轮转速", False, "RPM", precision=1),
            field("wheel_rpm[1]", "number", "右轮转速", False, "RPM", precision=1),
            field("message_count", "number", "消息计数", False, step=1, precision=0),
            field("client_count", "number", "连接客户端数", False, step=1, precision=0),
        ]),
        group("运行时长", 2, uptime_fields()),
        group("系统信息", 2, [
            field("system.cpu_usage", "number", "CPU占用", False, "%", 0, 100, precision=0),
            field("system.memory_usage", "number", "内存占用", False, "%", 0, 100, precision=0),
            field("system.current_time", "string", "系统时间", False, max_length=30),
        ]),
        group("里程计", 2, [
            field("odom.x", "number", "X坐标", False, "m", precision=2),
            field("odom.y", "number", "Y坐标", False, "m", precision=2),
            field("odom.yaw", "number", "朝向角", False, "rad", precision=4),
            field("odom.yaw_deg", "number", "朝向角(度)", False, "°", -180, 180, precision=1),
            field("odom.linear_actual", "number", "实际线速度", False, "m/s", precision=2),
            field("odom.angular_actual", "number", "实际角速度", False, "rad/s", precision=4),
            field("odom.total_distance", "number", "累计里程", False, "m", precision=2),
        ]),
        group("地图位姿", 2, [
            field("map_pose.x", "number", "X坐标", False, "m", precision=2),
            field("map_pose.y", "number", "Y坐标", False, "m", precision=2),
            field("map_pose.yaw", "number", "朝向角", False, "rad", precision=4),
            field("map_pose.yaw_deg", "number", "朝向角(度)", False, "°", -180, 180, precision=1),
            field("map_pose.available", "boolean", "定位可用", False),
        ]),
        group("导航状态", 2, [
            sel_field("nav.strategy", "导航策略", False, [
                {"value": "manual", "label": "本地比例控制"},
                {"value": "action", "label": "Action 服务器"},
            ]),
            sel_field("nav.stage", "导航阶段", False, [
                {"value": "idle", "label": "空闲"},
                {"value": "rotating", "label": "调整朝向"},
                {"value": "moving", "label": "行进中"},
                {"value": "arrived", "label": "已到达"},
                {"value": "failed", "label": "失败"},
            ]),
            field("nav.active", "boolean", "导航激活", False),
            field("nav.goal_x", "number", "目标X", False, "m", precision=2),
            field("nav.goal_y", "number", "目标Y", False, "m", precision=2),
            field("nav.progress", "number", "进度", False, "%", 0, 100, precision=0),
            field("nav.obstacle_detected", "boolean", "检测到障碍", False),
            field("nav.obstacle_distance", "number", "障碍距离", False, "m", precision=2),
            field("nav.obstacle_direction", "string", "障碍方向", False, max_length=20),
            field("nav.action_stage", "string", "Action 阶段", False, max_length=30),
        ]),
        group("底盘反馈", 2, [
            field("chassis_fb.ctrl_fb.gear", "number", "档位", False, step=1, precision=0),
            field("chassis_fb.ctrl_fb.velocity", "number", "速度", False, "m/s", precision=2),
            field("chassis_fb.ctrl_fb.steering", "number", "转向角", False, "°", precision=1),
            field("chassis_fb.ctrl_fb.brake", "number", "刹车值", False, precision=1),
            field("chassis_fb.bms_fb.soc", "number", "电量", False, "%", 0, 100, precision=0),
            field("chassis_fb.bms_fb.voltage", "number", "总电压", False, "V", precision=1),
            field("chassis_fb.bms_fb.current", "number", "电流", False, "A", precision=1),
            field("chassis_fb.bms_fb.capacity", "number", "电池容量", False, "Ah", precision=1),
            field("chassis_fb.bms_fb.charging", "boolean", "充电中", False),
            field("chassis_fb.bms_fb.temp_high", "number", "最高温度", False, "°C", precision=1),
            field("chassis_fb.bms_fb.temp_low", "number", "最低温度", False, "°C", precision=1),
            field(
                "chassis_fb.error_fb.error_fb_level",
                "number",
                "故障等级",
                False,
                step=1,
                precision=0,
            ),
        ]),
        group("升降平台", 1, [
            sel_field("lift.state", "升降状态", False, LIFT_OPTIONS),
        ]),
        group("建图信息", 1, [
            field("selected_map", "string", "当前地图", False, max_length=100),
            field(
                "selected_map_display_name",
                "string",
                "地图显示名",
                False,
                max_length=100,
            ),
            field("origin_required", "boolean", "需回原点", False),
        ]),
        group("ROS2 运行信息", 2, [
            status_field("ros2.status", "ROS 状态"),
            field("ros2.node_name", "string", "节点名", False, max_length=100),
            field("ros2.publish_count", "number", "发布次数", False, step=1, precision=0),
            field("ros2.odom_count", "number", "里程计次数", False, step=1, precision=0),
            field(
                "ros2.publish_rate_hz",
                "number",
                "发布频率",
                False,
                "Hz",
                precision=2,
            ),
            field("ros2.reason", "string", "异常原因", False, max_length=100),
        ]),
        group("ROS2 话题", 2, [
            field(
                "ros2.publishing_topics[]",
                "string",
                "发布话题",
                False,
                max_length=100,
            ),
            field(
                "ros2.subscribing_topics[]",
                "string",
                "订阅话题",
                False,
                max_length=100,
            ),
        ]),
    ]


__all__ = ["runtime_groups"]
