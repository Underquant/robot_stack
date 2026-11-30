"""Status metadata for alarms, firmware and communication health."""

from ..commonIot import util_field as field, util_group as group


def health_groups() -> list:
    return [
        group("报警信息", 2, [
            field("robot_err.count", "number", "活跃报警数", False, step=1, precision=0),
            field("robot_err.highest_level", "string", "最高等级", False, max_length=50),
            field(
                "robot_err.errors",
                "object",
                "报警列表（结构同 robot_err 段的 errors[]）",
                False,
            ),
        ]),
        group("告警状态", 2, [
            field("alarms.pending", "number", "未恢复告警总数", False, step=1, precision=0),
            field(
                "alarms.active",
                "object",
                "未恢复告警明细（仅在有告警时携带，元素见 08 § 告警对象）",
                False,
            ),
            field("alarms.recovered", "string", "本周期新恢复的 alert_id", False, max_length=30),
        ]),
        group("固件升级", 2, [
            field("firmware_upgrade.state", "string", "升级状态", False, max_length=20),
            field("firmware_upgrade.percent", "number", "升级进度", False, "%", 0, 100, precision=1),
            field("firmware_upgrade.session", "string", "升级会话", False, max_length=30),
            field("firmware_upgrade.from_version", "string", "起始版本", False, max_length=50),
            field("firmware_upgrade.to_version", "string", "目标版本", False, max_length=50),
            field("firmware_upgrade.source_kind", "string", "取包通道", False, max_length=20),
            field(
                "firmware_upgrade.session_expires_at",
                "string",
                "会话有效期",
                False,
                max_length=30,
            ),
            field(
                "firmware_upgrade.error",
                "object",
                "失败详情 {code,msg}（仅 failed 时携带）",
                False,
            ),
        ]),
        group("通讯状态", 2, [
            field(
                "msg_status.topics",
                "object",
                "端点列表（结构同 robot_msg 段的 topics[]）",
                False,
            ),
        ]),
    ]


__all__ = ["health_groups"]
