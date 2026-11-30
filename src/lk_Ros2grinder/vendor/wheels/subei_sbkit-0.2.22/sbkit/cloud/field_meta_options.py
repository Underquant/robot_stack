"""Shared enumerations for MQTT field metadata."""

MODE_OPTIONS = [
    {"value": "idle", "label": "空闲"},
    {"value": "manual", "label": "手动控制"},
    {"value": "mapping", "label": "建图"},
    {"value": "navigation", "label": "导航"},
    {"value": "job", "label": "作业中"},
    {"value": "charging", "label": "充电中"},
    {"value": "upgrading", "label": "固件升级中"},
]

LIFT_OPTIONS = [
    {"value": "stop", "label": "停止"},
    {"value": "up", "label": "升起中"},
    {"value": "down", "label": "下降中"},
]

JOB_STATE_OPTIONS = [
    {"value": "idle", "label": "无路径"},
    {"value": "ready", "label": "有路径未开始"},
    {"value": "running", "label": "执行中"},
    {"value": "paused", "label": "已暂停"},
    {"value": "resuming", "label": "续打发令中"},
]

__all__ = ["JOB_STATE_OPTIONS", "LIFT_OPTIONS", "MODE_OPTIONS"]
