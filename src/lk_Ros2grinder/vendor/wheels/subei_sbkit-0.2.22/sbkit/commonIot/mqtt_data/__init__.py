"""
MQTT 数据协议工具 — 通用的消息类型定义和响应格式。

保留真正可复用的协议基础设施：
  - MqttMessageType — 消息类型常量
  - response_builder — MqttResponse 统一响应构建/解析
  - field_builder   — 字段元数据构建器（util_section/util_group/util_field/util_sel_field/util_status_field）

业务 DataManager 和具体 DTO 由各项目自行实现。
"""

from .types import MqttMessageType
from .response_builder import MqttResponse
from .field_builder import util_section, util_group, util_field, util_sel_field, util_status_field

__all__ = [
    'MqttMessageType',
    'MqttResponse',
    'util_section',
    'util_group',
    'util_field',
    'util_sel_field',
    'util_status_field',
]
