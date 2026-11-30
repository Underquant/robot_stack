"""
MQTT 消息类型常量。

每个类型对应一条 MQTT 消息的 "type" 字段，统一请求/响应的 semantics。
"""


class MqttMessageType:
    """MQTT 消息类型"""

    # ── 请求/响应类型 ──
    CONFIG_READ  = "configRead"   # 读取全量配置
    CONFIG_WRITE = "configWrite"  # 写入配置
    PARAM_GET    = "paramGet"     # 读取参数页设置
    PARAM_WRITE  = "paramWrite"   # 写入参数页设置
    DATA_READ    = "dataRead"     # 读取实时监测数据（含报警标记）
    DATA_UPDATE  = "dataUpdate"   # 更新实时监测数据
    ALARM_CLEAR  = "alarmClear"   # 清空报警记录
    LOG_GET      = "logGet"
    TASK_GET     = "taskGet"
    TASK_START   = "taskStart"
    TASK_PAUSE   = "taskPause"
    TASK_RESUME  = "taskResume"
    TASK_STOP    = "taskStop"

    # ── 设备能力查询 ──
    SUBSCRIBE_LIST = "subscribeList"  # 查询本机可接收的订阅列表及使用说明

    @classmethod
    def values(cls) -> tuple[str, ...]:
        """返回全部协议消息类型。"""

        return tuple(
            value
            for name, value in vars(cls).items()
            if not name.startswith("_")
            and isinstance(value, str)
        )

    @classmethod
    def is_known(cls, value: str) -> bool:
        """判断字符串是否为已登记协议消息类型。"""

        return value in cls.values()
