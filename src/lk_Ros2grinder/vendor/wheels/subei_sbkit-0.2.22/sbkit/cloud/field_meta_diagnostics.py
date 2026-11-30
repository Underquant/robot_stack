"""Communication endpoint and alarm metadata."""

from ..commonIot import util_field as field, util_group as group


def robot_msg_groups() -> list:
    return [
        group("统计概览", 2, [
            field("summary.total", "number", "端点总数", False, step=1, precision=0),
            field("summary.online", "number", "在线数", False, step=1, precision=0),
        ]),
        group(
            "话题列表",
            1,
            [
                field(
                    "topics[].name",
                    "string",
                    "名称",
                    False,
                    max_length=100,
                ),
                field(
                    "topics[].topic",
                    "string",
                    "话题地址",
                    False,
                    max_length=200,
                ),
                field(
                    "topics[].type",
                    "string",
                    "类型",
                    False,
                    max_length=50,
                ),
                field("topics[].subscribed", "boolean", "已订阅", False),
                field("topics[].responsive", "boolean", "通信正常", False),
                field(
                    "topics[].sub_status",
                    "string",
                    "订阅状态",
                    False,
                    max_length=50,
                ),
                field(
                    "topics[].sub_type",
                    "string",
                    "实际消息类型",
                    False,
                    max_length=100,
                ),
                field(
                    "topics[].last_rx",
                    "string",
                    "最后收发时刻",
                    False,
                    max_length=32,
                ),
                field(
                    "topics[].rx_count",
                    "number",
                    "接收次数",
                    False,
                    step=1,
                    precision=0,
                ),
                field(
                    "topics[].tx_count",
                    "number",
                    "发送次数",
                    False,
                    step=1,
                    precision=0,
                ),
            ],
            display_mode="card",
            title_field="name",
            card_layout=[
                [
                    {"field": "topic", "flex": 3, "format": "bold"},
                    {"field": "type", "width": "100px"},
                ],
                [
                    {
                        "field": "subscribed",
                        "width": "80px",
                        "labelPosition": "top",
                        "align": "center",
                    },
                    {
                        "field": "responsive",
                        "width": "80px",
                        "labelPosition": "top",
                        "align": "center",
                    },
                    {"field": "sub_status", "flex": 2},
                    {"field": "rx_count", "width": "90px", "align": "right"},
                    {"field": "tx_count", "width": "90px", "align": "right"},
                ],
                [
                    {"field": "sub_type", "flex": 2},
                    {"field": "last_rx", "flex": 1, "align": "right"},
                ],
            ],
        ),
    ]


def robot_err_groups() -> list:
    return [
        group("报警概览", 2, [
            field("count", "number", "活跃报警数", False, step=1, precision=0),
            field("highest_level", "string", "最高等级", False, max_length=50),
        ]),
        group(
            "报警列表",
            1,
            [
                field(
                    "errors[].code",
                    "string",
                    "错误码",
                    False,
                    max_length=50,
                ),
                field(
                    "errors[].name",
                    "string",
                    "名称",
                    False,
                    max_length=100,
                ),
                field(
                    "errors[].level",
                    "string",
                    "等级",
                    False,
                    max_length=20,
                ),
                field("errors[].active", "boolean", "是否激活", False),
                field(
                    "errors[].message",
                    "string",
                    "消息",
                    False,
                    max_length=500,
                ),
                field(
                    "errors[].time_str",
                    "string",
                    "时间",
                    False,
                    max_length=50,
                ),
            ],
            display_mode="card",
            title_field="code",
            card_layout=[
                [
                    {"field": "name", "flex": 2, "format": "bold"},
                    {"field": "level", "width": "80px", "align": "center"},
                    {"field": "active", "width": "80px", "align": "center"},
                ],
                [
                    {"field": "time_str", "width": "160px"},
                    {"field": "message", "flex": 3, "ellipsis": True},
                ],
            ],
        ),
    ]


__all__ = ["robot_err_groups", "robot_msg_groups"]
