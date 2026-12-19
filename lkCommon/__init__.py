"""lkCommon —— 车机公共库（robot_stack 侧）。

本目录是「跨脚本共享的公共模块」落点，与 subei 官方主控库 `sbkit` 对应。
唯一事实来源的纯逻辑（如 15 位设备编号 `commonIot/device_no.py`）放这里，
供 `scripts/net_ap.sh`、`src/lkmqtt` 等脚本/节点共用，避免各自重写同一套
规则导致两处漂移。
"""
