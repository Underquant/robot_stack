"""兼容导出：MQTT 请求去重已下沉到 ``sbkit.commonIot.mqtt_dedup``。"""

from ..commonIot.mqtt_dedup import (
    DEDUP_MAX_ENTRIES,
    DEDUP_TTL_SEC,
    RequestDedup,
)

# 唯一入口共用一份进程级去重表。
request_dedup = RequestDedup()

__all__ = [
    "DEDUP_MAX_ENTRIES",
    "DEDUP_TTL_SEC",
    "RequestDedup",
    "request_dedup",
]
