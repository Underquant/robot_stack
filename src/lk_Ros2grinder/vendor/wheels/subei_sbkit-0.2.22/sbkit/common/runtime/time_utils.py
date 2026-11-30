"""时间口径工具 — 设备侧时刻格式化的唯一实现

库内共有两套时刻口径，各自只保留一处实现，禁止各模块各写一份 strftime：
  · 本地朴素时间 `yyyy-MM-dd HH:mm:ss`：HTTP 设备端点与本地库 created_at 口径
    —— `fmt_datetime`（源：`sbCommon/common/time_utils.py`）。
  · ISO 8601 带时区偏移（毫秒）：MQTT 协议口径 —— `sbkit.commonIot.util_iso_time`
    （**新建**时刻用它）。
  · 已是 datetime / 数据库时间文本 → 带本机时区的 ISO 8601 —— `to_local_iso`
    （**规范化既有值**用它，源：`app/utils/time_format.py`）。

注意（本模块会被上层工程按需 Cython 编译）：
  `fmt_datetime` 的入参**不写类型注解** —— 调用方在拿不到时间戳时会传 None，
  注解成 float 会被 Cython 强类型化为 C double 而直接 TypeError。
"""

import time
from datetime import datetime
from typing import Any

# 本地朴素时间格式（设备端点 / 本地库 created_at 口径）
DATETIME_FMT = "%Y-%m-%d %H:%M:%S"


def fmt_datetime(ts=None):
    """epoch 秒 → 本机时区朴素时间 `yyyy-MM-dd HH:mm:ss`

    ts 为 None 时取当前时刻。设备端点时刻用本口径，**不套用** MQTT 侧的
    ISO 8601 口径（见 `sbkit.commonIot.util_iso_time`）。
    """
    return time.strftime(DATETIME_FMT, time.localtime(ts if ts is not None else time.time()))


def to_local_iso(value: Any) -> str:
    """把数据库时间或 datetime 转为带本机时区的 ISO 8601

    接受 datetime、`%Y-%m-%d %H:%M:%S` 文本、其它 ISO 文本；空值返回空串；
    无法解析的文本原样返回，避免上报链路因单条脏数据中断。
    """
    if isinstance(value, datetime):
        dt = value
    else:
        text = str(value or "").strip()
        if not text:
            return ""
        try:
            dt = datetime.strptime(text, DATETIME_FMT)
        except ValueError:
            try:
                dt = datetime.fromisoformat(text)
            except ValueError:
                return text
    if dt.tzinfo is None:
        dt = dt.astimezone()
    return dt.isoformat(timespec="milliseconds")


__all__ = ["DATETIME_FMT", "fmt_datetime", "to_local_iso"]
