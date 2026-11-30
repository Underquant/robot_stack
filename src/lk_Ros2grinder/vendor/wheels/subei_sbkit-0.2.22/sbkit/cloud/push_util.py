"""
主动推送的公共外层字段（协议 06 § 公共信封约定）

所有主动推送（status / online / taskResult / alertReport / mapEvent /
mapArchiveDone）都带同一组外层字段：

    device_id / device_no / robot_name / robot_type / timestamp

`publish_status` / `publish_online` 在 sbkit.commonIot 内自带这组字段，
其余推送（地图存档结束、建图结束事件、后续的告警与任务结果）由本模块统一补齐 ——
04 / 21 / 22 / 23 各册的推送示例为聚焦业务字段省略了外层字段，省略只是排版。

运行日志（原 `type=log`）**已下线**，不经 MQTT 推送，改走 HTTPS 批量上报（协议 10 册）。

`robot_name` 由调用方经 `set_envelope_context(...)` 注入（原实现现读上层工程的运行时可写配置）；
`device_no` / `robot_type` **现读** `sbkit.ros.config`（configWrite 改机型 / 编号后立刻生效）——
不能模块级 `from ..ros.config import ...`：那会冻结成导入期的值。
"""

from ..commonIot import MqttIdentity, build_mqtt_envelope
from ..ros import config as ros_config

# ── 信封上下文（由调用方在启动时注入；库内不读上层工程配置）──
_ENVELOPE_CTX: dict = {}


def set_envelope_context(*, device_no: str = "", robot_name: str = "",
                         app_version: str = "", topic_prefix: str = "") -> None:
    """注入信封外层字段来源 —— 等价于原实现直接读 sbRos.config 的那几个常量。"""
    _ENVELOPE_CTX.update(device_no=device_no, robot_name=robot_name,
                         app_version=app_version, topic_prefix=topic_prefix)


def topic_prefix() -> str:
    """当前主题前缀（`robot/<device_no>`）。"""
    return _ENVELOPE_CTX.get("topic_prefix", "")


def envelope(payload: dict) -> dict:
    """给推送报文补公共外层字段（`type` 保持第一个键，与各分册示例一致）

    `robot_name` 取 `set_envelope_context` 注入值（configWrite 改过名后由调用方刷新），
    与 status / online 推送同源。
    `robot_type` **现读** `sbkit.ros.config.ROBOT_TYPE`（configWrite 改机型后立刻生效）——
    不能模块级 `from ..ros.config import ROBOT_TYPE`：那会冻结成导入期的值，
    机型热切换后推送外层仍是旧机型，平台按机型筛选/渲染会错。
    `device_no`（与 `device_id` 同值）同样**现读** `sbkit.ros.config.DEVICE_NO`：configWrite
    可远程改编号（协议 05 § configWrite），冻结成导入期值会让换号后的推送仍带旧编号。

    `device_id` 与 `device_no` 同值（协议 06 § 公共信封约定：设备侧无独立内部 ID），
    配置里的 `device_id` 只供本机界面用，不随上行报文发出。
    """
    return build_mqtt_envelope(
        payload,
        MqttIdentity(
            device_no=ros_config.DEVICE_NO,
            robot_name=_ENVELOPE_CTX.get("robot_name", ""),
            robot_type=ros_config.ROBOT_TYPE,
        ),
    )


__all__ = ["envelope", "set_envelope_context", "topic_prefix"]
