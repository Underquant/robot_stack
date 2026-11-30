"""
MQTT 统一响应构建 — 与 Android MqttResponse 一致。

成功: {"type":"...", "success":true,  "data":{...}}
失败: {"type":"...", "success":false, "message":"..."}
      （可选 code：仅协议 05 § 机型被门禁拒绝这类场景需要带，见 failure() 说明）
"""

from ..mqtt_protocol_codec import decode_mqtt_payload
from ..mqtt_protocol_types import MqttProtocolError


class MqttResponse:
    """MQTT 响应构建器"""

    @staticmethod
    def success(msg_type: str, data: object) -> dict:
        """构建成功响应

        Args:
            msg_type: 响应类型（configRead / configWrite / dataRead / dataUpdate）
            data:     成功数据

        Returns:
            dict: {"type":"...", "success":true, "data":{...}}
        """
        return {
            "type": msg_type,
            "success": True,
            "data": data,
        }

    @staticmethod
    def failure(msg_type: str, message: str, code: int | None = None) -> dict:
        """构建失败响应

        Args:
            msg_type: 响应类型
            message:  错误描述
            code:     可选业务码。**默认不传、不输出该键** —— 协议 07 § 错误响应
                      规定 `type` 类指令失败只用 `success:false` + `message`（无 `code`）；
                      仅协议 05 § configWrite 机型被门禁拒绝要求带 `code: 4203`，
                      此时由调用点显式传入。

        Returns:
            dict: {"type":"...", "success":false, "message":"..."}
                  （传入 code 时追加 "code": <int>）
        """
        out = {
            "type": msg_type,
            "success": False,
            "message": message,
        }
        if code is not None:
            out["code"] = code
        return out

    @staticmethod
    def parse(json_str: str | bytes | bytearray) -> dict | None:
        """解析收到的 MQTT 消息 JSON

        Returns:
            解析后的 dict，或 None（解析失败时）
        """
        try:
            return decode_mqtt_payload(json_str)
        except (MqttProtocolError, TypeError):
            return None
