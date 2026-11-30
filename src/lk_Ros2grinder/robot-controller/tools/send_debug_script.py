#!/usr/bin/env python3
"""向车机发送内置或 HMAC 签名的自定义调试脚本。

示例：
  python tools/send_debug_script.py --device 900879527817206 --builtin loc_diagnostics
  ROBOT_DEBUG_SCRIPT_CUSTOM_SECRET=... python tools/send_debug_script.py \
      --device 900879527817206 --script-file /tmp/check.sh --type bash
"""

from __future__ import annotations

import argparse
import hashlib
import hmac
import json
import os
import secrets
import time
import uuid

import paho.mqtt.client as mqtt


def custom_signature(secret: str, script_type: str, content: str,
                     timestamp: int, nonce: str) -> str:
    digest = hashlib.sha256(content.encode("utf-8")).hexdigest()
    message = f"{script_type}\n{timestamp}\n{nonce}\n{digest}"
    return hmac.new(secret.encode(), message.encode(), hashlib.sha256).hexdigest()


def send_request(args, payload: dict) -> dict:
    request_id = "codex-debug-" + uuid.uuid4().hex[:12]
    request_topic = f"/sys/{args.device}/rrpc/request/{request_id}"
    response_topic = f"/sys/{args.device}/rrpc/response/{request_id}"
    responses: list[str] = []

    def on_connect(client, _userdata, _flags, code):
        if code != 0:
            raise RuntimeError(f"MQTT 连接失败: rc={code}")
        client.subscribe(response_topic, qos=1)

    def on_message(_client, _userdata, message):
        responses.append(message.payload.decode("utf-8", "replace"))

    client = mqtt.Client(
        mqtt.CallbackAPIVersion.VERSION1,
        client_id="debug_send_" + uuid.uuid4().hex[:10],
        clean_session=True,
    )
    client.on_connect = on_connect
    client.on_message = on_message
    client.connect(args.host, args.port, keepalive=30)
    client.loop_start()
    try:
        deadline = time.monotonic() + args.connect_timeout
        while not client.is_connected():
            if time.monotonic() >= deadline:
                raise RuntimeError("MQTT 连接超时")
            time.sleep(0.1)
        info = client.publish(
            request_topic,
            json.dumps(payload, ensure_ascii=False),
            qos=1,
        )
        info.wait_for_publish()
        deadline = time.monotonic() + args.response_timeout
        while not responses:
            if time.monotonic() >= deadline:
                raise RuntimeError("等待 MQTT 响应超时")
            time.sleep(0.1)
        return json.loads(responses[0])
    finally:
        client.disconnect()
        client.loop_stop()


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--device", required=True)
    parser.add_argument("--host", default="iot.subei88.com")
    parser.add_argument("--port", type=int, default=1883)
    parser.add_argument("--connect-timeout", type=float, default=10)
    parser.add_argument("--response-timeout", type=float, default=15)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--builtin")
    group.add_argument("--script-file")
    parser.add_argument("--type", choices=("bash", "python"))
    parser.add_argument("--timeout", type=int, default=60)
    parser.add_argument(
        "--secret",
        default=os.environ.get("ROBOT_DEBUG_SCRIPT_CUSTOM_SECRET", ""),
    )
    args = parser.parse_args()

    if args.builtin:
        payload = {"action": "debug", "cmd": "run", "script": args.builtin}
    else:
        if not args.type:
            parser.error("--script-file 必须同时指定 --type")
        if not args.secret:
            parser.error("自定义脚本需要 --secret 或 ROBOT_DEBUG_SCRIPT_CUSTOM_SECRET")
        with open(args.script_file, "r", encoding="utf-8") as handle:
            content = handle.read()
        timestamp = int(time.time())
        nonce = secrets.token_hex(12)
        payload = {
            "action": "debug",
            "cmd": "run_custom",
            "script_type": args.type,
            "content": content,
            "timeout_s": args.timeout,
            "timestamp": timestamp,
            "nonce": nonce,
            "signature": custom_signature(
                args.secret, args.type, content, timestamp, nonce
            ),
        }
    print(json.dumps(send_request(args, payload), ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
