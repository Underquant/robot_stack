"""平台 HTTP 签到换令牌（协议 10 § 签到换令牌）

**当前平台不校验签名**：设备自报 `device_no` 即可换一份访问令牌 —— 无需出厂密钥。
令牌一机一份、**每次签到换发、旧值立即失效** —— 故上报遇 `401` 只要重新签到即可自愈
（协议 10 § 设备按响应决定推进还是重发），不必转人工。

`_signature()` 是为将来平台要加固（并入出厂密钥签名）留的能力：密钥没烧录就不发 `sign` 字段，
烧录了（见 sbRos/config 的 `_BURNED_DEVICE_SECRET`）就自动带上。

令牌写入本地配置 `platform_log_token` 并**落盘后再发日志**，进程重启不重签；
本进程内的新值由 `_token` 承接 —— `get_config` 的 yaml 是进程级一次性缓存，
写回文件不会刷新它（见 sbRos.config.write_config_key）。

签到响应还可带**对象存储（OSS）配置**（`data.oss`）：平台据此告诉设备「文件能不能直传、
传到哪个桶、单文件多大」。设备只把它当**开关与预检口径**用 —— 真正带签名的上传地址仍由
`RosDeviceFile/ticket` 逐份签发（设备不持 AK/SK）。

签到响应也可带 `data.location`（`provider` + `key`）：平台下发定位服务凭据（协议只支持
`provider=tencent`），设备原子落盘并热生效；该 Key 不回显到 configRead /
参数上报 / 日志。
"""

import hashlib
import hmac
import secrets
import time

from app.services import location_credentials
from app.services.location import get_position
from app.services.platform_http import endpoint, http_host, post_json
from sbkit import get_config, log
from sbkit.ros.config import DEVICE_NO, PLATFORM_DEVICE_SECRET, write_config_key

# 路径由协议固定，接在 platform_http_host 之后
_SIGN_PATH = "/api/RosDevice/sign"

# 本次进程内签到得到的令牌（优先于配置里的存量）
_token = ""

# 平台随签到下发的对象存储配置；`{}` = 平台未下发（保持旧行为：先探票据、失败回落代理）
_oss = {}


def current_token() -> str:
    """当前可用令牌：进程内新签到值 > 本地配置（上次签到落盘的那份）"""
    global _token
    if not _token:
        _token = str(get_config("platform_log_token", "") or "").strip()
    return _token


def oss_profile() -> dict:
    """签到下发的对象存储配置（副本，避免调用方改到全局状态）

    键：`enabled` / `mode` / `provider` / `endpoint` / `bucket` / `region` /
    `path_prefix` / `public_host` / `max_file_bytes`。
    """
    return dict(_oss)


def _parse_oss(raw) -> dict:
    """签到响应 `data.oss` → 规范化的配置字典；非字典 / 缺失 → `{}`"""
    if not isinstance(raw, dict):
        return {}
    try:
        max_file_bytes = int(raw.get("max_file_bytes") or 0)
    except (TypeError, ValueError):
        max_file_bytes = 0
    return {
        "enabled": bool(raw.get("enabled")),
        "mode": str(raw.get("mode") or "ticket").strip().lower(),
        "provider": str(raw.get("provider") or "").strip(),
        "endpoint": str(raw.get("endpoint") or "").strip(),
        "bucket": str(raw.get("bucket") or "").strip(),
        "region": str(raw.get("region") or "").strip(),
        "path_prefix": str(raw.get("path_prefix") or "").strip(),
        "public_host": str(raw.get("public_host") or "").strip(),
        "max_file_bytes": max_file_bytes,
    }


def _signature(nonce: str, timestamp: int) -> str:
    """HMAC-SHA256(出厂密钥, `{device_no}|{timestamp}|{nonce}`) → 小写十六进制

    平台当前不校验签名，仅当密钥已烧录时才走到这里（见 `sign_token`）。
    """
    message = "%s|%d|%s" % (DEVICE_NO, timestamp, nonce)
    return hmac.new(
        PLATFORM_DEVICE_SECRET.encode("utf-8"), message.encode("utf-8"), hashlib.sha256
    ).hexdigest()


def sign_token(force: bool = False) -> str:
    """签到换令牌 → 可用令牌；`""` = 不可用（能力关闭 / 平台未建档或网络不通 / 本次失败）

    平台当前**免密钥**：自报 `device_no` 即可换令牌，故密钥为空也照常发起签到
    （密钥已烧录时才额外带 `sign`）。
    失败不抛异常：调用方按退避重试（协议 10 § 退避重试），上报任务不该因签到中断。
    """
    global _token, _oss
    if not force:
        token = current_token()
        if token:
            return token

    host = http_host()
    if not host:
        return ""   # platform_http_host 留空 = 关闭全部 HTTP 能力，不当故障处理
    if not host.lower().startswith("https://"):
        log("platform_sign", "ERROR", f"platform_http_host 必须为 https:// 域名，已停用 HTTP 能力: {host}")
        return ""
    # 当前平台**不校验签名**：设备只需自报 `device_no` 即可换令牌，故密钥未烧录时
    # 连 `sign` 字段都不发（不塞空串冒充签名）。平台将来若要校验，把密钥填进
    # sbRos/config 的 `_BURNED_DEVICE_SECRET` 即自动带上 —— 那时 `_signature` 才生效。
    timestamp = int(time.time())
    nonce = secrets.token_hex(4)
    payload = {
        "device_no": DEVICE_NO,
        "timestamp": timestamp,
        "nonce": nonce,
    }
    # 定位可选：GPS 优先、回退腾讯网络定位（见 app/services/location.py）；
    # 取不到就**不带** lat/lng（协议 10 § 签到换令牌：缺省 = 不改该字段，禁止用 0 占位）
    position = get_position()
    if position:
        payload["lat"] = round(position[0], 6)
        payload["lng"] = round(position[1], 6)
    if PLATFORM_DEVICE_SECRET:
        payload["sign"] = _signature(nonce, timestamp)
    try:
        status, body = post_json(endpoint(_SIGN_PATH), payload)
    except OSError as e:
        log("platform_sign", "WARN", f"签到失败（网络异常）: {e}")
        return ""

    data = body.get("data") if isinstance(body, dict) else None
    token = str(data.get("token") or "").strip() if isinstance(data, dict) else ""
    if status != 200 or not token:
        msg = body.get("msg") if isinstance(body, dict) else ""
        log("platform_sign", "WARN", f"签到未成功（HTTP {status}）: {msg or '响应无 token'}")
        return ""

    try:
        provider = location_credentials.apply_from_sign(data)
        if provider:
            log("platform_sign", "CONFIG", f"平台定位凭据已更新（{provider}）")
    except ValueError:
        log("platform_sign", "WARN", "平台下发的 location.key 格式不合法，已忽略")
    except OSError as e:
        log("platform_sign", "WARN", f"平台定位凭据落盘失败: {e}")

    try:
        write_config_key("platform_log_token", token)
    except OSError as e:
        # 落盘失败 = 重启后需重签一次（可接受的降级）；本进程内照样用新令牌上报
        log("platform_sign", "WARN", f"访问令牌落盘失败（重启后将重新签到）: {e}")
    _token = token
    _oss = _parse_oss(data.get("oss"))
    detail = ""
    if _oss:
        if not _oss.get("enabled"):
            detail = "；文件直传未启用（走平台代理）"
        elif _oss.get("mode") not in ("ticket", ""):
            detail = f"；直传模式 {_oss.get('mode')} 设备不支持（走平台代理）"
        else:
            where = " ".join(x for x in (_oss.get("provider"), _oss.get("bucket"),
                                         _oss.get("endpoint")) if x)
            detail = f"；文件直传已启用{f'（{where}）' if where else ''}"
    log("platform_sign", "SIGN", f"签到成功，已换发访问令牌{detail}")
    return token
