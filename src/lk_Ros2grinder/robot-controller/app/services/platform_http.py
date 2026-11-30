"""设备主动出站调平台 HTTP 端点的公共传输层（协议 10 § 端点与鉴权）

平台 HTTP 域名只有 `platform_http_host` 一个键，**其下路径全部由协议固定**（协议 10
§ 平台地址与配置）—— 故路径拼接只在本模块做，业务模块不各自拼；唯二例外是平台在报文里
现给的 OTA 取包直链与地图 `upload_url`（那两个由平台现签，设备原样使用）。

传输用 `http.client` 而非 urllib：协议要求**连接超时与读超时两个独立可配值**
（`urlopen` 只有一个 socket 超时，套不上）。证书校验沿用默认
（`HTTPSConnection` 走 `ssl.create_default_context`，校验系统 CA 与主机名）。
"""

import http.client
import json
import urllib.parse
import uuid

from sbkit import log
from sbkit.ros.config import PLATFORM_HTTP_HOST

# 默认超时（协议 10 § 设备按响应决定推进还是重发：连接 5 s、读 15 s；日志上报另有配置键）
DEFAULT_CONNECT_S = 5
DEFAULT_READ_S = 15


def http_host() -> str:
    """平台 HTTP 域名（`https://host`，不带路径）；`""` = 本机 HTTP 能力关闭"""
    return PLATFORM_HTTP_HOST


def http_ready() -> bool:
    """平台 HTTP 能力是否就绪（协议 10 § 端点与鉴权）

    `platform_http_host` 留空 = 关闭**全部** HTTP 能力（签到不跑、各上报只落本地），
    不当故障处理；配成非 HTTPS 同样不发（协议要求必须 HTTPS）。
    调用方在后台任务开头调一次，返回 False 就直接结束任务。
    """
    host = http_host()
    if not host:
        log("platform_http", "INFO", "未配置 platform_http_host，HTTP 能力（签到 / 各上报）均不跑")
        return False
    if not host.lower().startswith("https://"):
        log("platform_http", "ERROR", f"platform_http_host 必须为 https:// 域名，已停用 HTTP 能力: {host}")
        return False
    return True


def endpoint(path: str) -> str:
    """协议固定路径 → 完整 URL（路径由协议给出，设备不自行拼）"""
    return f"{PLATFORM_HTTP_HOST}{path}"


def _request(method: str, url: str, body: bytes, headers: dict = None,
             connect_s: float = DEFAULT_CONNECT_S, read_s: float = DEFAULT_READ_S):
    """发一次 HTTPS 请求 → `(HTTP 状态码, 响应 JSON 或 None)`；连接 / 超时等异常抛 OSError

    建连受 `connect_s` 约束，建连后收发改用 `read_s`。`Content-Length` 由本函数按正文
    实长填写（平台下发的 `headers` 不得覆盖它）。
    """
    parts = urllib.parse.urlsplit(url)
    path = parts.path or "/"
    if parts.query:
        path = f"{path}?{parts.query}"
    final_headers = dict(headers or {})
    final_headers["Content-Length"] = str(len(body))

    conn = http.client.HTTPSConnection(parts.hostname, parts.port or 443, timeout=connect_s)
    try:
        conn.connect()                    # 建连受 connect_s 约束
        conn.sock.settimeout(read_s)      # 建连后收发改用读超时
        conn.request(method, path, body=body, headers=final_headers)
        resp = conn.getresponse()
        raw = resp.read()
        status = resp.status
    finally:
        conn.close()

    try:
        data = json.loads(raw.decode("utf-8")) if raw else None
    except (ValueError, UnicodeDecodeError):
        data = None
    return status, data


def post_json(url: str, payload: dict, headers: dict = None,
              connect_s: float = DEFAULT_CONNECT_S, read_s: float = DEFAULT_READ_S):
    """POST 一份 JSON → `(HTTP 状态码, 响应 JSON 或 None)`；连接 / 超时等异常抛 OSError"""
    body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
    final_headers = {"Content-Type": "application/json; charset=utf-8"}
    if headers:
        final_headers.update(headers)
    return _request("POST", url, body, final_headers, connect_s, read_s)


def put_bytes(url: str, content: bytes, headers: dict = None,
              content_type: str = "application/gzip",
              connect_s: float = DEFAULT_CONNECT_S, read_s: float = DEFAULT_READ_S):
    """PUT 一段字节到平台现签地址（文件直传 / 地图存档同形态）→ `(状态码, 响应 JSON 或 None)`

    `headers` 由平台随票据下发时**原样带上**：预签名对 `Content-Type` 等头部敏感，
    改了签名就失效。未给 `Content-Type` 时补 `content_type`，给了则不覆盖。
    """
    final_headers = dict(headers or {})
    if content_type and not any(k.lower() == "content-type" for k in final_headers):
        final_headers["Content-Type"] = content_type
    return _request("PUT", url, content, final_headers, connect_s, read_s)


def build_multipart(fields: dict, file_field: str, filename: str,
                    content: bytes, content_type: str = "application/gzip"):
    """组装 `multipart/form-data` 正文 → `(body, Content-Type 头值)`

    文件内容一次性读进内存：作业过程记录 gzip 后通常只有数 MB，且调用方已按协议上限
    卡过体积；不采用 chunked 是因为部分网关不收 `Transfer-Encoding: chunked`。
    """
    boundary = f"----subei{uuid.uuid4().hex}"
    chunks = []
    for key, value in fields.items():
        chunks.append(
            f"--{boundary}\r\n"
            f'Content-Disposition: form-data; name="{key}"\r\n\r\n'
            f"{value}\r\n".encode("utf-8")
        )
    chunks.append(
        f"--{boundary}\r\n"
        f'Content-Disposition: form-data; name="{file_field}"; filename="{filename}"\r\n'
        f"Content-Type: {content_type}\r\n\r\n".encode("utf-8")
    )
    chunks.append(content)
    chunks.append(f"\r\n--{boundary}--\r\n".encode("utf-8"))
    return b"".join(chunks), f"multipart/form-data; boundary={boundary}"


def post_multipart(url: str, fields: dict, file_field: str, filename: str,
                   content: bytes, headers: dict = None,
                   content_type: str = "application/gzip",
                   connect_s: float = DEFAULT_CONNECT_S, read_s: float = DEFAULT_READ_S):
    """POST 一份 multipart（一个文件 + 若干表单字段）→ `(HTTP 状态码, 响应 JSON 或 None)`

    连接 / 超时等异常抛 OSError，与 `post_json` 同口径。
    """
    body, ctype = build_multipart(fields, file_field, filename, content, content_type)
    final_headers = {"Content-Type": ctype}
    if headers:
        final_headers.update(headers)
    return _request("POST", url, body, final_headers, connect_s, read_s)
