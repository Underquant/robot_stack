"""
语音客户端工厂 — 管理单例实例
"""

import threading
from typing import Optional

from ...common import log
from .base import SpeechClient
from .openai import OpenAISpeechClient

_client: Optional[SpeechClient] = None
_client_lock = threading.Lock()

_PROVIDER_CONFIG = {
    "openai": {
        "base_url": "https://api.openai.com/v1",
    },
}


def create_speech_client(provider: str = "openai", api_key: str = "",
                         base_url: str = "") -> SpeechClient:
    """
    创建语音客户端

    Args:
        provider: 服务商（openai）
        api_key:  API Key
        base_url: API 端点

    Returns:
        SpeechClient 实例
    """
    config = _PROVIDER_CONFIG.get(provider.lower(), _PROVIDER_CONFIG["openai"])

    if not base_url:
        base_url = config["base_url"]

    if not api_key:
        log("ai", "WARN", "未提供 API key，语音调用将失败")

    log("ai", "START", f"创建语音客户端: provider={provider}, base_url={base_url}")
    return OpenAISpeechClient(api_key=api_key, base_url=base_url)


def get_speech_client() -> SpeechClient:
    """获取全局单例语音客户端"""
    global _client

    with _client_lock:
        if _client is not None:
            return _client

        _client = create_speech_client()
        return _client


def set_speech_client(client: SpeechClient):
    """设置全局单例客户端"""
    global _client
    with _client_lock:
        _client = client


def reset_speech_client():
    """重置全局单例客户端"""
    global _client
    with _client_lock:
        _client = None
