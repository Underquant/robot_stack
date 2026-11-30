"""
视觉客户端工厂 — 管理单例实例
"""

import threading
from typing import Optional

from ...common import log
from .base import VisionClient
from .openai import OpenAIVisionClient

_client: Optional[VisionClient] = None
_client_lock = threading.Lock()

_PROVIDER_CONFIG = {
    "openai": {
        "base_url": "https://api.openai.com/v1",
        "model": "gpt-4o",
    },
}


def create_vision_client(provider: str = "openai", api_key: str = "",
                         base_url: str = "", model: str = "") -> VisionClient:
    """
    创建视觉客户端

    Args:
        provider: 服务商（openai）
        api_key:  API Key
        base_url: API 端点
        model:    模型名称

    Returns:
        VisionClient 实例
    """
    config = _PROVIDER_CONFIG.get(provider.lower(), _PROVIDER_CONFIG["openai"])

    if not base_url:
        base_url = config["base_url"]
    if not model:
        model = config["model"]

    if not api_key:
        log("ai", "WARN", "未提供 API key，视觉调用将失败")

    log("ai", "START", f"创建视觉客户端: provider={provider}, model={model}, base_url={base_url}")
    return OpenAIVisionClient(api_key=api_key, base_url=base_url, model=model)


def get_vision_client() -> VisionClient:
    """获取全局单例视觉客户端"""
    global _client

    with _client_lock:
        if _client is not None:
            return _client

        _client = create_vision_client()
        return _client


def set_vision_client(client: VisionClient):
    """设置全局单例客户端"""
    global _client
    with _client_lock:
        _client = client


def reset_vision_client():
    """重置全局单例客户端"""
    global _client
    with _client_lock:
        _client = None
