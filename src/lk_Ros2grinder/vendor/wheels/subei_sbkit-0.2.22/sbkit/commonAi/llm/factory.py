"""
LLM 客户端工厂 — 管理单例实例，支持运行时配置加载
"""

import threading
from typing import Optional

from ...common import log
from .base import LLMClient
from .openai import OpenAICompatibleClient

# ── 全局单例 ──
_client: Optional[LLMClient] = None
_client_lock = threading.Lock()

# ── 服务商配置映射 ──
_PROVIDER_CONFIG = {
    "openai": {
        "base_url": "https://api.openai.com/v1",
        "model": "gpt-3.5-turbo",
    },
    "baidu": {
        "base_url": "https://aistudio.baidu.com/v1",
        "model": "ERNIE-4.0-turbo",
    },
    "aliyun": {
        "base_url": "https://dashscope.aliyuncs.com/compatible-mode/v1",
        "model": "qwen-plus",
    },
    "doubao": {
        "base_url": "https://api.doubao.com/v1",
        "model": "doubao-pro",
    },
}


def create_llm_client(provider: str = "openai", api_key: str = "",
                      base_url: str = "", model: str = "") -> LLMClient:
    """
    创建 LLM 客户端

    Args:
        provider: 服务商（openai/baidu/aliyun/doubao）
        api_key:  API Key
        base_url: API 端点（可选，默认使用服务商配置）
        model:    模型名称（可选，默认使用服务商配置）

    Returns:
        LLMClient 实例
    """
    config = _PROVIDER_CONFIG.get(provider.lower(), _PROVIDER_CONFIG["openai"])

    if not base_url:
        base_url = config["base_url"]
    if not model:
        model = config["model"]

    if not api_key:
        log("ai", "WARN", "未提供 API key，LLM 调用将失败")

    log("ai", "START", f"创建 LLM 客户端: provider={provider}, model={model}, base_url={base_url}")
    return OpenAICompatibleClient(api_key=api_key, base_url=base_url, model=model)


def get_llm_client() -> LLMClient:
    """获取全局单例 LLM 客户端（延迟初始化）"""
    global _client

    with _client_lock:
        if _client is not None:
            return _client

        _client = create_llm_client()
        return _client


def set_llm_client(client: LLMClient):
    """设置全局单例客户端"""
    global _client
    with _client_lock:
        _client = client


def reset_llm_client():
    """重置全局单例客户端"""
    global _client
    with _client_lock:
        _client = None
