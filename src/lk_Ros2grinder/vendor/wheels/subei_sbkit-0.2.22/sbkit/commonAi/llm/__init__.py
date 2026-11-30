"""
LLM 客户端模块 — 支持多服务商切换的大语言模型客户端

服务商支持：
  - OpenAI（原生 API）
  - 文心一言（OpenAI 兼容模式）
  - 通义千问（OpenAI 兼容模式）
  - 豆包（OpenAI 兼容模式）

使用方式：
  from sbkit.commonAi.llm import create_llm_client, get_llm_client
  client = create_llm_client(provider="openai", api_key="...")
  response = client.chat("你好")
"""

from .base import LLMClient
from .factory import create_llm_client, get_llm_client

__all__ = [
    'LLMClient',
    'create_llm_client',
    'get_llm_client',
]
