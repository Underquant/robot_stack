"""
OpenAI 兼容 LLM 客户端 — 支持 OpenAI 原生及兼容 OpenAI 协议的服务商

兼容服务商：
  - OpenAI: api.openai.com
  - 文心一言: aistudio.baidu.com（需开启兼容模式）
  - 通义千问: dashscope.aliyuncs.com（需开启兼容模式）
  - 豆包: api.doubao.com（需开启兼容模式）
"""

import json
from typing import List, Dict, Any, Optional

from ...common import log


class OpenAICompatibleClient:
    """OpenAI 兼容协议客户端"""

    def __init__(self, api_key: str, base_url: str = "https://api.openai.com/v1",
                 model: str = "gpt-3.5-turbo", timeout: int = 30):
        self.api_key = api_key
        self.base_url = base_url
        self.model = model
        self.timeout = timeout
        self._client = None

    def _get_client(self):
        if self._client is None:
            try:
                import openai
                self._client = openai.OpenAI(
                    api_key=self.api_key,
                    base_url=self.base_url,
                    timeout=self.timeout,
                )
            except ImportError:
                log("ai", "ERROR", "openai SDK 未安装，请执行: pip install openai")
                raise
        return self._client

    def chat(self, messages: List[Dict[str, str]], model: str = None,
             temperature: float = 0.7, max_tokens: int = 2048) -> Dict[str, Any]:
        model = model or self.model
        client = self._get_client()

        try:
            response = client.chat.completions.create(
                model=model,
                messages=messages,
                temperature=temperature,
                max_tokens=max_tokens,
            )

            return {
                "response": response.choices[0].message.content,
                "usage": {
                    "prompt_tokens": response.usage.prompt_tokens,
                    "completion_tokens": response.usage.completion_tokens,
                    "total_tokens": response.usage.total_tokens,
                },
                "model": response.model,
            }
        except Exception as e:
            log("ai", "ERROR", f"LLM chat 失败: {e}")
            return {"response": "", "usage": None, "error": str(e)}

    def chat_completion(self, prompt: str, model: str = None,
                        temperature: float = 0.7, max_tokens: int = 2048) -> str:
        messages = [{"role": "user", "content": prompt}]
        result = self.chat(messages, model, temperature, max_tokens)
        return result.get("response", "")

    def embeddings(self, texts: List[str], model: str = None) -> List[List[float]]:
        model = model or "text-embedding-3-small"
        client = self._get_client()

        try:
            response = client.embeddings.create(
                input=texts,
                model=model,
            )
            return [item.embedding for item in response.data]
        except Exception as e:
            log("ai", "ERROR", f"LLM embeddings 失败: {e}")
            return []

    def is_available(self) -> bool:
        return bool(self.api_key)
