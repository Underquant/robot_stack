"""
LLM 客户端抽象基类 — 定义统一接口
"""

from abc import ABC, abstractmethod
from typing import List, Dict, Any, Optional


class LLMClient(ABC):
    """LLM 客户端抽象基类"""

    @abstractmethod
    def chat(self, messages: List[Dict[str, str]], model: str = None,
             temperature: float = 0.7, max_tokens: int = 2048) -> Dict[str, Any]:
        """
        对话接口

        Args:
            messages: 消息列表，格式 [{"role": "user/system/assistant", "content": "..."}]
            model:    模型名称，默认使用客户端配置的模型
            temperature: 温度参数（0-2）
            max_tokens: 最大生成 token 数

        Returns:
            dict: 包含 response、usage 等信息
        """
        pass

    @abstractmethod
    def chat_completion(self, prompt: str, model: str = None,
                        temperature: float = 0.7, max_tokens: int = 2048) -> str:
        """
        简单对话（单轮）

        Args:
            prompt:   用户输入
            model:    模型名称
            temperature: 温度参数
            max_tokens: 最大生成 token 数

        Returns:
            str: 模型回复内容
        """
        pass

    @abstractmethod
    def embeddings(self, texts: List[str], model: str = None) -> List[List[float]]:
        """
        文本向量化

        Args:
            texts: 文本列表
            model: 向量化模型名称

        Returns:
            List[List[float]]: 向量列表
        """
        pass

    @abstractmethod
    def is_available(self) -> bool:
        """检查客户端是否可用（API key 已配置且服务可达）"""
        pass
