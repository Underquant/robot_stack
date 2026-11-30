"""
文本工具模块 — 基于 LLM 的文本处理工具

包含摘要、翻译、情感分析等功能，自动复用全局 LLM 客户端。
"""

from .tools import util_summarize, util_translate, util_sentiment

__all__ = [
    'util_summarize',
    'util_translate',
    'util_sentiment',
]
