"""
视觉识别模块 — 图像理解和 OCR

支持多服务商切换，当前实现 OpenAI GPT-4V 图像理解。
"""

from .base import VisionClient
from .factory import create_vision_client, get_vision_client

__all__ = [
    'VisionClient',
    'create_vision_client',
    'get_vision_client',
]
