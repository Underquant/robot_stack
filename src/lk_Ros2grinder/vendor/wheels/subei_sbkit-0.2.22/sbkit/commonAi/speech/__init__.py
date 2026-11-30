"""
语音处理模块 — ASR 语音识别和 TTS 语音合成

支持多服务商切换，当前实现 OpenAI 兼容模式。
"""

from .base import SpeechClient
from .factory import create_speech_client, get_speech_client

__all__ = [
    'SpeechClient',
    'create_speech_client',
    'get_speech_client',
]
