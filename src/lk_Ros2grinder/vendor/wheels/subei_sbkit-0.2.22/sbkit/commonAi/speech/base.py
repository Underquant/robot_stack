"""
语音客户端抽象基类 — 定义统一接口
"""

from abc import ABC, abstractmethod
from typing import Optional, Dict, Any


class SpeechClient(ABC):
    """语音客户端抽象基类"""

    @abstractmethod
    def transcribe(self, audio_file: str, language: str = "zh") -> str:
        """
        ASR 语音识别

        Args:
            audio_file: 音频文件路径（支持 mp3/wav/flac/ogg）
            language:   语言代码（zh/en/ja/ko 等）

        Returns:
            str: 识别结果文本
        """
        pass

    @abstractmethod
    def transcribe_from_bytes(self, audio_bytes: bytes, format: str = "wav",
                              language: str = "zh") -> str:
        """
        从音频字节流识别

        Args:
            audio_bytes: 音频字节数据
            format:      音频格式（wav/mp3/flac/ogg）
            language:    语言代码

        Returns:
            str: 识别结果文本
        """
        pass

    @abstractmethod
    def synthesize(self, text: str, voice: str = "zh-CN-XiaoxiaoNeural",
                   output_format: str = "mp3") -> bytes:
        """
        TTS 语音合成

        Args:
            text:          待合成文本
            voice:         语音名称
            output_format: 输出格式（mp3/wav/ogg）

        Returns:
            bytes: 音频数据
        """
        pass

    @abstractmethod
    def synthesize_to_file(self, text: str, output_file: str,
                           voice: str = "zh-CN-XiaoxiaoNeural") -> bool:
        """
        语音合成到文件

        Args:
            text:        待合成文本
            output_file: 输出文件路径
            voice:       语音名称

        Returns:
            bool: 是否成功
        """
        pass

    @abstractmethod
    def is_available(self) -> bool:
        """检查客户端是否可用"""
        pass
