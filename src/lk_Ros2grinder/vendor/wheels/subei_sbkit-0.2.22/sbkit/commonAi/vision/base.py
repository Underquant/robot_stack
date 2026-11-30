"""
视觉客户端抽象基类 — 定义统一接口
"""

from abc import ABC, abstractmethod
from typing import Optional, List, Dict, Any


class VisionClient(ABC):
    """视觉客户端抽象基类"""

    @abstractmethod
    def describe(self, image_file: str, prompt: str = "") -> str:
        """
        图像描述/理解

        Args:
            image_file: 图像文件路径（支持 jpg/png/webp）
            prompt:     自定义提示词（可选）

        Returns:
            str: 图像描述结果
        """
        pass

    @abstractmethod
    def describe_from_bytes(self, image_bytes: bytes, format: str = "png",
                            prompt: str = "") -> str:
        """
        从图像字节流理解

        Args:
            image_bytes: 图像字节数据
            format:      图像格式（png/jpg/webp）
            prompt:      自定义提示词

        Returns:
            str: 图像描述结果
        """
        pass

    @abstractmethod
    def ocr(self, image_file: str) -> str:
        """
        OCR 文字识别

        Args:
            image_file: 图像文件路径

        Returns:
            str: 识别到的文字
        """
        pass

    @abstractmethod
    def ocr_from_bytes(self, image_bytes: bytes, format: str = "png") -> str:
        """
        从图像字节流 OCR

        Args:
            image_bytes: 图像字节数据
            format:      图像格式

        Returns:
            str: 识别到的文字
        """
        pass

    @abstractmethod
    def is_available(self) -> bool:
        """检查客户端是否可用"""
        pass
