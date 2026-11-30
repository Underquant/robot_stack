"""
YOLO 客户端抽象基类 — 定义统一接口
"""

from abc import ABC, abstractmethod
from typing import Optional, List, Dict, Any


class YoloClient(ABC):
    """YOLO 客户端抽象基类"""

    @abstractmethod
    def detect(self, image_file: str, conf_threshold: float = 0.5,
               target_labels: List[str] = None) -> List[Dict[str, Any]]:
        """
        物体检测

        Args:
            image_file:    图像文件路径
            conf_threshold: 置信度阈值（0-1）
            target_labels: 目标类别过滤列表（仅返回这些类别的检测结果）

        Returns:
            List[Dict]: 检测结果列表，每项包含：
                {"label": str, "confidence": float, "bbox": [x, y, w, h], "class_id": int}
        """
        pass

    @abstractmethod
    def detect_from_bytes(self, image_bytes: bytes, conf_threshold: float = 0.5,
                          target_labels: List[str] = None) -> List[Dict[str, Any]]:
        """
        从图像字节流检测

        Args:
            image_bytes:   图像字节数据
            conf_threshold: 置信度阈值
            target_labels: 目标类别过滤列表

        Returns:
            List[Dict]: 检测结果列表
        """
        pass

    @abstractmethod
    def classify(self, image_file: str) -> Dict[str, Any]:
        """
        图像分类

        Args:
            image_file: 图像文件路径

        Returns:
            Dict: {"label": str, "confidence": float, "top5": [{"label": ..., "confidence": ...}, ...]}
        """
        pass

    @abstractmethod
    def pose(self, image_file: str, conf_threshold: float = 0.5) -> List[Dict[str, Any]]:
        """
        人体姿态估计

        Args:
            image_file:    图像文件路径
            conf_threshold: 置信度阈值

        Returns:
            List[Dict]: 姿态估计结果列表，每项包含：
                {"bbox": [x, y, w, h], "keypoints": [{"x": ..., "y": ..., "confidence": ...}, ...]}
        """
        pass

    @abstractmethod
    def set_label_alias(self, alias_map: Dict[str, str]):
        """
        设置类别别名重映射

        Args:
            alias_map: 别名映射，如 {"kite": "cup"} 表示将 kite 视为 cup
        """
        pass

    @abstractmethod
    def is_available(self) -> bool:
        """检查客户端是否可用（模型已加载）"""
        pass

    @abstractmethod
    def get_class_names(self) -> List[str]:
        """获取模型支持的类别名称列表"""
        pass
