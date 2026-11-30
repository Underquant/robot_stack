"""
YOLO 客户端工厂 — 管理单例实例（配置驱动 + 自动平台优化版本）
"""

import os
import threading
from typing import Optional

from ...common import log
from .base import YoloClient
from .config_loader import load_model_config, resolve_model_path
from .ultralytics_client import UltralyticsYoloClient
from .device_optimizer import get_device_profile, get_optimal_device_str

_client: Optional[YoloClient] = None
_client_lock = threading.Lock()


def create_yolo_client(model_id: str = "", model_path: str = "",
                       task: str = "detect", device: str = "auto") -> YoloClient:
    """
    创建 YOLO 客户端（支持通过 model_id 从配置加载 + 自动平台优化）

    Args:
        model_id:   模型 ID（从 data/models/ 加载配置）
        model_path: 模型文件路径（直接指定路径，优先于 model_id）
        task:       任务类型（detect/classify/pose）
        device:     设备（auto 自动检测 / rknn / cuda / mps / directml / openvino / onnx / cpu）

    Returns:
        YoloClient 实例
    """
    resolved_path = ""
    config = None

    if model_path:
        resolved_path = model_path
    elif model_id:
        resolved_path = resolve_model_path(model_id)
        config = load_model_config(model_id)

    if not resolved_path:
        log("ai", "WARN", f"无法解析模型路径: model_id={model_id}, model_path={model_path}")
        resolved_path = "yolov8n.pt"

    # ── 自动平台优化 ──
    if device == "auto":
        device = get_optimal_device_str()
        # 自动选择最优模型格式（.pt / .rknn / .onnx）
        profile = get_device_profile()
        if profile.preferred_model_fmt != ".pt":
            from .device_optimizer import get_model_path_for_platform
            platform_path = get_model_path_for_platform(resolved_path)
            if os.path.exists(platform_path):
                resolved_path = platform_path
    # ──────────────────

    if config:
        task = config.get("model_type", task)
        log("ai", "START", f"创建 YOLO 客户端: model_id={model_id}, model_path={resolved_path}, "
                           f"task={task}, device={device}")
    else:
        log("ai", "START", f"创建 YOLO 客户端: model_path={resolved_path}, task={task}, device={device}")

    return UltralyticsYoloClient(model_path=resolved_path, task=task, device=device)


def get_yolo_client(model_id: str = "") -> YoloClient:
    """获取全局单例 YOLO 客户端"""
    global _client

    with _client_lock:
        if _client is not None and not model_id:
            return _client

        _client = create_yolo_client(model_id=model_id)
        return _client


def set_yolo_client(client: YoloClient):
    """设置全局单例客户端"""
    global _client
    with _client_lock:
        _client = client


def reset_yolo_client():
    """重置全局单例客户端"""
    global _client
    with _client_lock:
        _client = None