"""
YOLOv8/11 物体检测与动作识别模块（配置驱动 + 自动平台优化版本）

支持三种任务模式：
  - detect:   物体检测（边界框 + 类别）
  - classify: 图像分类
  - pose:     人体姿态估计

配置驱动架构：
  - 模型配置: data/models/*.json（路径、阈值、类别等）
  - 场景配置: data/scenarios/*.json（引用模型、业务规则等）

自动平台优化 (device_optimizer):
  - RK3588 NPU → RKNN + .rknn + INT8
  - NVIDIA GPU → CUDA + .pt + FP16
  - Apple Silicon → MPS + .pt
  - Intel CPU    → OpenVINO / ONNX Runtime
  - Windows GPU  → DirectML
  - 通用 CPU     → ONNX Runtime / 纯 CPU + 线程优化

抓取检测管线：
  - GraspDetector: 双模型协同推理（yolo11n + yolo11n-pose）
    - 绿色框 = 工件/工具
    - 红色框 = 人手
    - IOU > threshold 判定抓取（阈值从配置读取）
"""

from .base import YoloClient
from .config_loader import (
    load_model_config,
    load_scenario_config,
    list_models,
    list_scenarios,
    resolve_model_path,
    get_scenario_models,
)
from .factory import create_yolo_client, get_yolo_client
from .grasp_detector import GraspDetector, create_grasp_detector, get_grasp_detector
from .device_optimizer import (
    DeviceProfile,
    detect_device,
    get_device_profile,
    reset_device_profile,
    get_optimal_device_str,
    get_model_path_for_platform,
    suggest_model_format,
)
from .platform_model_generator import (
    export_onnx,
    export_engine,
    export_openvino,
    export_model,
    generate_for_platform,
    check_rknn_available,
    rknn_export_guide,
    ExportResult,
)

__all__ = [
    'YoloClient',
    'create_yolo_client',
    'get_yolo_client',
    'GraspDetector',
    'create_grasp_detector',
    'get_grasp_detector',
    'load_model_config',
    'load_scenario_config',
    'list_models',
    'list_scenarios',
    'resolve_model_path',
    'get_scenario_models',
    # 设备优化
    'DeviceProfile',
    'detect_device',
    'get_device_profile',
    'reset_device_profile',
    'get_optimal_device_str',
    'get_model_path_for_platform',
    'suggest_model_format',
    # 平台模型生成
    'export_onnx',
    'export_engine',
    'export_openvino',
    'export_model',
    'generate_for_platform',
    'check_rknn_available',
    'rknn_export_guide',
    'ExportResult',
]
