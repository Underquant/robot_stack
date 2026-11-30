"""
速贝 AI 工具包 — 大语言模型、文本处理、语音、视觉识别、YOLO 物体检测等 AI 相关功能

模块结构：
  - llm       — LLM 客户端（支持多服务商切换）
  - text      — 文本工具（摘要、翻译、情感分析）
  - speech    — 语音处理（ASR 语音识别、TTS 语音合成）
  - vision    — 视觉识别（图像理解、OCR）
  - yolo      — YOLOv8/11 物体检测与动作识别 + 抓取检测
  - pipeline  — AI 推理管线配置与执行器（支持自定义模型组合）
  - camera_vision — 摄像头取流 + 视觉识别组合（取帧 → 识别）
"""

from .llm import LLMClient, create_llm_client, get_llm_client
from .text import util_summarize, util_translate, util_sentiment
from .speech import SpeechClient, create_speech_client, get_speech_client
from .vision import VisionClient, create_vision_client, get_vision_client
from .yolo import YoloClient, create_yolo_client, get_yolo_client, GraspDetector, create_grasp_detector, get_grasp_detector
from .pipeline import PipelineStep, PipelineConfig, PipelineRunner, grasp_preset, load_config_from_json, load_config_from_file, create_pipeline
from .vision_recognition import VisionRecognizer
from .camera_vision import CameraVision
from .frame_quality import FrameQuality, assess_frame_quality

__all__ = [
    'LLMClient',
    'create_llm_client',
    'get_llm_client',
    'util_summarize',
    'util_translate',
    'util_sentiment',
    'SpeechClient',
    'create_speech_client',
    'get_speech_client',
    'VisionClient',
    'create_vision_client',
    'get_vision_client',
    'YoloClient',
    'create_yolo_client',
    'get_yolo_client',
    'GraspDetector',
    'create_grasp_detector',
    'get_grasp_detector',
    'PipelineStep',
    'PipelineConfig',
    'PipelineRunner',
    'grasp_preset',
    'load_config_from_json',
    'load_config_from_file',
    'create_pipeline',
    'VisionRecognizer',
    'CameraVision',
    'FrameQuality',
    'assess_frame_quality',
]
