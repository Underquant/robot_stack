"""
YOLO 配置加载器 — 从 JSON 文件读取模型和场景配置

配置结构：
  data/models/*.json      → 模型配置（路径、阈值、类别等）
  data/scenarios/*.json   → 场景配置（引用模型、业务规则等）
"""

import json
import os
from typing import Optional, Dict, Any, List

from ...common import log
from ...common.config.config_utils import (
    get_config_path as _get_config_path,
    get_project_root,
)


def _data_dir() -> str:
    """数据根目录 —— 惰性求值，避免 import 期取工程根导致的顺序陷阱。"""
    return _get_config_path("dir_data", os.path.join(get_project_root(), "data"))


def _model_config_dir() -> str:
    return os.path.join(_data_dir(), "models")


def _scenario_config_dir() -> str:
    return os.path.join(_data_dir(), "scenarios")


def _get_project_root() -> str:
    return get_project_root()


def _load_json_file(file_path: str) -> Optional[Dict[str, Any]]:
    try:
        with open(file_path, "r", encoding="utf-8") as f:
            return json.load(f)
    except FileNotFoundError:
        log("ai", "ERROR", f"配置文件不存在: {file_path}")
        return None
    except json.JSONDecodeError as e:
        log("ai", "ERROR", f"JSON 解析错误: {file_path}, {e}")
        return None


def load_model_config(model_id: str) -> Optional[Dict[str, Any]]:
    """
    加载模型配置

    Args:
        model_id: 模型 ID（JSON 文件名，不含 .json）

    Returns:
        模型配置字典，包含 model_path, model_type, confidence_threshold 等
    """
    root = _get_project_root()
    config_path = os.path.join(root, _model_config_dir(), f"{model_id}.json")

    config = _load_json_file(config_path)
    if config is None:
        return None

    log("ai", "INFO", f"加载模型配置: {model_id} -> {config.get('model_path', '')}")
    return config


def load_scenario_config(scenario_id: str) -> Optional[Dict[str, Any]]:
    """
    加载场景配置

    Args:
        scenario_id: 场景 ID（JSON 文件名，不含 .json）

    Returns:
        场景配置字典，包含 models, business_logic, display_settings 等
    """
    root = _get_project_root()
    config_path = os.path.join(root, _scenario_config_dir(), f"{scenario_id}.json")

    config = _load_json_file(config_path)
    if config is None:
        return None

    enabled = config.get("enabled", True)
    if not enabled:
        log("ai", "WARN", f"场景已禁用: {scenario_id}")
        return None

    log("ai", "INFO", f"加载场景配置: {scenario_id} ({config.get('name', '')})")
    return config


def list_models() -> List[str]:
    """列出所有可用模型"""
    root = _get_project_root()
    model_dir = os.path.join(root, _model_config_dir())

    if not os.path.exists(model_dir):
        return []

    models = []
    for filename in os.listdir(model_dir):
        if filename.endswith(".json") and not filename.startswith("."):
            model_id = filename[:-5]
            models.append(model_id)

    log("ai", "INFO", f"发现 {len(models)} 个模型: {models}")
    return models


def list_scenarios() -> List[str]:
    """列出所有可用场景"""
    root = _get_project_root()
    scenario_dir = os.path.join(root, _scenario_config_dir())

    if not os.path.exists(scenario_dir):
        return []

    scenarios = []
    for filename in os.listdir(scenario_dir):
        if filename.endswith(".json") and not filename.startswith("."):
            scenario_id = filename[:-5]
            scenarios.append(scenario_id)

    log("ai", "INFO", f"发现 {len(scenarios)} 个场景: {scenarios}")
    return scenarios


def resolve_model_path(model_id: str) -> Optional[str]:
    """解析模型文件路径"""
    config = load_model_config(model_id)
    if config is None:
        return None

    model_path = config.get("model_path", "")
    if not model_path:
        log("ai", "ERROR", f"模型路径为空: {model_id}")
        return None

    root = _get_project_root()
    full_path = os.path.join(root, model_path)

    if not os.path.exists(full_path):
        log("ai", "ERROR", f"模型文件不存在: {full_path}")
        return None

    return full_path


def get_scenario_models(scenario_id: str) -> Optional[List[Dict[str, Any]]]:
    """获取场景引用的模型列表"""
    config = load_scenario_config(scenario_id)
    if config is None:
        return None

    return config.get("models", [])
