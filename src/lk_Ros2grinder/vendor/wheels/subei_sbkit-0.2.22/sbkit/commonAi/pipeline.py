"""
AI 推理管线配置与执行器 — 支持自定义模型组合

核心概念：
  - PipelineStep: 单个模型步骤（model_path + task + 参数）
  - PipelineConfig: 管线配置（步骤列表 + 后处理规则）
  - PipelineRunner: 管线执行器（按配置执行多阶段推理）

预设管线：
  - grasp_preset(): 抓取检测管线（yolo11n + yolo11n-pose）
"""

from typing import Optional, List, Dict, Any, Callable
import json
from dataclasses import dataclass

from ..common import log


@dataclass
class PipelineStep:
    """
    管线步骤配置

    Args:
        name:           步骤名称（用于结果索引）
        model_path:     模型权重文件路径
        task:           任务类型（detect/classify/pose）
        device:         设备（auto/cuda/cpu）
        conf_threshold: 置信度阈值（默认0.5）
        target_labels:  目标类别过滤（仅detect任务有效）
        label_alias:    类别别名重映射
        enabled:        是否启用此步骤
    """
    name: str
    model_path: str
    task: str = "detect"
    device: str = "auto"
    conf_threshold: float = 0.5
    target_labels: Optional[List[str]] = None
    label_alias: Optional[Dict[str, str]] = None
    enabled: bool = True


@dataclass
class PostProcessRule:
    """
    后处理规则配置

    Args:
        name:     规则名称
        type:     规则类型（iou_match/empty_check/custom）
        params:   规则参数
        callback: 自定义回调函数（type=custom时使用）
    """
    name: str
    type: str
    params: Optional[Dict[str, Any]] = None
    callback: Optional[Callable] = None


@dataclass
class PipelineConfig:
    """
    管线配置

    Args:
        name:           管线名称
        steps:          步骤列表
        post_process:   后处理规则列表
    """
    name: str
    steps: List[PipelineStep]
    post_process: Optional[List[PostProcessRule]] = None


class PipelineRunner:
    """管线执行器"""

    def __init__(self, config: PipelineConfig):
        self.config = config
        self._clients = {}

    def _get_client(self, step: PipelineStep):
        key = f"{step.name}_{step.model_path}_{step.task}"
        if key not in self._clients:
            from .yolo.factory import create_yolo_client
            client = create_yolo_client(
                model_path=step.model_path,
                task=step.task,
                device=step.device,
            )

            if step.label_alias:
                client.set_label_alias(step.label_alias)

            self._clients[key] = client

        return self._clients[key]

    def _xywh_to_xyxy(self, bbox: List[float]) -> List[float]:
        x, y, w, h = bbox
        return [x - w / 2, y - h / 2, x + w / 2, y + h / 2]

    def _calculate_iou(self, box1: List[float], box2: List[float]) -> float:
        x1_min, y1_min, x1_max, y1_max = box1
        x2_min, y2_min, x2_max, y2_max = box2

        inter_x_min = max(x1_min, x2_min)
        inter_y_min = max(y1_min, y2_min)
        inter_x_max = min(x1_max, x2_max)
        inter_y_max = min(y1_max, y2_max)

        inter_w = max(0, inter_x_max - inter_x_min)
        inter_h = max(0, inter_y_max - inter_y_min)
        inter_area = inter_w * inter_h

        area1 = (x1_max - x1_min) * (y1_max - y1_min)
        area2 = (x2_max - x2_min) * (y2_max - y2_min)
        union_area = area1 + area2 - inter_area

        if union_area == 0:
            return 0.0
        return inter_area / union_area

    def _extract_hand_boxes(self, pose_results: List[Dict[str, Any]],
                           img_width: int, img_height: int,
                           hand_box_scale: float = 0.15) -> List[Dict[str, Any]]:
        wrist_indices = [9, 10]
        hand_boxes = []

        for pose in pose_results:
            keypoints = pose.get("keypoints", [])

            for wrist_idx in wrist_indices:
                if wrist_idx < len(keypoints):
                    kp = keypoints[wrist_idx]
                    confidence = kp.get("confidence", 0.0)

                    if confidence < 0.5:
                        continue

                    x, y = kp.get("x", 0), kp.get("y", 0)

                    scale_w = img_width * hand_box_scale
                    scale_h = img_height * hand_box_scale

                    x_min = max(0, x - scale_w)
                    y_min = max(0, y - scale_h)
                    x_max = min(img_width, x + scale_w)
                    y_max = min(img_height, y + scale_h)

                    hand_boxes.append({
                        "x_min": x_min,
                        "y_min": y_min,
                        "x_max": x_max,
                        "y_max": y_max,
                        "wrist_idx": wrist_idx,
                        "confidence": confidence,
                    })

        return hand_boxes

    def _apply_post_process(self, results: Dict[str, Any],
                           img_width: int, img_height: int) -> Dict[str, Any]:
        if not self.config.post_process:
            return results

        processed = results.copy()

        for rule in self.config.post_process:
            if rule.type == "iou_match":
                source_step = rule.params.get("source_step", "")
                target_step = rule.params.get("target_step", "")
                iou_threshold = rule.params.get("iou_threshold", 0.25)
                source_type = rule.params.get("source_type", "hand")
                hand_box_scale = rule.params.get("hand_box_scale", 0.15)

                if source_step not in results or target_step not in results:
                    continue

                source_results = results[source_step]
                target_results = results[target_step]

                if source_type == "hand":
                    hand_boxes = self._extract_hand_boxes(
                        source_results, img_width, img_height, hand_box_scale
                    )
                else:
                    hand_boxes = []
                    for item in source_results:
                        bbox_xywh = item.get("bbox", [])
                        if len(bbox_xywh) == 4:
                            bbox_xyxy = self._xywh_to_xyxy(bbox_xywh)
                            hand_boxes.append({
                                "x_min": bbox_xyxy[0],
                                "y_min": bbox_xyxy[1],
                                "x_max": bbox_xyxy[2],
                                "y_max": bbox_xyxy[3],
                                "wrist_idx": 0,
                                "confidence": item.get("confidence", 0.0),
                            })

                matched_items = []
                grasped_items = []
                empty_hand = len(hand_boxes) > 0

                for item in target_results:
                    bbox_xywh = item.get("bbox", [])
                    if len(bbox_xywh) != 4:
                        matched_items.append(item)
                        continue

                    bbox_xyxy = self._xywh_to_xyxy(bbox_xywh)
                    item_info = item.copy()
                    item_info["grasped_by"] = []

                    is_grasped = False

                    for hand in hand_boxes:
                        hand_bbox_xyxy = [hand["x_min"], hand["y_min"], hand["x_max"], hand["y_max"]]
                        iou = self._calculate_iou(bbox_xyxy, hand_bbox_xyxy)

                        if iou > iou_threshold:
                            is_grasped = True
                            empty_hand = False
                            item_info["grasped_by"].append({
                                "wrist_idx": hand["wrist_idx"],
                                "iou": round(iou, 2),
                                "hand_bbox": hand_bbox_xyxy,
                            })

                    if is_grasped:
                        grasped_items.append(item_info)

                    matched_items.append(item_info)

                processed[target_step] = matched_items
                processed["status"] = "empty_hand" if empty_hand else "grasping"
                processed["hand_count"] = len(hand_boxes)
                processed["hand_boxes"] = hand_boxes
                processed["grasped_items"] = grasped_items

            elif rule.type == "empty_check":
                check_step = rule.params.get("check_step", "")
                if check_step in results:
                    processed["has_objects"] = len(results[check_step]) > 0

            elif rule.type == "custom" and rule.callback:
                processed = rule.callback(processed)

        return processed

    def run(self, image_file: str) -> Dict[str, Any]:
        """执行管线推理"""
        from PIL import Image

        img = Image.open(image_file)
        img_width, img_height = img.size

        results = {}

        for step in self.config.steps:
            if not step.enabled:
                continue

            log("ai", "INFO", f"执行步骤: {step.name} ({step.task})")

            client = self._get_client(step)

            if step.task == "detect":
                step_results = client.detect(
                    image_file,
                    conf_threshold=step.conf_threshold,
                    target_labels=step.target_labels,
                )
            elif step.task == "classify":
                step_results = client.classify(image_file)
            elif step.task == "pose":
                step_results = client.pose(image_file, conf_threshold=step.conf_threshold)
            else:
                log("ai", "WARN", f"未知任务类型: {step.task}")
                continue

            results[step.name] = step_results

        results = self._apply_post_process(results, img_width, img_height)

        log("ai", "INFO", f"管线执行完成: {self.config.name}")
        return results

    def run_from_bytes(self, image_bytes: bytes) -> Dict[str, Any]:
        """从字节流执行管线推理"""
        import io
        from PIL import Image

        img = Image.open(io.BytesIO(image_bytes))
        img_width, img_height = img.size

        results = {}

        for step in self.config.steps:
            if not step.enabled:
                continue

            log("ai", "INFO", f"执行步骤: {step.name} ({step.task})")

            client = self._get_client(step)

            if step.task == "detect":
                step_results = client.detect_from_bytes(
                    image_bytes,
                    conf_threshold=step.conf_threshold,
                    target_labels=step.target_labels,
                )
            elif step.task == "classify":
                log("ai", "WARN", "classify_from_bytes 暂不支持")
                continue
            elif step.task == "pose":
                step_results = client.pose_from_bytes(image_bytes, conf_threshold=step.conf_threshold)
            else:
                log("ai", "WARN", f"未知任务类型: {step.task}")
                continue

            results[step.name] = step_results

        results = self._apply_post_process(results, img_width, img_height)

        log("ai", "INFO", f"管线执行完成: {self.config.name}")
        return results

    def is_available(self) -> bool:
        for step in self.config.steps:
            if step.enabled:
                client = self._get_client(step)
                if not client.is_available():
                    return False
        return True


def grasp_preset(detect_model: str = "yolo11n.pt",
                 pose_model: str = "yolo11n-pose.pt",
                 device: str = "auto",
                 iou_threshold: float = 0.25) -> PipelineConfig:
    """
    抓取检测管线预设

    管线结构：
      1. detect: yolo11n.pt 检测物品（绿色框）
      2. pose:   yolo11n-pose.pt 识别人体关键点，推算手部框（红色框）

    后处理：
      - IOU > 0.25 判定抓取
      - 画面有手、无重叠物品 → 空手状态

    Args:
        detect_model:   物品检测模型
        pose_model:     姿态估计模型
        device:         设备
        iou_threshold:  IOU 阈值

    Returns:
        PipelineConfig 实例
    """
    steps = [
        PipelineStep(
            name="detect",
            model_path=detect_model,
            task="detect",
            device=device,
            conf_threshold=0.5,
        ),
        PipelineStep(
            name="pose",
            model_path=pose_model,
            task="pose",
            device=device,
            conf_threshold=0.5,
        ),
    ]

    post_process = [
        PostProcessRule(
            name="grasp_detection",
            type="iou_match",
            params={
                "source_step": "pose",
                "target_step": "detect",
                "source_type": "hand",
                "iou_threshold": iou_threshold,
                "hand_box_scale": 0.15,
            },
        ),
    ]

    return PipelineConfig(
        name="grasp_detection",
        steps=steps,
        post_process=post_process,
    )


def load_config_from_json(json_str: str) -> PipelineConfig:
    """从 JSON 字符串加载配置"""
    data = json.loads(json_str)
    return _parse_config(data)


def load_config_from_file(file_path: str) -> PipelineConfig:
    """从 JSON/YAML 文件加载配置"""
    if file_path.endswith(".yaml") or file_path.endswith(".yml"):
        try:
            import yaml
            with open(file_path, "r", encoding="utf-8") as f:
                data = yaml.safe_load(f)
            return _parse_config(data)
        except ImportError:
            log("ai", "ERROR", "yaml 库未安装，请执行: pip install pyyaml")
            raise
    else:
        with open(file_path, "r", encoding="utf-8") as f:
            data = json.load(f)
        return _parse_config(data)


def _parse_config(data: Dict[str, Any]) -> PipelineConfig:
    steps = []
    for step_data in data.get("steps", []):
        steps.append(PipelineStep(**step_data))

    post_process = []
    for rule_data in data.get("post_process", []):
        post_process.append(PostProcessRule(**rule_data))

    return PipelineConfig(
        name=data.get("name", "unnamed"),
        steps=steps,
        post_process=post_process if post_process else None,
    )


def create_pipeline(config: PipelineConfig) -> PipelineRunner:
    """创建管线执行器"""
    log("ai", "START", f"创建管线: {config.name}, 步骤数: {len(config.steps)}")
    return PipelineRunner(config)
