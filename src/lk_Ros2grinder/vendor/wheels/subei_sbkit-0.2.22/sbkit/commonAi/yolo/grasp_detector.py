"""
抓取检测模块 — 双模型协同推理管线（配置驱动版本）

管线架构：
  1. yolo11n.pt      → 检测物品（工件、工具、日常物料）—— 绿色框
  2. yolo11n-pose.pt → 识别人体关键点，推算手部框 —— 红色框

判定逻辑（从场景配置读取）：
  - no_activity:   只检测到绿色物品框，无红色手框
  - empty_hand:    只有红色手框，无绿色物品重叠或重叠面积很小
  - grabbing:      红色手框与绿色工件框大面积重叠（IOU > threshold）

状态稳定性（时序平滑）：
  - iou_release_threshold: 离开"抓取"的 IOU 下限（滞后死区）
  - stability_frames:      连续 N 帧相同才切换状态
"""

import time
from typing import Optional, List, Dict, Any

from ...common import log
from .config_loader import load_scenario_config, load_model_config, resolve_model_path
from .grasp_geometry import (
    box_center_distance_to_box,
    box_has_area,
    calculate_iou,
    xywh_to_xyxy,
)
from .grasp_hand_geometry import (
    ELBOW_MAP as _ELBOW_MAP,
    PALM_CENTER_IDXS as _PALM_CENTER_IDXS,
    extract_hand_boxes,
)
from .grasp_status import (
    StatusSmoother,
    determine_status,
    evaluate_condition,
    evaluate_rule,
)


class GraspDetector:
    """抓取检测器 — 双模型协同推理（配置驱动）"""

    DEFAULT_HAND_BOX_SCALE = 0.15
    DEFAULT_HAND_BOX_OFFSET = 0.15
    DEFAULT_IOU_THRESHOLD = 0.25
    DEFAULT_IOU_RELEASE_THRESHOLD = 0.15
    DEFAULT_PROXIMITY_THRESHOLD = 150
    DEFAULT_STABILITY_FRAMES = 5
    DEFAULT_KEYPOINT_CONFIDENCE = 0.5
    DEFAULT_WRIST_INDICES = [9, 10]
    DEFAULT_STATUS = "no_activity"

    def __init__(self, scenario_id: str = "", scenario_config: Optional[Dict[str, Any]] = None,
                 device: str = "auto"):
        self.scenario_id = scenario_id
        self.scenario_config = scenario_config or {}
        self.device = device
        self._detect_client = None
        self._pose_client = None
        self._detect_model_id = ""
        self._pose_model_id = ""
        self._iou_threshold = self.DEFAULT_IOU_THRESHOLD
        self._iou_release_threshold = self.DEFAULT_IOU_RELEASE_THRESHOLD
        self._proximity_threshold = self.DEFAULT_PROXIMITY_THRESHOLD
        self._stability_frames = self.DEFAULT_STABILITY_FRAMES
        self._hand_box_scale = self.DEFAULT_HAND_BOX_SCALE
        self._hand_box_offset = self.DEFAULT_HAND_BOX_OFFSET
        self._keypoint_confidence = self.DEFAULT_KEYPOINT_CONFIDENCE
        self._default_status = self.DEFAULT_STATUS
        self._wrist_indices = self.DEFAULT_WRIST_INDICES
        self._business_rules = []
        self._exclude_classes = set()
        self._detect_target_classes = set()
        self._pose_target_classes = set()
        self._class_name_map: Dict[int, str] = {}  # class_id -> config中文名
        self._detect_params = {}
        self._pose_params = {}
        self._last_diag_key: Optional[tuple] = None  # 诊断日志限流

        self._status_smoother = StatusSmoother(self._default_status)

        if scenario_id:
            self._load_scenario_config(scenario_id)
        elif scenario_config:
            self._apply_scenario_config(scenario_config)

    def reset_smoothing(self):
        """重置时序平滑状态（切换场景或重新开始时调用）"""
        self._status_smoother.reset()
        log("ai", "INFO", f"时序平滑已重置: status={self._default_status}")

    def _load_scenario_config(self, scenario_id: str):
        config = load_scenario_config(scenario_id)
        if config is None:
            log("ai", "WARN", f"场景配置加载失败，使用默认配置: {scenario_id}")
            return

        self.scenario_config = config
        self._apply_scenario_config(config)

    def _apply_scenario_config(self, config: Dict[str, Any]):
        models = config.get("models", [])
        for model_cfg in models:
            model_id = model_cfg.get("model_id", "")
            alias = model_cfg.get("alias", "")
            target_categories = model_cfg.get("target_categories", {})

            if alias == "object_detector":
                self._detect_model_id = model_id
                self._detect_params = model_cfg.get("params", {})
                for cat_group in target_categories.values():
                    for cat in cat_group:
                        cid = cat.get("id")
                        self._detect_target_classes.add(cid)
                        self._class_name_map[cid] = cat.get("name", "")
            elif alias == "hand_detector":
                self._pose_model_id = model_id
                self._pose_params = model_cfg.get("params", {})
                for cat_group in target_categories.values():
                    for cat in cat_group:
                        self._pose_target_classes.add(cat.get("id"))

        business_logic = config.get("business_logic", {})
        grab_detection = business_logic.get("grab_detection", {})

        self._iou_threshold = grab_detection.get("iou_threshold", self.DEFAULT_IOU_THRESHOLD)
        self._iou_release_threshold = grab_detection.get(
            "iou_release_threshold", self.DEFAULT_IOU_RELEASE_THRESHOLD)
        self._proximity_threshold = grab_detection.get(
            "proximity_threshold", self.DEFAULT_PROXIMITY_THRESHOLD)
        self._stability_frames = grab_detection.get("stability_frames", self.DEFAULT_STABILITY_FRAMES)
        self._hand_box_scale = grab_detection.get("hand_box_scale", self.DEFAULT_HAND_BOX_SCALE)
        self._hand_box_offset = grab_detection.get("hand_box_offset", self.DEFAULT_HAND_BOX_OFFSET)
        self._keypoint_confidence = grab_detection.get(
            "keypoint_confidence_threshold", self.DEFAULT_KEYPOINT_CONFIDENCE)
        self._default_status = grab_detection.get("default_status", self.DEFAULT_STATUS)
        self._business_rules = grab_detection.get("rules", [])
        self._exclude_classes = set(grab_detection.get("exclude_classes", []))

        if self._pose_model_id:
            pose_config = load_model_config(self._pose_model_id)
            if pose_config:
                keypoints = pose_config.get("keypoints", {})
                self._wrist_indices = keypoints.get("wrist_keypoints", self.DEFAULT_WRIST_INDICES)
            else:
                log("ai", "WARN", f"姿态模型配置加载失败，使用默认腕部索引: {self._pose_model_id}")

        log("ai", "INFO", f"场景配置应用完成: iou_threshold={self._iou_threshold}, "
                          f"iou_release={self._iou_release_threshold}, "
                          f"proximity={self._proximity_threshold}px, "
                          f"stability_frames={self._stability_frames}, "
                          f"keypoint_confidence={self._keypoint_confidence}, "
                          f"wrist_indices={self._wrist_indices}, rules={len(self._business_rules)}, "
                          f"detect_classes={self._detect_target_classes}, "
                          f"pose_classes={self._pose_target_classes}")

    def _create_client(self, model_id: str, default_path: str, default_task: str):
        """创建 YOLO 客户端（detect/pose 公共逻辑）"""
        from .factory import create_yolo_client

        if model_id:
            model_path = resolve_model_path(model_id)
            config = load_model_config(model_id)
            task = config.get("model_type", default_task) if config else default_task
        else:
            model_path = default_path
            task = default_task

        return create_yolo_client(model_path=model_path, task=task, device=self.device)

    def _get_detect_client(self):
        if self._detect_client is None:
            self._detect_client = self._create_client(
                self._detect_model_id, "yolo11n.pt", "detect")
        return self._detect_client

    def _get_pose_client(self):
        if self._pose_client is None:
            self._pose_client = self._create_client(
                self._pose_model_id, "yolo11n-pose.pt", "pose")
        return self._pose_client

    def _xywh_to_xyxy(self, bbox: List[float]) -> List[float]:
        return xywh_to_xyxy(bbox)

    def _calculate_iou(self, box1: List[float], box2: List[float]) -> float:
        return calculate_iou(box1, box2)

    def _filter_detect_results(self, results: List[Dict[str, Any]]) -> List[Dict[str, Any]]:
        if not self._detect_target_classes:
            return results

        filtered = []
        for item in results:
            class_id = item.get("class_id")
            if class_id in self._detect_target_classes:
                filtered.append(item)

        if len(results) > len(filtered):
            log("ai", "INFO", f"类别过滤: {len(results)} -> {len(filtered)}")

        return filtered

    def _extract_hand_boxes(self, pose_results: List[Dict[str, Any]],
                           img_width: int, img_height: int) -> List[Dict[str, Any]]:
        return extract_hand_boxes(
            pose_results,
            img_width,
            img_height,
            wrist_indices=self._wrist_indices,
            keypoint_confidence=self._keypoint_confidence,
        )

    PALM_CENTER_IDXS = list(_PALM_CENTER_IDXS)
    ELBOW_MAP = dict(_ELBOW_MAP)

    def _eval_single_condition(self, field: str, op: str, value: Any,
                               has_object_box: bool, has_hand_box: bool,
                               max_iou: float) -> Optional[bool]:
        """评估单个条件。返回 None 表示未知 field/op（将告警并跳过）。"""
        return evaluate_condition(
            field,
            op,
            value,
            has_object_box=has_object_box,
            has_hand_box=has_hand_box,
            max_iou=max_iou,
        )

    def _evaluate_rule_condition(self, rule: Dict[str, Any],
                                 has_object_box: bool, has_hand_box: bool,
                                 max_iou: float) -> bool:
        return evaluate_rule(
            rule,
            has_object_box=has_object_box,
            has_hand_box=has_hand_box,
            max_iou=max_iou,
        )

    def _determine_status(self, has_object_box: bool, has_hand_box: bool,
                          max_iou: float) -> str:
        return determine_status(
            has_object_box=has_object_box,
            has_hand_box=has_hand_box,
            max_iou=max_iou,
            current_status=self._status_smoother.status,
            rules=self._business_rules,
            default_status=self._default_status,
            iou_threshold=self._iou_threshold,
            iou_release_threshold=self._iou_release_threshold,
        )

    def _smooth_status(self, raw_status: str) -> str:
        """时序平滑：连续 N 帧相同才切换状态"""
        return self._status_smoother.update(raw_status, self._stability_frames)

    def _run_pipeline(self, detect_results: List[Dict[str, Any]],
                      pose_results: List[Dict[str, Any]],
                      img_width: int, img_height: int) -> Dict[str, Any]:
        """公共推理管线：过滤、手框提取、IOU 计算、状态判定、结果构建"""
        detect_results = self._filter_detect_results(detect_results)
        # 排除用户指定的 class_id（如背景杂物）
        if self._exclude_classes:
            before = len(detect_results)
            detect_results = [d for d in detect_results
                              if d.get("class_id") not in self._exclude_classes]
            if len(detect_results) < before:
                log("ai", "DEBUG", f"排除物品: {before} → {len(detect_results)}")
        hand_boxes = self._extract_hand_boxes(pose_results, img_width, img_height)

        items = []
        grasped_items = []
        max_iou = 0.0
        min_dist = 9999.0  # 最近手-物品距离

        for item in detect_results:
            item_bbox_xywh = item.get("bbox", [])
            if len(item_bbox_xywh) != 4:
                continue

            class_id = item.get("class_id", -1)
            is_person = (class_id == 0)

            item_bbox_xyxy = self._xywh_to_xyxy(item_bbox_xywh)
            # 跳过零面积框
            if not box_has_area(item_bbox_xyxy):
                continue

            item_info = {
                "label": self._class_name_map.get(class_id,
                                                  item.get("label", "")),
                "class_id": class_id,
                "confidence": item.get("confidence", 0.0),
                "bbox": item_bbox_xywh,
                "bbox_xyxy": item_bbox_xyxy,
                "grasped_by": [],
            }

            is_grasped = False

            # 排除"人"，不计算人与手的 IOU / 距离
            if not is_person:
                for hand in hand_boxes:
                    hand_bbox_xyxy = [hand["x_min"], hand["y_min"],
                                      hand["x_max"], hand["y_max"]]
                    # 跳过零面积手框
                    if not box_has_area(hand_bbox_xyxy):
                        continue

                    # IOU 判定
                    iou = self._calculate_iou(item_bbox_xyxy, hand_bbox_xyxy)
                    max_iou = max(max_iou, iou)

                    # 距离判定：手框中心 → 物品框最近边
                    dist = box_center_distance_to_box(
                        hand_bbox_xyxy,
                        item_bbox_xyxy,
                    )
                    min_dist = min(min_dist, dist)

                    # IOU 或 距离任一满足即判定为抓取
                    if iou > self._iou_threshold or dist < self._proximity_threshold:
                        is_grasped = True
                        item_info["grasped_by"].append({
                            "wrist_idx": hand["wrist_idx"],
                            "iou": round(iou, 2),
                            "distance_px": round(dist, 0),
                            "hand_bbox": hand_bbox_xyxy,
                        })

            if is_grasped:
                grasped_items.append(item_info)

            items.append(item_info)

        # 距离判定兜底：有被抓取物品但 IOU 不足时，提升 max_iou 使状态判定正确
        if len(grasped_items) > 0 and max_iou < self._iou_threshold:
            max_iou = self._iou_threshold

        # has_object_box
        has_object_box = len(items) > 0
        has_hand_box = len(hand_boxes) > 0
        raw_status = self._determine_status(has_object_box, has_hand_box, max_iou)
        status = self._smooth_status(raw_status)

        # 诊断日志（限流：只在关键指标变化时输出）
        diag_key = (raw_status, status, len(items), len(hand_boxes))
        if diag_key != self._last_diag_key:
            self._last_diag_key = diag_key
            item_labels = [it.get("label", "?") for it in items]
            # 手框和物品框坐标诊断
            hb_strs = [f"W{h['wrist_idx']}({h['x_min']:.0f},{h['y_min']:.0f})-({h['x_max']:.0f},{h['y_max']:.0f})" for h in hand_boxes]
            ib_strs = [f"{it['label']}({it['bbox_xyxy'][0]:.0f},{it['bbox_xyxy'][1]:.0f})-({it['bbox_xyxy'][2]:.0f},{it['bbox_xyxy'][3]:.0f})" for it in items]
            log("ai", "DEBUG",
                f"detect: items={item_labels}, hand={len(hand_boxes)}, "
                f"iou={max_iou:.2f}, dist={min_dist:.0f}px "
                f"→ raw={raw_status} → sm={status}")
            log("ai", "DEBUG",
                f"  手框: {', '.join(hb_strs)}")
            log("ai", "DEBUG",
                f"  物品框: {', '.join(ib_strs)}, img={img_width}x{img_height}")

        result = {
            "status": status,
            "status_name": self._get_status_name(status),
            "raw_status": raw_status,
            "hand_count": len(hand_boxes),
            "hand_boxes": hand_boxes,
            "item_count": len(items),
            "items": items,
            "grasped_items": grasped_items,
            "max_iou": round(max_iou, 2),
            "min_distance_px": round(min_dist, 0),
            "scenario_id": self.scenario_id,
            "excluded_ids": list(self._exclude_classes),
        }

        scenario_name = self.scenario_config.get("name", "抓取检测")
        log_message = self._get_status_log_message(status, len(grasped_items))
        log("ai", "INFO", f"{scenario_name}：{log_message}")

        return result

    def _build_error_result(self, error_msg: str) -> Dict[str, Any]:
        """构建检测失败时的返回结果"""
        return {
            "status": "error",
            "status_name": "检测失败",
            "error": error_msg,
            "hand_count": 0,
            "hand_boxes": [],
            "item_count": 0,
            "items": [],
            "grasped_items": [],
            "max_iou": 0.0,
            "scenario_id": self.scenario_id,
        }

    def detect_grasp(self, image_file: str, conf_threshold: float = 0.5,
                     detect_conf_threshold: Optional[float] = None,
                     pose_conf_threshold: Optional[float] = None) -> Dict[str, Any]:
        from PIL import Image

        detect_client = self._get_detect_client()
        pose_client = self._get_pose_client()

        try:
            with Image.open(image_file) as img:
                img_width, img_height = img.size

            # 优先级: 参数覆盖 > 配置 > fallback
            detect_conf = (detect_conf_threshold
                           if detect_conf_threshold is not None
                           else self._detect_params.get("confidence_threshold", conf_threshold))
            pose_conf = (pose_conf_threshold
                         if pose_conf_threshold is not None
                         else self._pose_params.get("confidence_threshold", conf_threshold))

            detect_results = detect_client.detect(image_file, conf_threshold=detect_conf)
            pose_results = pose_client.pose(image_file, conf_threshold=pose_conf)
        except Exception as e:
            log("ai", "ERROR", f"抓取检测失败: {e}")
            return self._build_error_result(str(e))

        return self._run_pipeline(detect_results, pose_results, img_width, img_height)

    def detect_grasp_from_bytes(self, image_bytes: bytes,
                                conf_threshold: float = 0.5,
                                detect_conf_threshold: Optional[float] = None,
                                pose_conf_threshold: Optional[float] = None) -> Dict[str, Any]:
        import io
        from PIL import Image

        detect_client = self._get_detect_client()
        pose_client = self._get_pose_client()

        try:
            with Image.open(io.BytesIO(image_bytes)) as img:
                img_width, img_height = img.size

            detect_conf = (detect_conf_threshold
                           if detect_conf_threshold is not None
                           else self._detect_params.get("confidence_threshold", conf_threshold))
            pose_conf = (pose_conf_threshold
                         if pose_conf_threshold is not None
                         else self._pose_params.get("confidence_threshold", conf_threshold))

            # ── 内嵌计时（供上层性能面板消费） ──
            t0 = time.monotonic()
            detect_results = detect_client.detect_from_bytes(
                image_bytes, conf_threshold=detect_conf)
            t_detect = (time.monotonic() - t0) * 1000

            t0 = time.monotonic()
            pose_results = pose_client.pose_from_bytes(
                image_bytes, conf_threshold=pose_conf)
            t_pose = (time.monotonic() - t0) * 1000
        except Exception as e:
            log("ai", "ERROR", f"抓取检测失败: {e}")
            return self._build_error_result(str(e))

        result = self._run_pipeline(detect_results, pose_results, img_width, img_height)
        result["_timing"] = {"detect_ms": t_detect, "pose_ms": t_pose}
        return result

    def _get_status_name(self, status: str) -> str:
        for rule in self._business_rules:
            if rule.get("id") == status:
                return rule.get("name", status)
        return status

    def _get_status_log_message(self, status: str, grasped_count: int = 0) -> str:
        for rule in self._business_rules:
            if rule.get("id") == status:
                message = rule.get("log_message", "")
                if message:
                    return message.replace("${grasped_count}", str(grasped_count))
        return status

    def warmup(self):
        """预热双模型 — 可在后台线程调用，避免首帧卡顿"""
        try:
            detect = self._get_detect_client()
            pose = self._get_pose_client()
            log("ai", "INFO", "[WARM] Grasp detector warming up...")
            detect.warmup()
            pose.warmup()
            log("ai", "INFO", "[OK] Grasp detector warmup complete (dual-model ready)")
        except Exception as e:
            log("ai", "WARN", f"检测器预热异常（不影响正常使用）: {e}")

    def is_available(self) -> bool:
        try:
            return (self._get_detect_client().is_available() and
                    self._get_pose_client().is_available())
        except Exception as e:
            log("ai", "WARN", f"检测器不可用: {e}")
            return False


_grasp_detector: Optional[GraspDetector] = None


def create_grasp_detector(scenario_id: str = "workbench_grab",
                          device: str = "auto") -> GraspDetector:
    """创建抓取检测器（从场景配置加载）"""
    log("ai", "START", f"创建抓取检测器: scenario_id={scenario_id}, device={device}")
    return GraspDetector(scenario_id=scenario_id, device=device)


def get_grasp_detector(scenario_id: str = "") -> GraspDetector:
    """获取全局单例抓取检测器（传入 scenario_id 会强制重建）"""
    global _grasp_detector
    if _grasp_detector is None or scenario_id:
        _grasp_detector = create_grasp_detector(scenario_id=scenario_id)
    return _grasp_detector


def set_grasp_detector(detector: GraspDetector):
    """设置全局单例抓取检测器"""
    global _grasp_detector
    _grasp_detector = detector


def reset_grasp_detector():
    """重置全局单例抓取检测器"""
    global _grasp_detector
    _grasp_detector = None
