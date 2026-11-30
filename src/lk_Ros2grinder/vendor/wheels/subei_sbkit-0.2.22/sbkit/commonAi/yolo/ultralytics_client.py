"""
Ultralytics YOLOv8 客户端实现 — 支持物体检测、分类、姿态估计

内置类别别名重映射和目标类过滤机制，支持误分类容错。
"""

from typing import Optional, List, Dict, Any

from ...common import log


class UltralyticsYoloClient:
    """Ultralytics YOLOv8 客户端"""

    def __init__(self, model_path: str = "yolov8n.pt", task: str = "detect",
                 device: str = "auto"):
        self.model_path = model_path
        self.task = task
        self.device = device
        self._model = None
        self._label_alias = {}
        self._class_names = []

    def _load_model(self):
        if self._model is not None:
            return

        try:
            from ultralytics import YOLO
            log("ai", "INFO", f"加载 YOLO 模型: {self.model_path}, task={self.task}")

            self._model = YOLO(self.model_path, task=self.task)

            if hasattr(self._model, 'names') and self._model.names:
                self._class_names = list(self._model.names.values())
            log("ai", "INFO", f"模型加载完成，类别数: {len(self._class_names)}")

        except ImportError:
            log("ai", "ERROR", "ultralytics 库未安装，请执行: pip install ultralytics")
            raise
        except Exception as e:
            log("ai", "ERROR", f"模型加载失败: {e}")
            raise

    def _resolve_device(self):
        """自动检测最优设备（支持 CUDA / MPS / CPU / 自定义后端）"""
        if self.device in ("cpu", "cuda", "mps", "0"):
            # 安全兜底：显式指定 cuda/0 但 torch 没有 CUDA 时回退 cpu
            if self.device in ("cuda", "0"):
                try:
                    import torch
                    if not torch.cuda.is_available():
                        log("ai", "WARN", f"显式指定 device={self.device} 但 CUDA 不可用，回退 CPU")
                        self.device = "cpu"
                except ImportError:
                    log("ai", "WARN", f"torch 未安装，回退 CPU (原 device={self.device})")
                    self.device = "cpu"
            # 显式指定，不做自动检测
            log("ai", "INFO", f"YOLO 使用指定设备: {self.device}")
            return self.device

        # device == "auto" 或后端标识 (rknn / directml / openvino / onnx)
        if self.device == "auto":
            # 从设备优化器获取推荐
            try:
                from .device_optimizer import get_device_profile
                profile = get_device_profile()
            except Exception:
                profile = None

            if profile and profile.has_cuda:
                self.device = "cuda"
                log("ai", "INFO", "YOLO 使用 GPU (CUDA)")
            elif profile and profile.has_mps:
                self.device = "mps"
                log("ai", "INFO", "YOLO 使用 Apple MPS")
            else:
                self.device = "cpu"
                n_threads = profile.n_threads if profile else 4
                log("ai", "INFO", f"YOLO 使用 CPU ({n_threads} 线程)")
                # 设置 CPU 线程数
                try:
                    import torch
                    torch.set_num_threads(n_threads)
                except ImportError:
                    pass
        else:
            # 自定义后端字符串（rknn / directml / openvino / onnx 等）
            # 这些后端由调用方自行处理，这里仅透传
            log("ai", "INFO", f"YOLO 使用后端: {self.device}")

        return self.device

    def _apply_label_alias(self, label: str) -> str:
        return self._label_alias.get(label, label)

    def _filter_by_target_labels(self, results: List[Dict[str, Any]],
                                  target_labels: List[str]) -> List[Dict[str, Any]]:
        if not target_labels:
            return results

        lower_targets = {t.lower() for t in target_labels}
        filtered = []

        for item in results:
            original_label = item.get("label", "").lower()
            remapped_label = self._apply_label_alias(original_label).lower()

            if remapped_label in lower_targets or original_label in lower_targets:
                item["label"] = self._apply_label_alias(item["label"])
                filtered.append(item)

        if not filtered and len(results) == 1:
            log("ai", "WARN", f"无匹配目标类，但仅检测到一个物体，使用该结果: {results[0]['label']}")
            results[0]["label"] = self._apply_label_alias(results[0]["label"])
            return results

        return filtered

    def detect(self, image_file: str, conf_threshold: float = 0.5,
               target_labels: List[str] = None) -> List[Dict[str, Any]]:
        self._load_model()
        self._resolve_device()

        try:
            results = self._model(image_file, conf=conf_threshold, device=self.device)
            detections = []

            for result in results:
                if result.boxes is not None:
                    boxes = result.boxes
                    for i in range(len(boxes)):
                        box = boxes[i]
                        class_id = int(box.cls)
                        confidence = float(box.conf)
                        xywh = box.xywh[0].tolist()

                        label = self._class_names[class_id] if class_id < len(self._class_names) else str(class_id)

                        detections.append({
                            "label": label,
                            "confidence": confidence,
                            "bbox": [float(v) for v in xywh],
                            "class_id": class_id,
                        })

            log("ai", "INFO", f"YOLO detect 完成，检测到 {len(detections)} 个物体")

            return self._filter_by_target_labels(detections, target_labels)

        except Exception as e:
            log("ai", "ERROR", f"YOLO detect 失败: {e}")
            return []

    def detect_from_bytes(self, image_bytes: bytes, conf_threshold: float = 0.5,
                          target_labels: List[str] = None) -> List[Dict[str, Any]]:
        import io
        from PIL import Image

        self._load_model()
        self._resolve_device()

        try:
            image = Image.open(io.BytesIO(image_bytes))
            results = self._model(image, conf=conf_threshold, device=self.device)
            detections = []

            for result in results:
                if result.boxes is not None:
                    boxes = result.boxes
                    for i in range(len(boxes)):
                        box = boxes[i]
                        class_id = int(box.cls)
                        confidence = float(box.conf)
                        xywh = box.xywh[0].tolist()

                        label = self._class_names[class_id] if class_id < len(self._class_names) else str(class_id)

                        detections.append({
                            "label": label,
                            "confidence": confidence,
                            "bbox": [float(v) for v in xywh],
                            "class_id": class_id,
                        })

            log("ai", "INFO", f"YOLO detect_from_bytes 完成，检测到 {len(detections)} 个物体")

            return self._filter_by_target_labels(detections, target_labels)

        except Exception as e:
            log("ai", "ERROR", f"YOLO detect_from_bytes 失败: {e}")
            return []

    def classify(self, image_file: str) -> Dict[str, Any]:
        self._load_model()
        self._resolve_device()

        try:
            results = self._model(image_file, device=self.device)
            result = results[0] if results else None

            if result is None or result.probs is None:
                return {"label": "", "confidence": 0.0, "top5": []}

            probs = result.probs
            top5_indices = probs.top5
            top5_confidences = probs.top5conf

            top5 = []
            for i in range(len(top5_indices)):
                class_id = int(top5_indices[i])
                confidence = float(top5_confidences[i])
                label = self._class_names[class_id] if class_id < len(self._class_names) else str(class_id)
                top5.append({"label": label, "confidence": confidence})

            best_label = top5[0]["label"] if top5 else ""
            best_confidence = top5[0]["confidence"] if top5 else 0.0

            log("ai", "INFO", f"YOLO classify 完成，最佳类别: {best_label} ({best_confidence:.2f})")

            return {
                "label": best_label,
                "confidence": best_confidence,
                "top5": top5,
            }

        except Exception as e:
            log("ai", "ERROR", f"YOLO classify 失败: {e}")
            return {"label": "", "confidence": 0.0, "top5": []}

    def pose(self, image_file: str, conf_threshold: float = 0.5) -> List[Dict[str, Any]]:
        self._load_model()
        self._resolve_device()

        try:
            results = self._model(image_file, conf=conf_threshold, device=self.device)
            poses = []

            for result in results:
                if result.keypoints is not None:
                    keypoints = result.keypoints
                    for i in range(len(keypoints)):
                        kp = keypoints[i]
                        kp_data = kp.xy[0]
                        kp_conf = kp.conf[0]

                        bbox = []
                        if result.boxes is not None and i < len(result.boxes):
                            bbox = [float(v) for v in result.boxes[i].xywh[0].tolist()]

                        keypoint_list = []
                        for j in range(len(kp_data)):
                            keypoint_list.append({
                                "x": float(kp_data[j][0]),
                                "y": float(kp_data[j][1]),
                                "confidence": float(kp_conf[j]) if len(kp_conf) > j else 0.0,
                            })

                        poses.append({
                            "bbox": bbox,
                            "keypoints": keypoint_list,
                        })

            log("ai", "INFO", f"YOLO pose 完成，检测到 {len(poses)} 个人体")

            return poses

        except Exception as e:
            log("ai", "ERROR", f"YOLO pose 失败: {e}")
            return []

    def pose_from_bytes(self, image_bytes: bytes, conf_threshold: float = 0.5) -> List[Dict[str, Any]]:
        import io
        from PIL import Image

        self._load_model()
        self._resolve_device()

        try:
            image = Image.open(io.BytesIO(image_bytes))
            results = self._model(image, conf=conf_threshold, device=self.device)
            poses = []

            for result in results:
                if result.keypoints is not None:
                    keypoints = result.keypoints
                    for i in range(len(keypoints)):
                        kp = keypoints[i]
                        kp_data = kp.xy[0]
                        kp_conf = kp.conf[0]

                        bbox = []
                        if result.boxes is not None and i < len(result.boxes):
                            bbox = [float(v) for v in result.boxes[i].xywh[0].tolist()]

                        keypoint_list = []
                        for j in range(len(kp_data)):
                            keypoint_list.append({
                                "x": float(kp_data[j][0]),
                                "y": float(kp_data[j][1]),
                                "confidence": float(kp_conf[j]) if len(kp_conf) > j else 0.0,
                            })

                        poses.append({
                            "bbox": bbox,
                            "keypoints": keypoint_list,
                        })

            log("ai", "INFO", f"YOLO pose_from_bytes 完成，检测到 {len(poses)} 个人体")

            return poses

        except Exception as e:
            log("ai", "ERROR", f"YOLO pose_from_bytes 失败: {e}")
            return []

    def set_label_alias(self, alias_map: Dict[str, str]):
        self._label_alias.update(alias_map)
        log("ai", "INFO", f"设置类别别名: {alias_map}")

    def warmup(self, img_size: tuple = (224, 224)):
        """预热模型：加载 + 一次空推理，避免首帧 2-3s 卡顿

        在后台线程调用，提前触发模型加载和 CUDA kernel 编译。
        """
        self._load_model()
        self._resolve_device()

        try:
            import numpy as np
            dummy = np.zeros((*img_size, 3), dtype=np.uint8)
            # 任务自适应推理
            if self.task == "pose":
                self._model(dummy, device=self.device, verbose=False)
            elif self.task == "classify":
                self._model(dummy, device=self.device, verbose=False)
            else:
                self._model(dummy, conf=0.5, device=self.device,
                            verbose=False)
            log("ai", "INFO", f"[OK] Model warmup complete: {self.model_path} "
                             f"({self.task}, {self.device})")
        except Exception as e:
            log("ai", "WARN", f"模型预热跳过（不影响正常使用）: {e}")

    def is_available(self) -> bool:
        return self._model is not None

    def get_class_names(self) -> List[str]:
        if not self._class_names:
            try:
                self._load_model()
            except Exception:
                pass
        return self._class_names
