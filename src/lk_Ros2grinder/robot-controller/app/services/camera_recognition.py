"""Recognition executed on the industrial PC for remote camera frames."""

from __future__ import annotations

import json
import os
import threading
import time
import urllib.request
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any


@dataclass(frozen=True)
class ModelSpec:
    key: str
    label: str
    relative_path: str
    expected_bytes: int


@dataclass(frozen=True)
class DetectionProfile:
    key: str
    label: str
    model_key: str
    names: tuple[str, ...]
    names_zh: tuple[str, ...]


MODEL_BASE_URL = os.environ.get(
    "CAMERA_MODEL_BASE_URL",
    "https://z2.subei88.com/Upload/Models/",
).rstrip("/") + "/"
MODEL_ROOT = Path(
    os.environ.get("CAMERA_MODEL_DIR", "/opt/robot-controller/models")
)
SETTINGS_PATH = Path(
    os.environ.get(
        "CAMERA_RECOGNITION_SETTINGS",
        "/opt/robot-controller/data/camera_recognition.json",
    )
)
MODELS = (
    ModelSpec("yolo_detect", "YOLO26n 目标检测", "yolo/yolo26n.onnx", 9_942_005),
    ModelSpec("yolo_depth", "YOLO26n 深度测距", "yolo/yolo26n-depth.onnx", 20_772_236),
    ModelSpec(
        "yolo_blueberry",
        "蓝莓成熟度检测（3 类）",
        "yolo/bb_blueberry_y7t.onnx",
        24_100_821,
    ),
    ModelSpec("ppocr_det", "PP-OCR 文本检测", "ocr/ch_PP-OCRv3_det_infer.onnx", 2_432_880),
    ModelSpec("ppocr_cls", "PP-OCR 方向分类", "ocr/ch_ppocr_mobile_v2.0_cls_infer.onnx", 585_532),
    ModelSpec("ppocr_rec", "PP-OCR 文字识别", "ocr/ch_PP-OCRv3_rec_infer.onnx", 10_690_752),
    ModelSpec("ppocr_keys", "PP-OCR 字符字典", "ocr/ppocr_keys_v1.txt", 32_873),
)


@dataclass(frozen=True)
class RecognitionItem:
    kind: str
    text: str
    left: int
    top: int
    right: int
    bottom: int


@dataclass
class RecognitionSnapshot:
    items: list[RecognitionItem] = field(default_factory=list)
    updated_at: float = 0.0
    error: str = ""

    def to_dict(self) -> dict[str, Any]:
        return {
            "items": [asdict(item) for item in self.items],
            "updated_at": self.updated_at,
            "error": self.error,
        }


class CameraFrameRecognizer:
    """Offline OCR and all-format barcode recognition."""

    def __init__(self) -> None:
        self._last_ocr_at = 0.0
        self._ocr_step = 0
        self._yolo_session = None
        self._yolo_profile_key = ""
        self._yolo_error = ""
        self._depth_session = None
        self._depth_error = ""
        self._ocr_det_session = None
        self._ocr_cls_session = None
        self._ocr_rec_session = None
        self._ocr_chars: list[str] = [""]
        self._ocr_error = ""
        self._settings = {
            "ocr_enabled": True,
            "codes_enabled": True,
            "objects_enabled": True,
            "distance_enabled": True,
            "model_profile": "coco80",
            "recognition_type": "detect_distance",
            "object_classes": list(_COCO_LABELS),
            "confidence_threshold": 0.55,
            "recognition_interval_s": 2.0,
            "ocr_confidence": 65.0,
        }
        self._settings_lock = threading.Lock()
        self._load_settings()
        self._model_file_lock = threading.Lock()
        self._model_download_lock = threading.Lock()
        self._model_download_thread: threading.Thread | None = None
        self._pending_model_keys: set[str] = set()
        self._model_download_error = ""
        self._download_progress = {
            "active": False,
            "current": "",
            "completed": 0,
            "total": 0,
            "received_bytes": 0,
            "total_bytes": 0,
            "percent": 0,
        }

    def config(self) -> dict:
        with self._settings_lock:
            return dict(self._settings)

    def configure(self, values: dict) -> dict:
        with self._settings_lock:
            for key in ("ocr_enabled", "codes_enabled", "objects_enabled", "distance_enabled"):
                if key in values:
                    self._settings[key] = bool(values[key])
            if "model_profile" in values:
                profile_key = str(values["model_profile"])
                if profile_key in DETECTION_PROFILES:
                    self._settings["model_profile"] = profile_key
                    if "object_classes" not in values:
                        self._settings["object_classes"] = list(
                            DETECTION_PROFILES[profile_key].names
                        )
            if "object_classes" in values and isinstance(values["object_classes"], list):
                valid = set(self._profile_names(self._settings["model_profile"]))
                self._settings["object_classes"] = [
                    str(value) for value in values["object_classes"]
                    if str(value) in valid
                ]
            if "recognition_type" in values:
                recognition_type = str(values["recognition_type"])
                if recognition_type in RECOGNITION_TYPES:
                    self._settings["recognition_type"] = recognition_type
                    self._settings["distance_enabled"] = recognition_type == "detect_distance"
            elif "distance_enabled" in values:
                self._settings["recognition_type"] = (
                    "detect_distance" if self._settings["distance_enabled"] else "detect"
                )
            if "confidence_threshold" in values:
                self._settings["confidence_threshold"] = _clamp_float(
                    values["confidence_threshold"], 0.2, 0.95, 0.55
                )
            if "recognition_interval_s" in values:
                self._settings["recognition_interval_s"] = _clamp_float(
                    values["recognition_interval_s"], 0.5, 10.0, 2.0
                )
            if "ocr_confidence" in values:
                self._settings["ocr_confidence"] = _clamp_float(
                    values["ocr_confidence"], 30.0, 95.0, 65.0
                )
            SETTINGS_PATH.parent.mkdir(parents=True, exist_ok=True)
            temp = SETTINGS_PATH.with_suffix(".tmp")
            temp.write_text(
                json.dumps(self._settings, ensure_ascii=False, indent=2),
                encoding="utf-8",
            )
            os.replace(temp, SETTINGS_PATH)
        self.start_model_install(self.required_model_keys())
        return self.config()

    def recognition_interval_s(self) -> float:
        return float(self.config()["recognition_interval_s"])

    def available_classes(self) -> list[dict]:
        profile = DETECTION_PROFILES[self.config()["model_profile"]]
        return [
            {"key": key, "label": label}
            for key, label in zip(profile.names, profile.names_zh)
        ]

    def available_profiles(self) -> list[dict]:
        return [
            {
                "key": profile.key,
                "label": profile.label,
                "classes": [
                    {"key": key, "label": label}
                    for key, label in zip(profile.names, profile.names_zh)
                ],
            }
            for profile in DETECTION_PROFILES.values()
        ]

    @staticmethod
    def available_recognition_types() -> list[dict]:
        return [
            {"key": key, "label": label}
            for key, label in RECOGNITION_TYPES.items()
        ]

    @staticmethod
    def _profile_names(profile_key: str) -> tuple[str, ...]:
        return DETECTION_PROFILES.get(
            profile_key,
            DETECTION_PROFILES["coco80"],
        ).names

    def _load_settings(self) -> None:
        try:
            data = json.loads(SETTINGS_PATH.read_text(encoding="utf-8"))
        except (OSError, ValueError, TypeError):
            return
        if not isinstance(data, dict):
            return
        for key in ("ocr_enabled", "codes_enabled", "objects_enabled", "distance_enabled"):
            if key in data:
                self._settings[key] = bool(data[key])
        profile = str(data.get("model_profile", "coco80"))
        if profile in DETECTION_PROFILES:
            self._settings["model_profile"] = profile
        recognition_type = str(data.get("recognition_type", ""))
        if recognition_type in RECOGNITION_TYPES:
            self._settings["recognition_type"] = recognition_type
        else:
            self._settings["recognition_type"] = (
                "detect_distance" if self._settings["distance_enabled"] else "detect"
            )
        self._settings["distance_enabled"] = (
            self._settings["recognition_type"] == "detect_distance"
        )
        if isinstance(data.get("object_classes"), list):
            valid = set(self._profile_names(self._settings["model_profile"]))
            self._settings["object_classes"] = [
                str(value) for value in data["object_classes"] if str(value) in valid
            ]
        self._settings["confidence_threshold"] = _clamp_float(
            data.get("confidence_threshold", 0.55), 0.2, 0.95, 0.55
        )
        self._settings["recognition_interval_s"] = _clamp_float(
            data.get("recognition_interval_s", 2.0), 0.5, 10.0, 2.0
        )
        self._settings["ocr_confidence"] = _clamp_float(
            data.get("ocr_confidence", 65.0), 30.0, 95.0, 65.0
        )

    def model_status(self) -> dict:
        models = []
        for spec in MODELS:
            path = MODEL_ROOT / spec.relative_path
            size = path.stat().st_size if path.is_file() else 0
            models.append({
                "key": spec.key,
                "label": spec.label,
                "file": spec.relative_path,
                "present": size == spec.expected_bytes,
                "size": size,
                "expected_bytes": spec.expected_bytes,
                "url": MODEL_BASE_URL + spec.relative_path,
            })
        return {
            "models": models,
            "downloading": bool(
                self._model_download_thread
                and self._model_download_thread.is_alive()
            ),
            "error": self._model_download_error,
            "download_progress": self.model_download_state(),
            "runtime_error": "; ".join(
                detail
                for detail in (self._yolo_error, self._depth_error)
                if detail
            ),
        }

    def model_download_state(self) -> dict:
        with self._model_download_lock:
            return dict(self._download_progress)

    def required_model_keys(self, settings: dict | None = None) -> list[str]:
        current = settings or self.config()
        profile = DETECTION_PROFILES[current["model_profile"]]
        keys = [profile.model_key]
        if current["distance_enabled"]:
            keys.append("yolo_depth")
        if current["ocr_enabled"]:
            keys.extend(("ppocr_det", "ppocr_cls", "ppocr_rec", "ppocr_keys"))
        return keys

    def start_model_install(self, keys: list[str] | None = None) -> bool:
        requested = list(MODELS) if keys is None else [
            spec for spec in MODELS if spec.key in set(keys)
        ]
        with self._model_download_lock:
            self._pending_model_keys.update(spec.key for spec in requested)
            if self._model_download_thread and self._model_download_thread.is_alive():
                return False
            self._reset_engine_errors()
            self._model_download_error = ""
            self._model_download_thread = threading.Thread(
                target=self._download_model_loop,
                name="camera-model-download",
                daemon=True,
            )
            self._model_download_thread.start()
            return True

    def _download_model_loop(self) -> None:
        errors: list[str] = []
        while True:
            with self._model_download_lock:
                if not self._pending_model_keys:
                    self._model_download_thread = None
                    break
                keys = set(self._pending_model_keys)
                self._pending_model_keys.clear()
            requested = [spec for spec in MODELS if spec.key in keys]
            missing = [
                spec for spec in requested
                if not _model_is_installed(spec)
            ]
            total_bytes = sum(spec.expected_bytes for spec in missing)
            received_before = 0
            with self._model_download_lock:
                self._download_progress = {
                    "active": bool(missing),
                    "current": missing[0].label if missing else "",
                    "completed": 0,
                    "total": len(missing),
                    "received_bytes": 0,
                    "total_bytes": total_bytes,
                    "percent": 0,
                }
            for index, spec in enumerate(missing):
                try:
                    def on_progress(received: int, expected: int, *, base=received_before) -> None:
                        percent = 0
                        if total_bytes > 0:
                            percent = int((base + received) * 100 / total_bytes)
                        with self._model_download_lock:
                            self._download_progress.update({
                                "current": spec.label,
                                "received_bytes": base + received,
                                "percent": min(99, max(0, percent)),
                            })

                    self._ensure_model_file(spec, on_progress=on_progress)
                    received_before += spec.expected_bytes
                    with self._model_download_lock:
                        self._download_progress.update({
                            "completed": index + 1,
                            "received_bytes": received_before,
                        })
                except Exception as exc:
                    errors.append(f"{spec.label}: {exc}")
            with self._model_download_lock:
                self._download_progress.update({
                    "active": False,
                    "current": "",
                    "percent": 100 if not errors and missing else self._download_progress["percent"],
                })
        self._model_download_error = "; ".join(errors)
        if not errors:
            self._reset_engine_errors()

    def _reset_engine_errors(self) -> None:
        """Allow engines to retry after a model or runtime dependency was installed."""
        self._yolo_error = ""
        self._depth_error = ""
        self._yolo_profile_key = ""
        self._ocr_error = ""
        self._ocr_det_session = None
        self._ocr_cls_session = None
        self._ocr_rec_session = None

    def _ensure_model_file(self, spec: ModelSpec, on_progress=None) -> Path:
        with self._model_file_lock:
            target = MODEL_ROOT / spec.relative_path
            if target.is_file() and target.stat().st_size == spec.expected_bytes:
                if on_progress is not None:
                    on_progress(spec.expected_bytes, spec.expected_bytes)
                return target
            target.parent.mkdir(parents=True, exist_ok=True)
            temp = target.with_suffix(target.suffix + ".part")
            try:
                request = urllib.request.Request(
                    MODEL_BASE_URL + spec.relative_path,
                    headers={"User-Agent": "SubeiGrinder/1.0"},
                )
                received = 0
                with urllib.request.urlopen(request, timeout=30) as response, temp.open(
                    "wb"
                ) as output:
                    while True:
                        chunk = response.read(64 * 1024)
                        if not chunk:
                            break
                        received += len(chunk)
                        if received > spec.expected_bytes:
                            raise RuntimeError("下载文件超过登记大小")
                        output.write(chunk)
                        if on_progress is not None:
                            on_progress(received, spec.expected_bytes)
                if received != spec.expected_bytes:
                    raise RuntimeError(
                        f"下载文件大小校验失败（收到 {received}，应为 {spec.expected_bytes}）"
                    )
            except Exception:
                temp.unlink(missing_ok=True)
                raise
            os.replace(temp, target)
            return target

    def recognize(self, frame) -> RecognitionSnapshot:
        started = time.monotonic()
        items: list[RecognitionItem] = []
        errors: list[str] = []
        current = self.config()
        if current["codes_enabled"]:
            try:
                items.extend(self._decode_codes(frame))
            except Exception as exc:
                errors.append(f"条码识别失败: {exc}")

        # PP-OCR costs substantially more than barcode decoding. Share the
        # second-scheduled work between both result readers.
        if current["ocr_enabled"]:
            try:
                self._ocr_step += 1
                if self._ocr_step % 2 == 1 or time.monotonic() - self._last_ocr_at > 4:
                    items.extend(
                        self._recognize_text(
                            frame,
                            min_confidence=float(current["ocr_confidence"]) / 100.0,
                        )
                    )
                    self._last_ocr_at = time.monotonic()
            except Exception as exc:
                errors.append(f"OCR识别失败: {exc}")
            if self._ocr_error:
                errors.append(f"OCR不可用: {self._ocr_error}")

        if current["objects_enabled"]:
            try:
                items.extend(
                    self._detect_objects(
                        frame,
                        with_distance=current["distance_enabled"],
                    )
                )
            except Exception as exc:
                errors.append(f"目标检测失败: {exc}")
            if self._yolo_error:
                errors.append(f"目标检测不可用: {self._yolo_error}")
            if current["distance_enabled"] and self._depth_error:
                errors.append(f"深度测距不可用: {self._depth_error}")

        code_items = [item for item in items if item.kind in ("qr", "barcode")]
        object_items = [item for item in items if item.kind == "object"]
        ocr_items = [item for item in items if item.kind == "ocr"]
        if code_items:
            ocr_items = [item for item in ocr_items if not _inside_any(item, code_items)]

        return RecognitionSnapshot(
            items=deduplicate(code_items + object_items + ocr_items),
            updated_at=time.time(),
            error="; ".join(errors),
        )

    def _decode_codes(self, frame) -> list[RecognitionItem]:
        """Decode all ZBar formats, retrying low-contrast frames with CLAHE."""
        import cv2

        errors: list[str] = []
        result = self._decode_codes_once(frame, errors)
        if result:
            return result

        # Printed labels on a grinder can be underexposed or glare-heavy. Mirror
        # Fire's QR path: enhance local contrast before giving up. Only enlarged
        # frames are used when they provide useful additional pixels.
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        enhanced = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)).apply(gray)
        candidates: list[tuple[object, float]] = [(enhanced, 1.0)]
        if enhanced.shape[1] < 960:
            scale = min(2.0, 960.0 / max(1, enhanced.shape[1]))
            candidate = cv2.resize(
                enhanced,
                None,
                fx=scale,
                fy=scale,
                interpolation=cv2.INTER_CUBIC,
            )
            candidates.append((candidate, scale))
        for candidate, scale in candidates:
            local_errors: list[str] = []
            result = self._decode_codes_once(candidate, local_errors)
            errors.extend(local_errors)
            if result:
                return [_scale_item(item, 1.0 / scale) for item in result]

        # OpenCV provides an independent QR fallback when ZBar cannot decode the
        # locator pattern but OpenCV still finds the finder squares.
        opencv_result = self._decode_qr_with_opencv(frame)
        if opencv_result:
            return opencv_result
        if errors:
            raise RuntimeError(errors[-1])
        return []

    @staticmethod
    def _decode_codes_once(frame, errors: list[str]) -> list[RecognitionItem]:
        try:
            from pyzbar.pyzbar import decode

            codes = decode(frame)
        except Exception as exc:
            message = f"{type(exc).__name__}: {exc}"
            if message not in errors:
                errors.append(message)
            return []

        result: list[RecognitionItem] = []
        for code in codes:
            text = (code.data or b"").decode("utf-8", errors="replace").strip()
            rect = code.rect
            if not text:
                continue
            kind = "qr" if str(code.type).upper() == "QRCODE" else "barcode"
            result.append(
                RecognitionItem(
                    kind=kind,
                    text=text,
                    left=int(rect.left),
                    top=int(rect.top),
                    right=int(rect.left + rect.width),
                    bottom=int(rect.top + rect.height),
                )
            )
        return result

    @staticmethod
    def _decode_qr_with_opencv(frame) -> list[RecognitionItem]:
        import cv2

        detector = cv2.QRCodeDetector()
        found: list[tuple[str, object]] = []
        try:
            ok, values, points, _ = detector.detectAndDecodeMulti(frame)
            if ok and values is not None and points is not None:
                found.extend(zip(values, points))
        except (AttributeError, cv2.error):
            pass
        if not found:
            try:
                value, points, _ = detector.detectAndDecode(frame)
                if value and points is not None:
                    found.append((value, points.reshape(1, 4, 2)))
            except cv2.error:
                pass

        result: list[RecognitionItem] = []
        for value, points in found:
            text = str(value or "").strip()
            if not text:
                continue
            import numpy as np

            flat = np.asarray(points, dtype=np.float32).reshape(-1, 2)
            if flat.shape[0] < 4:
                continue
            left = max(0, int(flat[:, 0].min()))
            top = max(0, int(flat[:, 1].min()))
            right = max(left + 1, int(flat[:, 0].max()))
            bottom = max(top + 1, int(flat[:, 1].max()))
            result.append(
                RecognitionItem(
                    kind="qr",
                    text=text,
                    left=left,
                    top=top,
                    right=right,
                    bottom=bottom,
                )
            )
        return result

    def _recognize_text(
        self,
        frame,
        min_confidence: float,
    ) -> list[RecognitionItem]:
        import cv2
        import numpy as np
        if not self._ensure_ocr():
            return []

        height, width = frame.shape[:2]
        scale = min(1.0, 960.0 / max(1, max(width, height)))
        if scale == 1.0 and min(width, height) < 736:
            scale = 736.0 / max(1, min(width, height))
        target_w = max(32, int(round(width * scale / 32.0)) * 32)
        target_h = max(32, int(round(height * scale / 32.0)) * 32)
        resized = cv2.resize(frame, (target_w, target_h))
        rgb = cv2.cvtColor(resized, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
        rgb = (rgb - np.array([0.485, 0.456, 0.406], dtype=np.float32)) / np.array(
            [0.229, 0.224, 0.225],
            dtype=np.float32,
        )
        blob = np.ascontiguousarray(rgb.transpose(2, 0, 1)[None, ...])
        det_input = self._ocr_det_session.get_inputs()[0]
        det_output = self._ocr_det_session.run(
            None,
            {det_input.name: blob},
        )[0]
        probability = np.squeeze(det_output)
        if probability.shape != (target_h, target_w):
            raise RuntimeError(f"PP-OCR 检测输出尺寸异常: {probability.shape}")

        mask = (probability > 0.30).astype(np.uint8)
        mask = cv2.dilate(mask, np.ones((3, 3), dtype=np.uint8), iterations=1)
        contours, _ = cv2.findContours(
            mask,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE,
        )
        items: list[RecognitionItem] = []
        for contour in contours:
            rect = cv2.minAreaRect(contour)
            rect_w, rect_h = rect[1]
            if min(rect_w, rect_h) < 3 or rect_w * rect_h < 16:
                continue
            contour_mask = np.zeros_like(mask)
            cv2.drawContours(contour_mask, [contour], -1, 1, thickness=-1)
            if cv2.mean(probability, mask=contour_mask)[0] < 0.50:
                continue
            expanded = (
                rect[0],
                (rect_w + 4, rect_h + 4),
                rect[2],
            )
            quad = cv2.boxPoints(expanded)
            quad[:, 0] *= width / target_w
            quad[:, 1] *= height / target_h
            ordered = _order_points(quad)
            crop = _warp_quad(frame, ordered)
            if crop is None:
                continue
            if crop.shape[0] >= crop.shape[1] * 1.5:
                crop = cv2.rotate(crop, cv2.ROTATE_90_COUNTERCLOCKWISE)
            if self._ocr_rotate_180(crop):
                crop = cv2.rotate(crop, cv2.ROTATE_180)
            text, score = self._ocr_read_line(crop)
            if not text or score < min_confidence:
                continue
            items.append(
                RecognitionItem(
                    kind="ocr",
                    text=text,
                    left=max(0, int(ordered[:, 0].min())),
                    top=max(0, int(ordered[:, 1].min())),
                    right=min(width, int(ordered[:, 0].max())),
                    bottom=min(height, int(ordered[:, 1].max())),
                )
            )
        return sorted(items, key=lambda item: (item.top, item.left))

    def _ensure_ocr(self) -> bool:
        if (
            self._ocr_det_session is not None
            and self._ocr_cls_session is not None
            and self._ocr_rec_session is not None
        ):
            return True
        if self._ocr_error:
            return False
        try:
            import onnxruntime as ort

            provider = ["CPUExecutionProvider"]
            self._ocr_det_session = ort.InferenceSession(
                str(self._installed_model_file(_model("ppocr_det"))),
                providers=provider,
            )
            self._ocr_cls_session = ort.InferenceSession(
                str(self._installed_model_file(_model("ppocr_cls"))),
                providers=provider,
            )
            self._ocr_rec_session = ort.InferenceSession(
                str(self._installed_model_file(_model("ppocr_rec"))),
                providers=provider,
            )
            keys_path = self._installed_model_file(_model("ppocr_keys"))
            chars = [
                line.rstrip("\r")
                for line in keys_path.read_text(encoding="utf-8").splitlines()
                if line.rstrip("\r")
            ]
            self._ocr_chars = [""] + chars + [" "]
            self._ocr_error = ""
            return True
        except Exception as exc:
            self._ocr_det_session = None
            self._ocr_cls_session = None
            self._ocr_rec_session = None
            self._ocr_error = f"{type(exc).__name__}: {exc}"
            return False

    def _ocr_rotate_180(self, image) -> bool:
        import cv2
        import numpy as np

        if image is None or image.size == 0 or self._ocr_cls_session is None:
            return False
        height, width = image.shape[:2]
        if height <= 0 or width <= 0:
            return False
        resized_w = min(192, max(4, int(round(48.0 * width / height))))
        resized = cv2.resize(image, (resized_w, 48))
        rgb = cv2.cvtColor(resized, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
        rgb = (rgb - 0.5) / 0.5
        blob = np.zeros((1, 3, 48, 192), dtype=np.float32)
        blob[0, :, :, :resized_w] = rgb.transpose(2, 0, 1)
        input_meta = self._ocr_cls_session.get_inputs()[0]
        output = self._ocr_cls_session.run(None, {input_meta.name: blob})[0]
        scores = np.asarray(output).reshape(-1)
        return scores.size >= 2 and scores[1] > 0.9 and scores[1] > scores[0]

    def _ocr_read_line(self, image) -> tuple[str, float]:
        import cv2
        import numpy as np

        if image is None or image.size == 0 or self._ocr_rec_session is None:
            return "", 0.0
        height, width = image.shape[:2]
        if height <= 0 or width <= 0:
            return "", 0.0
        target_w = min(512, max(16, int(round(48.0 * width / height))))
        resized = cv2.resize(image, (target_w, 48))
        rgb = cv2.cvtColor(resized, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
        rgb = (rgb - 0.5) / 0.5
        blob = np.ascontiguousarray(rgb.transpose(2, 0, 1)[None, ...])
        input_meta = self._ocr_rec_session.get_inputs()[0]
        output = self._ocr_rec_session.run(None, {input_meta.name: blob})[0]
        return self._ctc_decode(output, self._ocr_chars)

    @staticmethod
    def _ctc_decode(output, chars: list[str]) -> tuple[str, float]:
        import numpy as np

        logits = np.asarray(output)
        if logits.ndim == 3:
            logits = logits[0]
        if logits.ndim != 2 or not chars:
            return "", 0.0
        indexes = logits.argmax(axis=1)
        scores = logits.max(axis=1)
        text: list[str] = []
        confidence: list[float] = []
        previous = -1
        for index, score in zip(indexes.tolist(), scores.tolist()):
            if index == 0:
                previous = 0
                continue
            if index == previous:
                continue
            if 0 <= index < len(chars):
                text.append(chars[index])
                confidence.append(float(score))
            previous = index
        if not text:
            return "", 0.0
        return (
            "".join(text).strip(),
            sum(confidence) / max(1, len(confidence)),
        )

    def _ensure_yolo(self, profile_key: str):
        if (
            self._yolo_session is not None
            and self._yolo_profile_key == profile_key
        ):
            return self._yolo_session
        if self._yolo_error and self._yolo_profile_key == profile_key:
            return None
        try:
            import onnxruntime as ort

            profile = DETECTION_PROFILES[profile_key]
            model_path = self._installed_model_file(_model(profile.model_key))
            self._yolo_session = ort.InferenceSession(
                str(model_path),
                providers=["CPUExecutionProvider"],
            )
            self._yolo_profile_key = profile_key
            self._yolo_error = ""
            return self._yolo_session
        except Exception as exc:
            self._yolo_session = None
            self._yolo_profile_key = profile_key
            self._yolo_error = f"{type(exc).__name__}: {exc}"
            return None

    def _ensure_depth(self):
        if self._depth_session is not None:
            return self._depth_session
        if self._depth_error:
            return None
        try:
            import onnxruntime as ort

            model_path = self._installed_model_file(_model("yolo_depth"))
            self._depth_session = ort.InferenceSession(
                str(model_path),
                providers=["CPUExecutionProvider"],
            )
            self._depth_error = ""
            return self._depth_session
        except Exception as exc:
            self._depth_error = f"{type(exc).__name__}: {exc}"
            return None

    @staticmethod
    def _installed_model_file(spec: ModelSpec) -> Path:
        """Return an installed model without starting network I/O in the frame loop."""
        if _model_is_installed(spec):
            return MODEL_ROOT / spec.relative_path
        raise RuntimeError(f"{spec.label}未下载，请先在模型设置中安装")

    def _detect_objects(self, frame, with_distance: bool) -> list[RecognitionItem]:
        import cv2
        import numpy as np

        current = self.config()
        profile = DETECTION_PROFILES[current["model_profile"]]
        session = self._ensure_yolo(profile.key)
        if session is None:
            return []
        input_meta = session.get_inputs()[0]
        height, width = frame.shape[:2]
        size = int(input_meta.shape[2]) if len(input_meta.shape) == 4 else 640
        scale = min(size / width, size / height)
        resized_w = max(1, int(round(width * scale)))
        resized_h = max(1, int(round(height * scale)))
        pad_x = (size - resized_w) // 2
        pad_y = (size - resized_h) // 2
        canvas = np.full((size, size, 3), 114, dtype=np.uint8)
        canvas[pad_y:pad_y + resized_h, pad_x:pad_x + resized_w] = cv2.resize(
            frame,
            (resized_w, resized_h),
            interpolation=cv2.INTER_LINEAR,
        )
        rgb = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB)
        blob = rgb.transpose(2, 0, 1).astype(np.float32) / 255.0
        blob = np.ascontiguousarray(blob[None, ...])
        output = session.run(None, {input_meta.name: blob})[0]
        if output.ndim != 3 or output.shape[-1] < 6:
            raise RuntimeError(f"unsupported YOLO output shape {output.shape}")

        depth_session = self._ensure_depth() if with_distance else None
        depth = None
        if depth_session is not None:
            depth_meta = depth_session.get_inputs()[0]
            depth_output = depth_session.run(None, {depth_meta.name: blob})[0]
            depth = np.squeeze(depth_output)
            if depth.shape != (size, size):
                self._depth_error = f"深度输出尺寸异常: {depth.shape}"
                depth = None

        result: list[RecognitionItem] = []
        confidence_threshold = float(current["confidence_threshold"])
        selected_classes = set(current["object_classes"])
        labels = {
            key: label
            for key, label in zip(profile.names, profile.names_zh)
        }
        for row in output[0]:
            confidence = float(row[4])
            if confidence < confidence_threshold:
                continue
            class_id = int(row[5])
            left = max(0, min(width - 1, int((float(row[0]) - pad_x) / scale)))
            top = max(0, min(height - 1, int((float(row[1]) - pad_y) / scale)))
            right = max(left + 1, min(width, int((float(row[2]) - pad_x) / scale)))
            bottom = max(top + 1, min(height, int((float(row[3]) - pad_y) / scale)))
            label_en = (
                profile.names[class_id]
                if 0 <= class_id < len(profile.names)
                else f"class{class_id}"
            )
            label = labels.get(label_en, label_en)
            if label_en not in selected_classes and label not in selected_classes:
                continue
            distance_m = _sample_depth(
                depth,
                left,
                top,
                right,
                bottom,
                scale,
                pad_x,
                pad_y,
                size,
            ) if depth is not None else None
            suffix = f" {distance_m:.1f}m" if distance_m is not None else ""
            result.append(
                RecognitionItem(
                    kind="object",
                    text=f"{label} {confidence:.2f}{suffix}",
                    left=left,
                    top=top,
                    right=right,
                    bottom=bottom,
                )
            )
        return result


def deduplicate(items: list[RecognitionItem]) -> list[RecognitionItem]:
    result: list[RecognitionItem] = []
    seen: set[tuple[str, str, int, int]] = set()
    for item in items:
        key = (item.kind, item.text, item.left // 8, item.top // 8)
        if key not in seen:
            seen.add(key)
            result.append(item)
    return result[:80]


def _order_points(points):
    import numpy as np

    source = np.asarray(points, dtype=np.float32).reshape(4, 2)
    ordered = np.zeros((4, 2), dtype=np.float32)
    total = source.sum(axis=1)
    diff = np.diff(source, axis=1).reshape(-1)
    ordered[0] = source[total.argmin()]
    ordered[2] = source[total.argmax()]
    ordered[1] = source[diff.argmin()]
    ordered[3] = source[diff.argmax()]
    return ordered


def _warp_quad(image, points):
    import cv2
    import numpy as np

    tl, tr, br, bl = points
    width = int(max(
        np.linalg.norm(br - bl),
        np.linalg.norm(tr - tl),
    ))
    height = int(max(
        np.linalg.norm(tr - br),
        np.linalg.norm(tl - bl),
    ))
    if width < 4 or height < 4:
        return None
    destination = np.array(
        [[0, 0], [width - 1, 0], [width - 1, height - 1], [0, height - 1]],
        dtype=np.float32,
    )
    matrix = cv2.getPerspectiveTransform(points.astype(np.float32), destination)
    return cv2.warpPerspective(image, matrix, (width, height))


def _model_is_installed(spec: ModelSpec) -> bool:
    target = MODEL_ROOT / spec.relative_path
    return target.is_file() and target.stat().st_size == spec.expected_bytes


def _model(key: str) -> ModelSpec:
    return next(spec for spec in MODELS if spec.key == key)


def _clamp_float(value, low: float, high: float, default: float) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return default
    return min(high, max(low, number))


def _scale_item(item: RecognitionItem, scale: float) -> RecognitionItem:
    return RecognitionItem(
        kind=item.kind,
        text=item.text,
        left=max(0, int(round(item.left * scale))),
        top=max(0, int(round(item.top * scale))),
        right=max(1, int(round(item.right * scale))),
        bottom=max(1, int(round(item.bottom * scale))),
    )


def _inside_any(item: RecognitionItem, containers: list[RecognitionItem]) -> bool:
    cx = (item.left + item.right) / 2
    cy = (item.top + item.bottom) / 2
    return any(
        box.left <= cx <= box.right and box.top <= cy <= box.bottom
        for box in containers
    )


def _sample_depth(
    depth,
    left: int,
    top: int,
    right: int,
    bottom: int,
    scale: float,
    pad_x: int,
    pad_y: int,
    size: int,
) -> float | None:
    import numpy as np

    x0 = max(0, min(size - 1, int(left * scale + pad_x)))
    y0 = max(0, min(size - 1, int(top * scale + pad_y)))
    x1 = max(x0 + 1, min(size, int(right * scale + pad_x)))
    y1 = max(y0 + 1, min(size, int(bottom * scale + pad_y)))
    sx0 = int(x0 + (x1 - x0) * 0.30)
    sx1 = max(sx0 + 1, int(x1 - (x1 - x0) * 0.30))
    sy0 = int(y0 + (y1 - y0) * 0.55)
    sy1 = max(sy0 + 1, y1)
    values = np.asarray(depth[sy0:sy1, sx0:sx1], dtype=np.float32).reshape(-1)
    values = values[np.isfinite(values) & (values > 1e-3)]
    if values.size < 4:
        return None
    q1, median, q3 = np.percentile(values, [25, 50, 75])
    iqr = float(q3 - q1)
    if iqr > 0:
        filtered = values[(values >= q1 - 1.5 * iqr) & (values <= q3 + 1.5 * iqr)]
        if filtered.size >= 4:
            median = np.median(filtered)
    value = float(median)
    return value if value > 0 and value < 200 else None


_COCO_LABELS = (
    "person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck",
    "boat", "traffic light", "fire hydrant", "stop sign", "parking meter", "bench",
    "bird", "cat", "dog", "horse", "sheep", "cow", "elephant", "bear", "zebra",
    "giraffe", "backpack", "umbrella", "handbag", "tie", "suitcase", "frisbee",
    "skis", "snowboard", "sports ball", "kite", "baseball bat", "baseball glove",
    "skateboard", "surfboard", "tennis racket", "bottle", "wine glass", "cup",
    "fork", "knife", "spoon", "bowl", "banana", "apple", "sandwich", "orange",
    "broccoli", "carrot", "hot dog", "pizza", "donut", "cake", "chair", "couch",
    "potted plant", "bed", "dining table", "toilet", "tv", "laptop", "mouse",
    "remote", "keyboard", "cell phone", "microwave", "oven", "toaster", "sink",
    "refrigerator", "book", "clock", "vase", "scissors", "teddy bear",
    "hair drier", "toothbrush",
)

_COCO_LABELS_ZH = {
    "person": "人",
    "bicycle": "自行车",
    "car": "汽车",
    "motorcycle": "摩托车",
    "bus": "公交车",
    "truck": "卡车",
    "airplane": "飞机",
    "train": "火车",
    "boat": "船",
    "traffic light": "红绿灯",
    "fire hydrant": "消防栓",
    "stop sign": "停车标志",
    "parking meter": "停车计时器",
    "bench": "长椅",
    "bird": "鸟",
    "cat": "猫",
    "dog": "狗",
    "horse": "马",
    "sheep": "羊",
    "cow": "牛",
    "elephant": "大象",
    "bear": "熊",
    "zebra": "斑马",
    "giraffe": "长颈鹿",
    "backpack": "背包",
    "umbrella": "雨伞",
    "handbag": "手提包",
    "tie": "领带",
    "suitcase": "行李箱",
    "frisbee": "飞盘",
    "skis": "滑雪板",
    "snowboard": "单板滑雪",
    "sports ball": "球",
    "kite": "风筝",
    "baseball bat": "棒球棒",
    "baseball glove": "棒球手套",
    "skateboard": "滑板",
    "surfboard": "冲浪板",
    "tennis racket": "网球拍",
    "chair": "椅子",
    "couch": "沙发",
    "bed": "床",
    "dining table": "桌子",
    "potted plant": "盆栽",
    "bottle": "瓶子",
    "wine glass": "酒杯",
    "cup": "杯子",
    "fork": "叉子",
    "knife": "刀",
    "spoon": "勺子",
    "bowl": "碗",
    "banana": "香蕉",
    "apple": "苹果",
    "sandwich": "三明治",
    "orange": "橙子",
    "broccoli": "西兰花",
    "carrot": "胡萝卜",
    "hot dog": "热狗",
    "pizza": "披萨",
    "donut": "甜甜圈",
    "cake": "蛋糕",
    "book": "书",
    "laptop": "笔记本电脑",
    "cell phone": "手机",
    "keyboard": "键盘",
    "mouse": "鼠标",
    "remote": "遥控器",
    "tv": "显示器",
    "toilet": "马桶",
    "microwave": "微波炉",
    "oven": "烤箱",
    "toaster": "烤面包机",
    "sink": "水槽",
    "refrigerator": "冰箱",
    "clock": "时钟",
    "vase": "花瓶",
    "scissors": "剪刀",
    "teddy bear": "泰迪熊",
    "hair drier": "吹风机",
    "toothbrush": "牙刷",
}


_COCO_PROFILE = DetectionProfile(
    key="coco80",
    label="YOLO26n COCO-80（通用）",
    model_key="yolo_detect",
    names=tuple(_COCO_LABELS),
    names_zh=tuple(_COCO_LABELS_ZH.get(name, name) for name in _COCO_LABELS),
)

_BLUEBERRY_PROFILE = DetectionProfile(
    key="blueberry_v1",
    label="YOLOv7-tiny 蓝莓成熟度（3 类）",
    model_key="yolo_blueberry",
    names=("Unripe", "Pint", "Ripe"),
    names_zh=("未成熟蓝莓", "半成熟蓝莓", "成熟蓝莓"),
)

DETECTION_PROFILES = {
    profile.key: profile
    for profile in (_COCO_PROFILE, _BLUEBERRY_PROFILE)
}

RECOGNITION_TYPES = {
    "detect": "仅目标检测",
    "detect_distance": "目标检测 + 深度测距",
}
