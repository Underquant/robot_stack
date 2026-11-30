"""
摄像头取流 + 视觉识别组合工具 — 取帧、QR/OCR 识别、可选 YOLO 目标检测

把「取流」和「识别」收在一个类里，业务侧只需给出视频源并消费结果：
    - 取流：摄像头索引 / /dev/videoX / RTSP / 本地视频文件（统一走 cv2.VideoCapture）
    - 相机控制：曝光/增益/白平衡锁定、帧率与编码、掉线重连（户外识别必备）
    - 识别：VisionRecognizer（QR 码、条形码、OCR），可选叠加 YoloClient 目标检测

用法::

    from sbkit.commonAi import CameraVision

    with CameraVision(0) as cam:          # 本机摄像头
        result = cam.capture_once()
        # result = {"frame_index": 1, "timestamp": ..., "qr_codes": [...], "texts": [...]}

    cam = CameraVision("rtsp://192.168.1.64/stream")   # 网络摄像头
    cam = CameraVision("sample.mp4", yolo_client=create_yolo_client(model_path="yolo11n.pt"))
    cam.run(on_result=print, interval=0.5, max_frames=100)   # 循环识别并回调

依赖：opencv（取流）与 numpy（帧数据）；easyocr / ultralytics 仅在实际启用对应识别时按需加载。
"""

from __future__ import annotations

import time
from typing import Any, Callable, Dict, List, Optional, Union

from ..common import log


class CameraVision:
    """摄像头取流与识别的组合入口（惰性初始化，首次使用时才加载 cv2 / 识别模型）"""

    def __init__(
        self,
        source: Union[int, str] = 0,
        *,
        width: Optional[int] = None,
        height: Optional[int] = None,
        codec: Optional[str] = None,
        fps: Optional[float] = None,
        recognizer: Any = None,
        yolo_client: Any = None,
        conf_threshold: float = 0.5,
        target_labels: Optional[List[str]] = None,
    ):
        """
        Args:
            source:         视频源。int = 摄像头索引；str = /dev/videoX、rtsp://、视频文件路径
            width:          期望画面宽度（仅对摄像头生效，驱动可忽略）
            height:         期望画面高度（仅对摄像头生效，驱动可忽略）
            codec:          期望编码（如 "MJPG"），高分辨率摄像头走 MJPG 才能跑满帧率
            fps:            期望帧率（仅对摄像头生效）
            recognizer:     VisionRecognizer 实例；留空 = 首次识别时自动创建
            yolo_client:    YoloClient 实例；留空 = 不做目标检测
            conf_threshold: YOLO 置信度阈值（0-1）
            target_labels:  YOLO 目标类别过滤（仅 detect 任务有效）
        """
        self.source = source
        self.width = width
        self.height = height
        self.codec = codec
        self.fps = fps
        self.conf_threshold = conf_threshold
        self.target_labels = target_labels
        self._recognizer = recognizer
        self._yolo = yolo_client
        self._cap = None
        self._frame_index = 0

    # ── 取流 ──────────────────────────────────────────────────────

    def open(self) -> bool:
        """打开视频源，成功返回 True"""
        import cv2

        if self._cap is not None and self._cap.isOpened():
            return True

        cap = cv2.VideoCapture(self.source)
        if self.width:
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(self.width))
        if self.height:
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(self.height))
        if self.codec:
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*self.codec))
        if self.fps:
            cap.set(cv2.CAP_PROP_FPS, float(self.fps))
        if not cap.isOpened():
            cap.release()
            log("ai", "ERROR", f"视频源打开失败: {self.source}")
            return False

        self._cap = cap
        log("ai", "START", f"视频源已打开: {self.source}")
        return True

    def is_open(self) -> bool:
        return self._cap is not None and self._cap.isOpened()

    def grab(self, retries: int = 0):
        """
        读取一帧（BGR ndarray），失败返回 None

        Args:
            retries: 读帧失败后的重连重试次数（RTSP / USB 相机掉线时用），0 = 不重试
        """
        if not self.is_open() and not self.open():
            return None

        ok, frame = self._cap.read()
        attempt = 0
        while (not ok or frame is None) and attempt < int(retries):
            attempt += 1
            log("ai", "WARN", f"读取画面失败，尝试重连 {attempt}/{retries}: {self.source}")
            if not self.reopen():
                break
            ok, frame = self._cap.read()
        if not ok or frame is None:
            log("ai", "WARN", f"读取画面失败: {self.source}")
            return None

        self._frame_index += 1
        return frame

    def close(self) -> None:
        """释放视频源"""
        if self._cap is not None:
            self._cap.release()
            self._cap = None
            log("ai", "STOP", f"视频源已释放: {self.source}")

    def reopen(self) -> bool:
        """释放并重新打开视频源（掉线/休眠恢复后调用）"""
        self.close()
        return self.open()

    # ── 相机属性（曝光 / 增益 / 白平衡）───────────────────────────

    def get_property(self, prop: Union[int, str]) -> Optional[float]:
        """读取相机属性；prop 可为 cv2 常量或其名字（如 "CAP_PROP_EXPOSURE"）"""
        if not self.is_open():
            return None

        prop_id = self._resolve_property(prop)
        if prop_id is None:
            return None
        return float(self._cap.get(prop_id))

    def set_property(self, prop: Union[int, str], value: float) -> Optional[float]:
        """
        设置相机属性，返回驱动回读的实际值（驱动常会钳到就近档位）

        Args:
            prop:  cv2 常量或其名字，如 "CAP_PROP_EXPOSURE" / "EXPOSURE"
            value: 期望值
        """
        if not self.is_open() and not self.open():
            return None

        prop_id = self._resolve_property(prop)
        if prop_id is None:
            log("ai", "WARN", f"未知的相机属性: {prop}")
            return None
        self._cap.set(prop_id, float(value))
        return self.get_property(prop_id)

    def set_auto_exposure(self, enabled: bool) -> Optional[bool]:
        """
        开关自动曝光。户外作业建议关闭并手动锁定曝光，否则识别结果会随光照漂移

        返回是否处于目标模式：True/False = 已切换（True = 自动、False = 手动），None = 驱动不支持。
        后端约定不同（V4L2 用 0.75/0.25，部分后端用 1/0），这里两种都试。
        """
        desired = 0.75 if enabled else 0.25
        actual = self.set_property("CAP_PROP_AUTO_EXPOSURE", desired)
        if actual is not None and abs(actual - desired) < 1e-3:
            return enabled
        fallback = 1.0 if enabled else 0.0
        actual = self.set_property("CAP_PROP_AUTO_EXPOSURE", fallback)
        if actual is not None and abs(actual - fallback) < 1e-3:
            return enabled
        return None if actual is None else not enabled

    def set_exposure(self, value: float, *, auto: bool = False) -> Optional[float]:
        """设置曝光值；默认同时关闭自动曝光（自动曝光开着时手动值不生效）"""
        self.set_auto_exposure(auto)
        return self.set_property("CAP_PROP_EXPOSURE", value)

    def set_gain(self, value: float) -> Optional[float]:
        """设置增益。光线够用时调低增益可显著减少噪点、稳定识别"""
        return self.set_property("CAP_PROP_GAIN", value)

    def set_auto_white_balance(self, enabled: bool) -> Optional[float]:
        """开关自动白平衡；颜色识别场景建议关闭并锁定"""
        return self.set_property("CAP_PROP_AUTO_WB", 1.0 if enabled else 0.0)

    def set_white_balance(self, temperature: float) -> Optional[float]:
        """设置白平衡色温（需先关闭自动白平衡）"""
        return self.set_property("CAP_PROP_WB_TEMPERATURE", temperature)

    def set_fps(self, fps: float) -> Optional[float]:
        """设置采集帧率"""
        return self.set_property("CAP_PROP_FPS", fps)

    def resolution(self) -> Optional[tuple]:
        """返回当前实际分辨率 (width, height)"""
        width = self.get_property("CAP_PROP_FRAME_WIDTH")
        height = self.get_property("CAP_PROP_FRAME_HEIGHT")
        if width is None or height is None:
            return None
        return (int(width), int(height))

    def _resolve_property(self, prop: Union[int, str]) -> Optional[int]:
        import cv2

        if isinstance(prop, int):
            return int(prop)
        name = str(prop)
        for candidate in (name, f"CAP_PROP_{name.upper()}"):
            value = getattr(cv2, candidate, None)
            if isinstance(value, int):
                return value
        return None

    # ── 识别 ──────────────────────────────────────────────────────

    def recognize(self, frame) -> Dict[str, Any]:
        """对单帧做识别，返回 {frame_index, timestamp, qr_codes, texts[, objects]}"""
        result: Dict[str, Any] = {
            "frame_index": self._frame_index,
            "timestamp": time.time(),
        }

        recognizer = self._get_recognizer()
        try:
            recognized = recognizer.recognize(frame)
            result["qr_codes"] = recognized.get("qr_codes", [])
            result["texts"] = recognized.get("texts", [])
        except Exception as exc:
            log("ai", "WARN", f"QR/OCR 识别失败: {exc}")
            result["qr_codes"] = []
            result["texts"] = []

        if self._yolo is not None:
            result["objects"] = self._detect_objects(frame)

        return result

    def capture_once(self) -> Optional[Dict[str, Any]]:
        """抓一帧并识别；读帧失败返回 None"""
        frame = self.grab()
        if frame is None:
            return None
        return self.recognize(frame)

    def run(
        self,
        on_result: Optional[Callable[[Dict[str, Any]], None]] = None,
        interval: float = 0.0,
        max_frames: int = 0,
    ) -> int:
        """
        循环抓帧识别，返回已处理帧数

        Args:
            on_result:  每帧识别结果回调；留空只做识别不消费
            interval:   两帧之间的最小间隔（秒），0 = 全速
            max_frames: 最多处理帧数，0 = 直到读帧失败
        """
        count = 0
        while max_frames <= 0 or count < max_frames:
            started = time.time()
            result = self.capture_once()
            if result is None:
                break

            count += 1
            if on_result is not None:
                on_result(result)

            if interval > 0:
                remaining = interval - (time.time() - started)
                if remaining > 0:
                    time.sleep(remaining)

        return count

    # ── 内部 ──────────────────────────────────────────────────────

    def _get_recognizer(self):
        if self._recognizer is None:
            from .vision_recognition import VisionRecognizer

            self._recognizer = VisionRecognizer()
        return self._recognizer

    def _detect_objects(self, frame) -> List[Dict[str, Any]]:
        import cv2

        ok, buf = cv2.imencode(".jpg", frame)
        if not ok:
            log("ai", "WARN", "画面编码 JPEG 失败，跳过目标检测")
            return []

        return self._yolo.detect_from_bytes(
            buf.tobytes(),
            conf_threshold=self.conf_threshold,
            target_labels=self.target_labels,
        )

    # ── 上下文管理 ────────────────────────────────────────────────

    def __enter__(self) -> "CameraVision":
        self.open()
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()
