"""
视觉识别工具 — QR 码 / 条形码检测 + OCR 文字识别

用法:
    recognizer = VisionRecognizer(gpu=False)  # CPU only
    recognizer = VisionRecognizer(gpu=True)   # 尝试 GPU
    recognizer = VisionRecognizer()           # 自动检测
    result = recognizer.recognize(image)
    # result = { "qr_codes": [...], "texts": [...] }
"""

from typing import Optional, List, Dict, Any


class VisionRecognizer:
    """统一入口：QR/条形码检测 + OCR（惰性初始化，首次调用才加载模型）"""

    def __init__(self, gpu: Optional[bool] = None):
        self._qr_detector = None
        self._ocr_reader = None
        self._ocr_init_failed = False  # 记住 OCR 初始化失败，避免反复重试
        self._gpu = gpu if gpu is not None else self._auto_detect_gpu()
        # 在 __init__ 中预先初始化 EasyOCR，避免首次调用时卡顿
        self._init_easyocr()

    # ── QR / 条形码 ──────────────────────────────────────────────

    def detect_qr_codes(self, image) -> List[Dict[str, Any]]:
        """检测 QR 码和条形码，返回 [{data, type, bbox_xyxy}, ...]"""
        import cv2
        import numpy as np

        results = []
        try:
            if self._qr_detector is None:
                self._qr_detector = cv2.QRCodeDetector()
            qr_data, qr_points, _ = self._qr_detector.detectAndDecode(image)
            if qr_data and qr_points is not None:
                pts = qr_points[0].astype(int).tolist()
                x1 = min(p[0] for p in pts)
                y1 = min(p[1] for p in pts)
                x2 = max(p[0] for p in pts)
                y2 = max(p[1] for p in pts)
                results.append({"data": qr_data, "type": "QR",
                                "bbox_xyxy": [x1, y1, x2, y2]})

            # 条形码（opencv-contrib 模块）
            try:
                bd = cv2.barcode_BarcodeDetector()
                ok, barcodes = bd.detectAndDecode(image)
                if ok and barcodes:
                    for bc in barcodes:
                        data = bc[0]
                        if data:
                            pts = bc[1].astype(int).tolist()
                            x1 = min(p[0] for p in pts)
                            y1 = min(p[1] for p in pts)
                            x2 = max(p[0] for p in pts)
                            y2 = max(p[1] for p in pts)
                            results.append({"data": data, "type": "条形码",
                                            "bbox_xyxy": [x1, y1, x2, y2]})
            except Exception:
                pass  # contrib not available
        except Exception as e:
            _log(f"QR 检测异常: {e}")
        return results

    # ── OCR 文字识别 ─────────────────────────────────────────────

    def _init_easyocr(self):
        """初始化 EasyOCR（在 __init__ 中调用）"""
        try:
            gpu_enabled = self._gpu
            _log(f"EasyOCR 初始化: GPU={'ON' if gpu_enabled else 'OFF'}")
            import easyocr
            self._ocr_reader = easyocr.Reader(
                ["ch_sim", "en"], gpu=gpu_enabled, verbose=False)
        except ImportError:
            _log("easyocr 未安装，跳过文字识别")
            self._ocr_init_failed = True
        except Exception as e:
            _log(f"EasyOCR 初始化异常: {e}")
            self._ocr_init_failed = True

    def _auto_detect_gpu(self) -> bool:
        """自动检测 GPU 是否可用（避免与 device_optimizer 耦合）"""
        try:
            import torch
            return torch.cuda.is_available()
        except ImportError:
            return False

    def detect_text(self, image) -> List[Dict[str, Any]]:
        """OCR 文本检测，返回 [{text, confidence, bbox_xyxy}, ...]"""
        if self._ocr_init_failed or self._ocr_reader is None:
            return []  # 已失败过或未初始化，不再重试

        results = []
        try:
            ocr_results = self._ocr_reader.readtext(image)
            for (bbox, text, conf) in ocr_results:
                xs = [int(p[0]) for p in bbox]
                ys = [int(p[1]) for p in bbox]
                results.append({
                    "text": text,
                    "confidence": round(conf, 2),
                    "bbox_xyxy": [min(xs), min(ys), max(xs), max(ys)],
                })
        except ImportError:
            _log("easyocr 未安装，跳过文字识别")
            self._ocr_init_failed = True
        except Exception as e:
            _log(f"OCR 检测异常（已停用）: {e}")
            self._ocr_init_failed = True
        return results

    # ── 一站式 ────────────────────────────────────────────────────

    def recognize(self, image) -> Dict[str, Any]:
        """一站式：同时检测 QR/条形码 和 文字"""
        return {
            "qr_codes": self.detect_qr_codes(image),
            "texts": self.detect_text(image),
        }


def _log(msg: str):
    """简单日志打印（避免依赖项目 log 模块，降低耦合）"""
    from datetime import datetime
    print(f"{datetime.now().strftime('%H:%M:%S.%f')[:-3]}  [vision] {msg}")
