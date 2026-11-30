import json
import sys
import types
from types import SimpleNamespace

import numpy as np
import pytest

from app.services import camera_recognition as recognition_module
from app.services.camera_recognition import (
    CameraFrameRecognizer,
    RecognitionItem,
    _scale_item,
)


def test_recognition_settings_are_clamped_and_persisted(tmp_path, monkeypatch):
    settings_file = tmp_path / "camera_recognition.json"
    monkeypatch.setattr(recognition_module, "SETTINGS_PATH", settings_file)
    recognizer = CameraFrameRecognizer()
    monkeypatch.setattr(recognizer, "start_model_install", lambda keys=None: True)

    result = recognizer.configure(
        {
            "confidence_threshold": 2.0,
            "recognition_interval_s": 0.1,
            "ocr_confidence": 10,
            "object_classes": ["person", "not-a-class"],
        }
    )

    assert result["confidence_threshold"] == 0.95
    assert result["recognition_interval_s"] == 0.5
    assert result["ocr_confidence"] == 30.0
    assert result["object_classes"] == ["person"]
    persisted = json.loads(settings_file.read_text(encoding="utf-8"))
    assert persisted["object_classes"] == ["person"]


def test_model_profile_and_recognition_type_have_two_backend_choices(
    tmp_path, monkeypatch
):
    monkeypatch.setattr(
        recognition_module,
        "SETTINGS_PATH",
        tmp_path / "camera_recognition.json",
    )
    recognizer = CameraFrameRecognizer()
    monkeypatch.setattr(recognizer, "start_model_install", lambda keys=None: True)

    assert [item["key"] for item in recognizer.available_profiles()] == [
        "coco80",
        "blueberry_v1",
    ]
    assert [item["key"] for item in recognizer.available_recognition_types()] == [
        "detect",
        "detect_distance",
    ]

    result = recognizer.configure(
        {
            "model_profile": "blueberry_v1",
            "recognition_type": "detect",
        }
    )

    assert result["model_profile"] == "blueberry_v1"
    assert result["recognition_type"] == "detect"
    assert result["distance_enabled"] is False
    assert result["object_classes"] == ["Unripe", "Pint", "Ripe"]
    assert [item["key"] for item in recognizer.available_classes()] == [
        "Unripe",
        "Pint",
        "Ripe",
    ]


def test_saving_settings_requests_all_models_required_by_selection(
    tmp_path, monkeypatch
):
    monkeypatch.setattr(
        recognition_module,
        "SETTINGS_PATH",
        tmp_path / "camera_recognition.json",
    )
    recognizer = CameraFrameRecognizer()
    requested = []
    monkeypatch.setattr(
        recognizer,
        "start_model_install",
        lambda keys=None: requested.append(keys) or True,
    )

    recognizer.configure(
        {
            "model_profile": "blueberry_v1",
            "recognition_type": "detect",
            "ocr_enabled": True,
            "objects_enabled": True,
        }
    )

    assert requested
    assert set(requested[-1]) == {
        "yolo_blueberry",
        "ppocr_det",
        "ppocr_cls",
        "ppocr_rec",
        "ppocr_keys",
    }


def test_ppocr_ctc_decode_collapses_blank_and_repeated_classes():
    chars = ["", "研", "磨", "区", "域"]
    logits = np.full((6, len(chars)), 0.01, dtype=np.float32)
    for timestep, class_index in enumerate([1, 1, 0, 2, 3, 3]):
        logits[timestep, class_index] = 0.95

    text, confidence = CameraFrameRecognizer._ctc_decode(logits, chars)

    assert text == "研磨区"
    assert confidence > 0.9


def test_camera_models_use_ppocr_instead_of_tesseract():
    keys = {spec.key for spec in recognition_module.MODELS}

    assert {"ppocr_det", "ppocr_cls", "ppocr_rec", "ppocr_keys"} <= keys
    assert not any(key.startswith("tess_") for key in keys)


def test_low_contrast_code_retries_with_enhanced_frame(monkeypatch):
    calls = 0

    def decode(_frame):
        nonlocal calls
        calls += 1
        if calls == 1:
            return []
        return [
            SimpleNamespace(
                data=b"SB-GRINDER-001",
                type="QRCODE",
                rect=SimpleNamespace(left=20, top=30, width=80, height=80),
            )
        ]

    pyzbar = types.ModuleType("pyzbar")
    pyzbar_package = types.ModuleType("pyzbar.pyzbar")
    pyzbar_package.decode = decode
    pyzbar.pyzbar = pyzbar_package
    monkeypatch.setitem(sys.modules, "pyzbar", pyzbar)
    monkeypatch.setitem(sys.modules, "pyzbar.pyzbar", pyzbar_package)
    monkeypatch.setattr(CameraFrameRecognizer, "_decode_qr_with_opencv", lambda _frame: [])

    recognizer = CameraFrameRecognizer()
    frame = np.full((720, 1280, 3), 127, dtype=np.uint8)
    items = recognizer._decode_codes(frame)

    assert calls >= 2
    assert len(items) == 1
    assert items[0].kind == "qr"
    assert items[0].text == "SB-GRINDER-001"


def test_detection_models_must_be_installed_before_frame_inference(
    tmp_path, monkeypatch
):
    monkeypatch.setattr(recognition_module, "MODEL_ROOT", tmp_path)

    with pytest.raises(RuntimeError, match="未下载"):
        CameraFrameRecognizer._installed_model_file(
            recognition_module._model("yolo_detect")
        )


def test_upscaled_code_box_is_mapped_back_to_source_frame():
    item = RecognitionItem("qr", "A", 40, 60, 120, 180)

    mapped = _scale_item(item, 0.5)

    assert (mapped.left, mapped.top, mapped.right, mapped.bottom) == (20, 30, 60, 90)
