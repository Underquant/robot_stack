"""
平台模型生成器 — PT → ONNX / OpenVINO / TensorRT 转换

用法（命令行）:
    # 为当前平台生成最优模型
    python -m sbkit.commonAi.yolo.platform_model_generator models/yolo11n.pt

    # 导出 ONNX（任何平台可用）
    python -m sbkit.commonAi.yolo.platform_model_generator models/yolo11n.pt --format onnx

    # 导出 TensorRT（需要 NVIDIA GPU）
    python -m sbkit.commonAi.yolo.platform_model_generator models/yolo11n.pt --format engine

输出：
    yolo11n.onnx  /  yolo11n_openvino_model/  /  yolo11n.engine
"""

import os
import sys
from typing import Optional, List
from dataclasses import dataclass, field

from ...common import log


# ---------------------------------------------------------------------------
# 数据结构
# ---------------------------------------------------------------------------


@dataclass
class ExportResult:
    """单次导出结果"""
    pt_path: str = ""
    format: str = ""
    output_path: str = ""
    success: bool = False
    error: str = ""
    file_size_mb: float = 0.0
    notes: List[str] = field(default_factory=list)


# ---------------------------------------------------------------------------
# 导出实现
# ---------------------------------------------------------------------------


def export_onnx(pt_path: str, output_dir: str = "",
                imgsz: int = 640, opset: int = 12,
                simplify: bool = True) -> ExportResult:
    """将 .pt 模型导出为 ONNX

    Args:
        pt_path: .pt 模型路径
        output_dir: 输出目录（默认与 pt_path 同级）
        imgsz: 导出图像尺寸
        opset: ONNX opset 版本
        simplify: 是否使用 onnx-simplifier 精简

    Returns:
        ExportResult
    """
    result = ExportResult(pt_path=pt_path, format="onnx")

    try:
        from ultralytics import YOLO

        model = YOLO(pt_path)
        task = getattr(model, 'task', 'detect')

        out_dir = output_dir or os.path.dirname(pt_path) or "."
        out_path = os.path.join(
            out_dir,
            os.path.splitext(os.path.basename(pt_path))[0] + ".onnx")

        log("ai", "INFO", f"导出 ONNX: {pt_path} → {out_path}")

        # ultralytics 8.x export API
        export_kwargs = dict(
            format="onnx",
            imgsz=imgsz,
            opset=opset,
            simplify=simplify,
            half=False,
        )
        exported_path = model.export(**export_kwargs)

        if exported_path and os.path.exists(str(exported_path)):
            result.success = True
            result.output_path = str(exported_path)
            result.file_size_mb = round(
                os.path.getsize(str(exported_path)) / (1024 ** 2), 2)
            result.notes.append(f"ONNX 导出成功 ({result.file_size_mb} MB)")
            log("ai", "INFO", f"[OK] ONNX export done: {exported_path}")
        else:
            result.error = "导出路径不存在"
            log("ai", "ERROR", result.error)

    except ImportError:
        result.error = "ultralytics 未安装"
        log("ai", "ERROR", result.error)
    except Exception as e:
        result.error = str(e)
        log("ai", "ERROR", f"ONNX 导出失败: {e}")

    return result


def export_engine(pt_path: str, output_dir: str = "",
                  imgsz: int = 640, fp16: bool = True) -> ExportResult:
    """将 .pt 模型导出为 TensorRT .engine（需要 NVIDIA GPU）

    Args:
        pt_path: .pt 模型路径
        imgsz: 导出图像尺寸
        fp16: 是否使用 FP16 精度

    Returns:
        ExportResult
    """
    result = ExportResult(pt_path=pt_path, format="engine")

    try:
        from ultralytics import YOLO
        import torch

        if not torch.cuda.is_available():
            result.error = "未检测到 CUDA GPU，无法导出 TensorRT"
            log("ai", "WARN", result.error)
            return result

        model = YOLO(pt_path)
        out_dir = output_dir or os.path.dirname(pt_path) or "."
        out_path = os.path.join(
            out_dir,
            os.path.splitext(os.path.basename(pt_path))[0] + ".engine")

        log("ai", "INFO", f"导出 TensorRT: {pt_path} → {out_path}")

        export_kwargs = dict(
            format="engine",
            imgsz=imgsz,
            half=fp16,
            device=0,
        )
        exported_path = model.export(**export_kwargs)

        if exported_path and os.path.exists(str(exported_path)):
            result.success = True
            result.output_path = str(exported_path)
            result.file_size_mb = round(
                os.path.getsize(str(exported_path)) / (1024 ** 2), 2)
            result.notes.append(
                f"TensorRT 导出成功 ({result.file_size_mb} MB, {'FP16' if fp16 else 'FP32'})")
            log("ai", "INFO", f"[OK] TensorRT export done: {exported_path}")
        else:
            result.error = "导出路径不存在"
            log("ai", "ERROR", result.error)

    except ImportError:
        result.error = "ultralytics 或 tensorrt 未安装"
        log("ai", "ERROR", result.error)
    except Exception as e:
        result.error = str(e)
        log("ai", "ERROR", f"TensorRT 导出失败: {e}")

    return result


def export_openvino(pt_path: str, output_dir: str = "",
                    imgsz: int = 640, int8: bool = False) -> ExportResult:
    """将 .pt 模型导出为 OpenVINO IR 格式

    YOLO11 export 自动生成 openvino_model/ 目录（.xml + .bin）
    """
    result = ExportResult(pt_path=pt_path, format="openvino")

    try:
        from ultralytics import YOLO

        model = YOLO(pt_path)
        out_dir = output_dir or os.path.dirname(pt_path) or "."

        log("ai", "INFO", f"导出 OpenVINO: {pt_path}")

        export_kwargs = dict(
            format="openvino",
            imgsz=imgsz,
            half=False,
            int8=int8,
        )
        exported_path = model.export(**export_kwargs)

        # OpenVINO 导出返回目录路径
        out_path = str(exported_path) if exported_path else ""
        if out_path and os.path.exists(out_path):
            result.success = True
            result.output_path = out_path
            # 计算目录内文件总大小
            total_size = sum(
                os.path.getsize(os.path.join(dirpath, f))
                for dirpath, _, filenames in os.walk(out_path)
                for f in filenames)
            result.file_size_mb = round(total_size / (1024 ** 2), 2)
            result.notes.append(f"OpenVINO 导出成功 ({result.file_size_mb} MB)")
            log("ai", "INFO", f"[OK] OpenVINO export done: {out_path}")
        else:
            result.error = "导出目录不存在"
            log("ai", "ERROR", result.error)

    except ImportError:
        result.error = "ultralytics 未安装"
        log("ai", "ERROR", result.error)
    except Exception as e:
        result.error = str(e)
        log("ai", "ERROR", f"OpenVINO 导出失败: {e}")

    return result


# ---------------------------------------------------------------------------
# RKNN 导出（仅 RK3588 平台）
# ---------------------------------------------------------------------------


def check_rknn_available() -> bool:
    """检测 RKNN Toolkit 是否可用"""
    try:
        import importlib.util
        if importlib.util.find_spec("rknn.api"):
            return True
    except Exception:
        pass
    # 也检查 rknn-toolkit2
    try:
        import importlib.util
        if importlib.util.find_spec("rknnlite2"):
            return True
    except Exception:
        pass
    return False


def rknn_export_guide() -> str:
    """返回 RKNN 导出指南"""
    return """
╔══════════════════════════════════════════════════════════════╗
║  RK3588 NPU (.rknn) 模型导出指南                              ║
╠══════════════════════════════════════════════════════════════╣
║                                                              ║
║  步骤 1: 在开发机上导出 ONNX                                  ║
║    python -m sbkit.commonAi.yolo.platform_model_generator     ║
║        models/yolo11n.pt --format onnx                        ║
║                                                              ║
║  步骤 2: 将 .onnx 复制到 RK3588 设备                          ║
║    scp yolo11n.onnx root@rk3588:/opt/models/                  ║
║                                                              ║
║  步骤 3: 在 RK3588 上运行转换脚本                              ║
║    python rknn_convert.py --input yolo11n.onnx                ║
║        --platform rk3588 --quantized-type int8                ║
║                                                              ║
║  需要安装: rknn-toolkit2 >= 1.5.0                             ║
║  pip install rknn-toolkit2-1.5.0-cp38-cp38-linux_aarch64.whl ║
║                                                              ║
╚══════════════════════════════════════════════════════════════╝
"""


# ---------------------------------------------------------------------------
# 一站式导出
# ---------------------------------------------------------------------------


_EXPORTERS = {
    "onnx": export_onnx,
    "engine": export_engine,
    "openvino": export_openvino,
}


def export_model(pt_path: str, fmt: str = "onnx",
                 output_dir: str = "", **kwargs) -> ExportResult:
    """单格式导出入口"""
    exporter = _EXPORTERS.get(fmt)
    if exporter is None:
        result = ExportResult(pt_path=pt_path, format=fmt,
                              error=f"不支持的格式: {fmt}")
        log("ai", "ERROR", result.error)
        return result
    return exporter(pt_path, output_dir=output_dir, **kwargs)


def generate_for_platform(pt_path: str,
                          output_dir: str = "",
                          include_onnx: bool = True) -> List[ExportResult]:
    """根据当前运行平台自动生成最优模型格式

    逻辑：
      - NVIDIA GPU → TensorRT (.engine)
      - Intel CPU   → OpenVINO + ONNX
      - 通用         → ONNX

    Returns:
        List[ExportResult] 每个导出格式的结果
    """
    results: List[ExportResult] = []

    from .device_optimizer import get_device_profile
    profile = get_device_profile()

    log("ai", "INFO",
        f"为平台 [{profile.backend}] 生成模型: {pt_path}")

    if profile.has_cuda:
        results.append(export_engine(pt_path, output_dir=output_dir))
    elif profile.has_openvino:
        results.append(export_openvino(pt_path, output_dir=output_dir))
        if include_onnx:
            results.append(export_onnx(pt_path, output_dir=output_dir))
    elif include_onnx:
        results.append(export_onnx(pt_path, output_dir=output_dir))

    # 汇总
    ok = [r for r in results if r.success]
    fail = [r for r in results if not r.success]
    log("ai", "INFO",
        f"平台模型生成完成: 成功 {len(ok)} / 失败 {len(fail)}")
    for r in ok:
        log("ai", "INFO",
            f"  [OK] {r.format}: {r.output_path} ({r.file_size_mb} MB)")
    for r in fail:
        log("ai", "WARN", f"  [FAIL] {r.format}: {r.error}")

    return results


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------


def main():
    """命令行入口"""
    import argparse

    parser = argparse.ArgumentParser(
        description="YOLO 模型平台导出工具",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
示例:
  python -m sbkit.commonAi.yolo.platform_model_generator yolo11n.pt
  python -m sbkit.commonAi.yolo.platform_model_generator yolo11n.pt --format onnx
  python -m sbkit.commonAi.yolo.platform_model_generator yolo11n.pt --format engine
  python -m sbkit.commonAi.yolo.platform_model_generator yolo11n.pt --rknn-guide
""")
    parser.add_argument("pt_path", help=".pt 模型文件路径")
    parser.add_argument("--format", "-f", default="",
                        choices=["onnx", "engine", "openvino", ""],
                        help="导出格式（默认: 自动选择平台最优）")
    parser.add_argument("--output-dir", "-o", default="",
                        help="输出目录（默认: 与 pt 同级）")
    parser.add_argument("--imgsz", type=int, default=640,
                        help="导出图像尺寸")
    parser.add_argument("--fp16", action="store_true", default=True,
                        help="FP16 精度（TensorRT）")
    parser.add_argument("--int8", action="store_true",
                        help="INT8 量化（OpenVINO）")
    parser.add_argument("--rknn-guide", action="store_true",
                        help="显示 RK3588 RKNN 导出指南")
    parser.add_argument("--no-onnx", action="store_true",
                        help="不生成 ONNX 备用文件")

    args = parser.parse_args()

    if not os.path.exists(args.pt_path):
        print(f"错误: 模型文件不存在: {args.pt_path}")
        sys.exit(1)

    if args.rknn_guide:
        print(rknn_export_guide())
        return

    if args.format:
        result = export_model(
            args.pt_path, fmt=args.format,
            output_dir=args.output_dir, imgsz=args.imgsz,
            fp16=args.fp16, int8=args.int8)
        if result.success:
            print(f"[OK] {result.format}: {result.output_path} ({result.file_size_mb} MB)")
        else:
            print(f"[FAIL] {result.format}: {result.error}")
    else:
        results = generate_for_platform(
            args.pt_path, output_dir=args.output_dir,
            include_onnx=not args.no_onnx)
        ok = sum(1 for r in results if r.success)
        fail = sum(1 for r in results if not r.success)
        print(f"完成: 成功 {ok} / 失败 {fail}")
        sys.exit(0 if ok > 0 else 1)


if __name__ == "__main__":
    main()
