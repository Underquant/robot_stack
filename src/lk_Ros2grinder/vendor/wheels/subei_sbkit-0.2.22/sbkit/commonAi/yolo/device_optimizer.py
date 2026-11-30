"""
设备自动检测与推理优化模块

自动识别当前主机环境并选择最优推理策略：
  - RK3588 (aarch64 + NPU)  → RKNN 后端 + .rknn 模型 + FP16
  - NVIDIA GPU               → CUDA + .pt 模型 + FP16
  - Apple Silicon (M1/M2)    → MPS + .pt 模型
  - Intel CPU                → OpenVINO / ONNX Runtime
  - Windows x86              → DirectML / ONNX Runtime
  - 通用 CPU                 → ONNX Runtime / 纯 CPU

输出 DeviceProfile 结构供 YOLO 客户端使用。
"""

import os
import platform
import subprocess
import sys
from dataclasses import dataclass, field
from typing import Optional, List, Dict, Any

from ...common import log

# ---------------------------------------------------------------------------
# 数据结构
# ---------------------------------------------------------------------------


@dataclass
class DeviceProfile:
    """设备完整画像"""
    os_name: str = ""                     # "Windows" / "Linux" / "Darwin"
    os_version: str = ""
    arch: str = ""                        # "x86_64" / "aarch64" / "armv7l"
    cpu_cores: int = 4
    ram_gb: float = 4.0
    python_version: str = ""

    # 加速器
    has_npu: bool = False                 # RK3588 / Rockchip NPU
    has_cuda: bool = False                # NVIDIA GPU
    cuda_version: str = ""
    has_mps: bool = False                 # Apple Silicon
    has_directml: bool = False            # Windows GPU (DirectML)
    has_openvino: bool = False            # Intel OpenVINO
    has_onnx: bool = False                # ONNX Runtime

    # 推理策略（由优化器决策）
    backend: str = "cpu"                  # rknn / cuda / mps / directml / openvino / onnx / cpu
    preferred_model_fmt: str = ".pt"      # .pt / .rknn / .onnx / .engine
    fp16: bool = False                    # 是否使用半精度
    int8: bool = False                    # 是否使用 INT8 量化
    optimize_threads: bool = True         # CPU 线程优化
    n_threads: int = 4                    # 推荐推理线程数

    # 额外
    notes: List[str] = field(default_factory=list)
    warnings: List[str] = field(default_factory=list)


# ---------------------------------------------------------------------------
# 检测函数 — 按依赖最少到最多排列
# ---------------------------------------------------------------------------


def _detect_os() -> tuple:
    """OS 基础信息"""
    try:
        name = platform.system()           # Windows / Linux / Darwin
        version = platform.release()
        arch = platform.machine().lower()
        # 标准化 arch 名称
        if arch in ("arm64", "aarch64"):
            arch = "aarch64"
        elif arch in ("x86_64", "amd64"):
            arch = "x86_64"
    except Exception:
        name, version, arch = sys.platform, "", ""
    return name, version, arch


def _detect_cpu() -> tuple:
    """CPU 核心数 + 内存（跨平台）"""
    cores = os.cpu_count() or 4
    ram_gb = 4.0
    try:
        import psutil
        ram_gb = round(psutil.virtual_memory().total / (1024 ** 3), 1)
    except ImportError:
        pass
    return cores, ram_gb


def _detect_npu_rk3588() -> bool:
    """
    检测 Rockchip RK3588 NPU：
      - CPU 必须是 aarch64
      - 存在 /dev/dri/renderD* （证明是 Rockchip 平台）
      - 或者 /sys/class/devfreq 中有 npu 节点
      - 尝试加载 rknn-toolkit2
    """
    arch = platform.machine().lower()
    if arch not in ("aarch64", "arm64"):
        return False

    # 硬件级判断：Rockchip 的 DRM 设备
    if os.path.exists("/dev/dri"):
        try:
            render_files = [f for f in os.listdir("/dev/dri") if f.startswith("renderD")]
            if render_files:
                log("ai", "INFO", f"Rockchip 平台检测: /dev/dri 存在 {len(render_files)} 个 render 节点")
                # 进一步检查设备树或 devfreq
                npu_paths = [
                    "/sys/class/devfreq/fdab0000.npu",
                    "/sys/class/devfreq/npu",
                    "/sys/devices/platform/fdab0000.npu",
                ]
                for p in npu_paths:
                    if os.path.exists(p):
                        log("ai", "INFO", f"Rockchip NPU 节点确认: {p}")
                        return True
        except PermissionError:
            pass

    # 软件级判断：检查 rknn-toolkit2 是否可导入
    try:
        import importlib.util
        if importlib.util.find_spec("rknnlite2") or importlib.util.find_spec("rknn.api"):
            log("ai", "INFO", "RKNN SDK 检测到 (Python 包)")
            return True
    except Exception:
        pass

    return False


def _detect_cuda() -> tuple:
    """检测 NVIDIA CUDA"""
    try:
        import torch
        if torch.cuda.is_available():
            ver = torch.version.cuda or ""
            return True, ver
        # torch 可用但 CUDA 不可用 → 不要回退 nvidia-smi（已装 torch-cpu 版）
        return False, ""
    except ImportError:
        pass

    # 回退：nvidia-smi（仅当 torch 未安装时）
    try:
        result = subprocess.run(
            ["nvidia-smi"], capture_output=True, text=True, timeout=5)
        if result.returncode == 0:
            return True, ""
    except Exception:
        pass

    return False, ""


def _detect_mps() -> bool:
    """检测 Apple Metal Performance Shaders"""
    if sys.platform != "darwin":
        return False
    try:
        import torch
        if hasattr(torch.backends, "mps") and torch.backends.mps.is_available():
            return True
    except ImportError:
        pass
    return False


def _detect_directml() -> bool:
    """检测 Windows DirectML"""
    if sys.platform != "win32":
        return False
    try:
        import importlib.util
        if importlib.util.find_spec("torch_directml"):
            return True
    except Exception:
        pass
    return False


def _detect_openvino() -> bool:
    """检测 Intel OpenVINO"""
    try:
        import importlib.util
        if importlib.util.find_spec("openvino"):
            return True
    except Exception:
        pass
    return False


def _detect_onnxruntime() -> bool:
    """检测 ONNX Runtime"""
    try:
        import importlib.util
        if importlib.util.find_spec("onnxruntime") or importlib.util.find_spec("onnxruntime_gpu"):
            return True
    except Exception:
        pass
    return False


# ---------------------------------------------------------------------------
# 优化决策引擎
# ---------------------------------------------------------------------------


def _decide_backend(profile: DeviceProfile) -> DeviceProfile:
    """
    按优先级选择推理后端：

      RK3588 NPU  >  CUDA  >  MPS  >  DirectML  >  OpenVINO  >  ONNX  >  CPU
    """

    if profile.has_npu:
        # ── RK3588 NPU ──────────────────────────────────
        profile.backend = "rknn"
        profile.preferred_model_fmt = ".rknn"
        profile.fp16 = True
        profile.int8 = True
        profile.optimize_threads = False
        profile.n_threads = 1
        profile.notes.append("[NPU] RK3588 NPU acceleration (RKNN, INT8)")
        if profile.ram_gb < 8.0:
            profile.warnings.append("内存 < 8GB，建议使用 int8 量化模型")

    elif profile.has_cuda:
        # ── NVIDIA CUDA ─────────────────────────────────
        profile.backend = "cuda"
        profile.preferred_model_fmt = ".pt"
        profile.fp16 = True
        profile.int8 = False
        profile.optimize_threads = False
        profile.notes.append("[GPU] NVIDIA CUDA acceleration (FP16)")

    elif profile.has_mps:
        # ── Apple Silicon MPS ───────────────────────────
        profile.backend = "mps"
        profile.preferred_model_fmt = ".pt"
        profile.fp16 = False
        profile.optimize_threads = False
        profile.notes.append("[GPU] Apple MPS acceleration")

    elif profile.has_directml:
        # ── Windows DirectML ────────────────────────────
        profile.backend = "directml"
        profile.preferred_model_fmt = ".pt"
        profile.fp16 = True
        profile.optimize_threads = False
        profile.notes.append("[GPU] Windows DirectML acceleration")

    elif profile.has_openvino:
        # ── Intel OpenVINO ──────────────────────────────
        profile.backend = "openvino"
        profile.preferred_model_fmt = ".onnx"
        profile.fp16 = True
        profile.optimize_threads = True
        profile.n_threads = min(profile.cpu_cores, 8)
        profile.notes.append("[CPU] Intel OpenVINO acceleration")

    elif profile.has_onnx:
        # ── ONNX Runtime (通用) ─────────────────────────
        profile.backend = "onnx"
        profile.preferred_model_fmt = ".onnx"
        profile.fp16 = False
        profile.optimize_threads = True
        profile.n_threads = min(profile.cpu_cores, 4)
        profile.notes.append("[CPU] ONNX Runtime (CPU)")

    else:
        # ── 纯 CPU ──────────────────────────────────────
        profile.backend = "cpu"
        profile.preferred_model_fmt = ".pt"
        profile.fp16 = False
        profile.int8 = False
        profile.optimize_threads = True
        profile.n_threads = max(profile.cpu_cores - 1, 1)
        profile.notes.append("[CPU] CPU-only inference")

    return profile


# ---------------------------------------------------------------------------
# 公共 API
# ---------------------------------------------------------------------------


def detect_device(verbose: bool = True) -> DeviceProfile:
    """
    全面探测当前主机硬件并返回优化后的 DeviceProfile。

    Returns:
        DeviceProfile 包含所有硬件信息和推荐推理策略
    """
    os_name, os_version, arch = _detect_os()
    cores, ram = _detect_cpu()
    has_npu = _detect_npu_rk3588()
    has_cuda, cuda_ver = _detect_cuda()
    has_mps = _detect_mps()
    has_directml = _detect_directml()
    has_openvino = _detect_openvino()
    has_onnx = _detect_onnxruntime()

    profile = DeviceProfile(
        os_name=os_name,
        os_version=os_version,
        arch=arch,
        cpu_cores=cores,
        ram_gb=ram,
        python_version=sys.version.split()[0] if sys.version else "",
        has_npu=has_npu,
        has_cuda=has_cuda,
        cuda_version=cuda_ver,
        has_mps=has_mps,
        has_directml=has_directml,
        has_openvino=has_openvino,
        has_onnx=has_onnx,
    )

    _decide_backend(profile)

    if verbose:
        _log_profile(profile)

    return profile


def _log_profile(p: DeviceProfile):
    """打印设备画像"""
    lines = [
        "=" * 52,
        "  [SYS]  Host Environment Self-Check",
        "=" * 52,
        f"  OS        : {p.os_name} {p.os_version}",
        f"  CPU       : {p.arch}  ({p.cpu_cores} cores, {p.ram_gb} GB RAM)",
        f"  Python    : {p.python_version}",
        f"  -----------------------------------------",
        f"  NPU       : {'[YES] Rockchip RK3588' if p.has_npu else '[NO] Not detected'}",
        f"  CUDA      : {'[YES] ' + p.cuda_version if p.has_cuda else '[NO] Not detected'}",
        f"  MPS       : {'[YES] Apple Silicon' if p.has_mps else '[NO] Not detected'}",
        f"  DirectML  : {'[YES] Windows GPU' if p.has_directml else '[NO] Not detected'}",
        f"  OpenVINO  : {'[YES] Installed' if p.has_openvino else '[NO] Not detected'}",
        f"  ONNX RT   : {'[YES] Installed' if p.has_onnx else '[NO] Not detected'}",
        f"  -----------------------------------------",
        f"  Backend   : {p.backend}",
        f"  Format    : {p.preferred_model_fmt}",
        f"  FP16      : {'Yes' if p.fp16 else 'No'}",
        f"  INT8      : {'Yes' if p.int8 else 'No'}",
        f"  Threads   : {p.n_threads}",
    ]
    for note in p.notes:
        lines.append(f"  [NOTE] {note}")
    for warn in p.warnings:
        lines.append(f"  [WARN] {warn}")
    lines.append("=" * 52)

    for line in lines:
        log("ai", "INFO", line)


# ---------------------------------------------------------------------------
# 全局缓存
# ---------------------------------------------------------------------------

_profile_cache: Optional[DeviceProfile] = None


def get_device_profile(force: bool = False) -> DeviceProfile:
    """获取缓存的设备画像（避免重复探测）"""
    global _profile_cache
    if _profile_cache is None or force:
        _profile_cache = detect_device()
    return _profile_cache


def reset_device_profile():
    """重置缓存"""
    global _profile_cache
    _profile_cache = None


# ---------------------------------------------------------------------------
# 便捷函数
# ---------------------------------------------------------------------------


def get_optimal_device_str() -> str:
    """返回最优 device 字符串（兼容现有 YOLO API）"""
    p = get_device_profile()
    return p.backend


def get_model_path_for_platform(base_path: str) -> str:
    """
    根据平台自动替换模型后缀。
    例: "models/yolov8n.pt" → "models/yolov8n.rknn" (RK3588)
    """
    p = get_device_profile()
    if p.preferred_model_fmt == ".pt":
        return base_path

    # 替换后缀
    root, _ = os.path.splitext(base_path)
    new_path = root + p.preferred_model_fmt
    if os.path.exists(new_path):
        log("ai", "INFO", f"选中平台模型: {new_path}")
        return new_path

    # 不存在则回退
    log("ai", "WARN", f"平台模型不存在: {new_path}，回退 {base_path}")
    return base_path


def suggest_model_format() -> str:
    """返回推荐的模型格式后缀"""
    return get_device_profile().preferred_model_fmt
