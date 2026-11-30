#!/bin/bash
# ============================================================
# robot-controller Python 依赖安装（离线优先）
#
# 用法: bash deploy/installer/install_deps.sh <INSTALL_DIR>
#
# 依赖来源（两份清单，不手抄第三份）:
#   requirements.txt                          必装：后端运行时依赖
#   deploy/installer/requirements-device.txt  只缺才装：numpy / Cython / setuptools
#
# 离线优先：若 <INSTALL_DIR>/deploy/installer/wheels/ 内有 .whl，则用
#   pip install --no-index --find-links <wheels>
# 全程不访问公网；没有 wheel 目录时回退公网 PyPI（开发机 / 联网车机）。
# ============================================================
set -uo pipefail

INSTALL_DIR="${1:-}"
if [ -z "$INSTALL_DIR" ]; then
    echo "[ERROR]   用法: install_deps.sh <INSTALL_DIR>"
    exit 1
fi

WHEELS_DIR="$INSTALL_DIR/deploy/installer/wheels"
REQ="$INSTALL_DIR/requirements.txt"
REQ_DEVICE="$INSTALL_DIR/deploy/installer/requirements-device.txt"

log_info()    { echo "[INFO]    $1"; }
log_success() { echo "[SUCCESS] $1"; }
log_warning() { echo "[WARNING] $1"; }

if command -v pip3 >/dev/null 2>&1; then
    PIP="pip3"
elif command -v pip >/dev/null 2>&1; then
    PIP="pip"
else
    PIP="python3 -m pip"
fi

# ── 离线源判定 ──
PIP_SRC=()
if [ -d "$WHEELS_DIR" ] && ls "$WHEELS_DIR"/*.whl >/dev/null 2>&1; then
    PIP_SRC=(--no-index --find-links "$WHEELS_DIR")
    log_info "离线模式: 使用 $WHEELS_DIR 内的 wheel（不访问公网）"
else
    log_warning "未找到离线 wheel（$WHEELS_DIR），回退公网 PyPI"
fi

# ── 1. requirements.txt：必装 ──
if [ -f "$REQ" ]; then
    log_info "安装 requirements.txt ..."
    _log="$(mktemp)"
    if $PIP install "${PIP_SRC[@]}" -r "$REQ" -q >"$_log" 2>&1; then
        log_success "requirements.txt 安装完成"
    else
        tail -5 "$_log"
        log_warning "requirements.txt 安装失败（离线 wheel 可能不完整；请核对 deploy/installer/wheels/）"
    fi
    rm -f "$_log"
else
    log_warning "缺少 $REQ，跳过"
fi

# ── 2. requirements-device.txt：逐行 import 探针，只装缺失项 ──
# 已装的不动版本 —— 离线包若把现网 numpy 升级，按旧 numpy 编译的 cv2 等会连带失效。
if [ -f "$REQ_DEVICE" ]; then
    _missing=()
    while IFS= read -r _raw; do
        _mod="$(printf '%s' "$_raw" | sed 's/#.*//' | tr -d '[:space:]')"
        [ -z "$_mod" ] && continue
        if ! python3 -c "import $_mod" >/dev/null 2>&1; then
            _missing+=("$_mod")
        fi
    done < "$REQ_DEVICE"

    if [ ${#_missing[@]} -gt 0 ]; then
        log_info "车机缺失依赖: ${_missing[*]}（只补缺，不动已装版本）"
        _log="$(mktemp)"
        if $PIP install "${PIP_SRC[@]}" "${_missing[@]}" -q >"$_log" 2>&1; then
            log_success "车机额外依赖安装完成"
        else
            tail -5 "$_log"
            log_warning "部分车机额外依赖安装失败: ${_missing[*]}"
        fi
        rm -f "$_log"
    else
        log_success "车机额外依赖已齐全"
    fi
fi

exit 0
