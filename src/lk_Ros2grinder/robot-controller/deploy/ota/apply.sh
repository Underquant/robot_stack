#!/bin/bash
# ============================================================
# robot-controller 固件刷写钩子（平台 MQTT 升级通道，协议 09 § cmd = apply）
#
# 调用方: sbRosMqtt/src/p09_firmware_handler.py
#         入参 $1=固件包本地路径  $2=目标版本  $3=包体 sha256（平台声明）
# 职责:   把 p09 已取到并校验过的包交给自带升级脚本刷入 + 重启，复用同一套
#         「校验 → 备份 → 替换 → Cython 编译 → 重启 → 健康检查 → 失败自动回滚」流程。
#
# 两个关键点:
#   1) 必须用 systemd-run 起独立单元。update.sh 末尾会 `systemctl restart robot-controller`，
#      而 systemd 默认按 cgroup 停止单元（KillMode=control-group）——本脚本是后端服务的
#      子进程，会在重启瞬间被一并杀掉，之后的健康检查 / 状态落盘 / 失败回滚都不会执行。
#   2) 平台通道按协议 09 「不要求数字签名，来源真实性由 HTTPS 承担」，故把平台给的 sha256
#      作为**哈希绑定**传给 update.sh（ROBOT_OTA_PKG_SHA256）：仅当实收文件哈希一致才放行；
#      包自带 .sig 时仍走完整 RSA 校验（update.sh 内部逻辑）。
#
# 退出码: 0 = 已受理刷写（含幂等：本机已是目标版本）；非 0 = 刷写失败，原因见日志/stderr
# ============================================================
set -euo pipefail

INSTALL_DIR="${ROBOT_INSTALL_DIR:-/opt/robot-controller}"
UPDATE_SH="$INSTALL_DIR/deploy/update.sh"
LOG_DIR="$INSTALL_DIR/logs"
LOG_FILE="$LOG_DIR/ota_apply.log"

PKG="${1:-}"
TO_VERSION="${2:-}"
PKG_SHA256="${3:-}"

log() { echo "[$(date -Iseconds)] [ota] $*"; }

mkdir -p "$LOG_DIR" 2>/dev/null || true
# 独立单元里的输出默认只进 journal，落一份日志便于现场排障；
# 外层调用（p09 用管道收 stdout）不重定向，失败时把真因回给平台。
if [ "${_OTA_IN_SCOPE:-0}" = "1" ]; then
    exec >>"$LOG_FILE" 2>&1
fi

log "=== ota apply 开始: pkg=$PKG to_version=$TO_VERSION ==="

if [ -z "$PKG" ] || [ ! -f "$PKG" ]; then
    log "ERROR 固件包不存在: $PKG"
    exit 2
fi
if [ ! -f "$UPDATE_SH" ]; then
    log "ERROR 升级脚本不存在: $UPDATE_SH"
    exit 3
fi

# ── 前置校验（同步做：失败立刻给真因，不必等 p09 的 120s 版本比对）──
if [ -n "$PKG_SHA256" ]; then
    _actual=$(sha256sum "$PKG" | awk '{print $1}')
    if [ "$_actual" != "$PKG_SHA256" ]; then
        log "ERROR sha256 不符（实收 $_actual != 平台声明 $PKG_SHA256）"
        exit 4
    fi
    log "sha256 与平台声明一致"
fi

_pkg_version=$(tar -xzOf "$PKG" robot-controller/VERSION 2>/dev/null | tr -d '\r' | head -1 || true)
if [ -n "$TO_VERSION" ] && [ -n "$_pkg_version" ] && [ "$_pkg_version" != "$TO_VERSION" ]; then
    log "ERROR 包内 VERSION($_pkg_version) 与目标版本($TO_VERSION) 不一致"
    exit 5
fi
log "包内版本: ${_pkg_version:-未知}"

# ── 幂等：本机已是目标版本 → 直接成功（平台重试 apply 时不会重复刷写）──
_current=$(tr -d '\r' < "$INSTALL_DIR/VERSION" 2>/dev/null || echo unknown)
if [ -n "$TO_VERSION" ] && [ "$_current" = "$TO_VERSION" ]; then
    log "本机版本已是 $TO_VERSION，无需刷写"
    exit 0
fi

# ── 脱离服务 cgroup：交给独立 systemd 单元执行真正的升级（见文件头说明 1）──
if [ "${_OTA_IN_SCOPE:-0}" != "1" ]; then
    if command -v systemd-run >/dev/null 2>&1; then
        _unit="robot-controller-ota-$(date +%s)-$$"
        if systemd-run --collect --unit="$_unit" \
            --property=WorkingDirectory="$INSTALL_DIR" \
            --setenv="_OTA_IN_SCOPE=1" \
            bash "$0" "$PKG" "$TO_VERSION" "$PKG_SHA256"; then
            log "已提交独立单元 $_unit 执行刷写，本进程退出"
            exit 0
        fi
        log "WARNING systemd-run 提交失败，回退为当前进程直接升级（可能被重启带走）"
    else
        log "WARNING 无 systemd-run，回退为当前进程直接升级（可能被重启带走）"
    fi
fi

# ── 选升级脚本：**包内**那份优先，已装的只作兜底 ──
#   缘由（2026-10-25 90 号车实测）：apply.sh 是「先装后升」的钩子，若固定用
#   $INSTALL_DIR/deploy/update.sh，跑到的永远是**上一版**脚本 —— 新包里新增的落位
#   逻辑当次不生效，要等下一次升级。v2.2.2 实测就是这样：包里带了 ws_livox 成品，
#   升级却只落了 hl_ws（~/ws_livox/install 还是 9月17 的），因为执行的是 v2.1.54
#   那份没有 ws_livox 落位段的脚本。
#   update.sh 自己会再解包、不依赖本文件位置，故单独解出一份即可；解不出 / 语法
#   不过（老包、损坏包）→ 退回已装脚本，保证兼容。
_OTA_TMP=""
_pick_update_sh() {
    local _tmp
    _tmp=$(mktemp -d /tmp/robot-controller-ota-XXXXXX) || return 1
    if ! tar -xzOf "$PKG" robot-controller/deploy/update.sh >"$_tmp/update.sh" 2>/dev/null; then
        log "WARNING 包内取不到 deploy/update.sh，回退用已装脚本"
        rm -rf "$_tmp"
        return 1
    fi
    if [ ! -s "$_tmp/update.sh" ] || ! bash -n "$_tmp/update.sh" 2>/dev/null; then
        log "WARNING 包内 update.sh 为空或语法不过，回退用已装脚本"
        rm -rf "$_tmp"
        return 1
    fi
    _OTA_TMP="$_tmp"
    UPDATE_SH="$_tmp/update.sh"
    log "使用包内升级脚本（$(wc -l <"$UPDATE_SH" | tr -d ' ') 行）: $PKG:robot-controller/deploy/update.sh"
    return 0
}
_pick_update_sh || true

# ── 真正刷写：复用自带升级脚本的「校验 → 备份 → 替换 → Cython → 重启 → 健康检查 → 回滚」──
log "执行: $UPDATE_SH --local $PKG"
if [ -n "$PKG_SHA256" ]; then
    ROBOT_OTA_PKG_SHA256="$PKG_SHA256" bash "$UPDATE_SH" --local "$PKG"
else
    bash "$UPDATE_SH" --local "$PKG"
fi
if [ -n "$_OTA_TMP" ]; then rm -rf "$_OTA_TMP"; fi
log "=== ota apply 流程结束（update.sh 返回 0）==="
exit 0
