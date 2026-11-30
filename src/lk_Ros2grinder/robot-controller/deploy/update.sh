#!/bin/bash
# ============================================================
# robot-controller 自动升级脚本
# 向升级服务器查询版本，下载 tar.gz 归档并更新
#
# 用法:
#   sudo bash deploy/update.sh              # 交互模式
#   sudo bash deploy/update.sh --check      # 仅检查版本
#   sudo bash deploy/update.sh --apply      # 静默更新
#   sudo bash deploy/update.sh --download URL # 从指定 URL 更新
#   sudo bash deploy/update.sh --status     # 查询升级状态
# 说明: 部署一律走 Cython 编译（源码不落车），无跳过编译的选项
# 注意: 升级过程会 `systemctl restart robot-controller`，而 systemd 默认按 cgroup 停止单元
#       （KillMode=control-group）。本脚本若是该服务的子进程，会在重启瞬间被一并杀掉，
#       之后的健康检查 / 状态落盘 / 失败回滚都不会执行 —— 调用方必须用 systemd-run
#       起独立单元运行（见 deploy/ota/apply.sh —— 平台 MQTT 通道的 apply 钩子）。
# 入口: --check / --apply 是**运维 CLI 入口**（升级服务器由 ROBOT_UPGRADE_API_URL 配置）；
#       后端 /api/v1/system/update/* 走的是平台 RosDeviceOta（车机中转），不再调用本脚本。
# ============================================================

set -euo pipefail

INSTALL_DIR="/opt/robot-controller"
BACKUP_DIR="/opt/robot-controller-backup"
VERSION_FILE="$INSTALL_DIR/VERSION"
TMP_DIR="/tmp/robot-controller-update"

# ── 外部 ROS 工作区载荷（hl_ws / ws_livox）──
# 唯一来源是 OTA 包内嵌载荷 —— build.py 把 hl_ws/install + ws_livox/install
#   成品打进 OTA 包根级 ros-ws-payload.tar.gz。解包后由本脚本识别，整份**覆盖**
#   ~/hl_ws/install 与 ~/ws_livox/install（旧目录先备份，失败随主包一起回滚）。
#   平台 OTA 与一键安装包承载的是同一个 tar.gz（.run = 引导头 + 该包 + sha256 + sig），
#   两者都从包内取载荷，不存在第二份，也就没有「外层再用参数传一份」的通道。
EMBEDDED_WS_PAYLOAD=""
WS_PAYLOAD_MEMBER="ros-ws-payload.tar.gz"
# 内嵌载荷覆盖前的备份（回滚用，升级成功后保留一份，下次覆盖前重建）
HL_WS_BACKUP_DIR="/opt/robot-controller-hl-ws-backup"
LIVOX_WS_BACKUP_DIR="/opt/robot-controller-livox-ws-backup"

# ── 是否强制 headless 定形（卸图形桌面）──
# 离线一键安装包（.run 引导头）传 --settle-headless：它是现场有人值守的装机动作，
# 无论首装还是覆盖升级都该把车机定形为 headless。平台 OTA 不传 → 只在首装去桌面
#（在用车机现场可能临时接屏排障，远程 OTA 不该动它的桌面）。见 apply_update §8。
SETTLE_HEADLESS=false

# ── 签名配置 ──
PUBLIC_KEY_FILE="$INSTALL_DIR/deploy/signing/public.pem"

# ── 健康检查配置 ──
HEALTH_CHECK_URL="http://127.0.0.1:${ROBOT_SERVER_PORT:-8000}/api/v1/system/version"
HEALTH_CHECK_RETRIES=30     # 最多等 150 秒（start.sh 初始化耗时较长）
HEALTH_CHECK_INTERVAL=5     # 每 5 秒检查一次

# ── 从 /etc/robot-controller/env 加载运行时配置（端口/API 地址等）──
# 2026-08-24: 之前未 source env，ROBOT_SERVER_PORT 取默认 8000 之外的错值，
# 且环境变量在 sudo bash 下不继承，导致健康检查打到错误的端口/旧服务。
if [ -f /etc/robot-controller/env ]; then
    # env 可能被旧模板写入 CRLF（Windows），source 前先转 LF，否则 \r 污染变量值
    sed -i 's/\r$//' /etc/robot-controller/env 2>/dev/null || true
    set -a
    # shellcheck disable=SC1091
    source /etc/robot-controller/env
    set +a
fi

# ── 从环境变量读取配置（与 /etc/robot-controller/env 共享）──
UPGRADE_API_URL="${ROBOT_UPGRADE_API_URL:-}"
DEVICE_ID="${ROBOT_DEVICE_ID:-car_001}"
APP_NAME="${ROBOT_APP_NAME:-robot-controller}"

# ── 状态文件（供 API 查询升级进度）──
STATUS_FILE="/tmp/robot-controller-update-status.json"
# ROBOT_UPDATE_NO_STATUS=1：只查询不落状态 —— 给「只想问一句有没有新版、又不愿覆盖
# /tmp 里正在进行的升级进度」的调用方用（运维手动查、外部轮询脚本）。
# 后端自身已不再隐式跑 --check：/api/v1/system/version 只读状态文件，检测由
# POST /api/v1/system/update/check（App 显式点「检查更新」）或平台 MQTT 下发触发。
STATUS_QUIET="${ROBOT_UPDATE_NO_STATUS:-0}"
# ── 串行锁：同一时刻只允许一个升级/回滚流程（App 连点、App 与 CLI 并发都会互相破坏）──
LOCK_FILE="/tmp/robot-controller-update.lock"

# ── 编译开关：--force-compile 强制重新编译所有 .so ──
_FORCE_COMPILE=false

# ── ROS2 工作区（sbRosPackage）：随主包一起 OTA，与主包同生死 ──
#     包名与「需要 Cython 保护的纯 Python 包」两份清单与 deploy/ros2/remote_update_ros.py
#     保持一致（interface_package / lidar_tilt_correction 是 ament_cmake，编译产物不是 .py）
ROS_PKGS="interface_package sb_ros_log robot_actions robot_path_follower lidar_tilt_correction"
ROS_PY_PKGS="sb_ros_log robot_actions robot_path_follower"
# ROS2 侧的回滚备份（只备份这 5 个包的 src/install，见 _ros_backup）
ROS_WS_BACKUP_DIR="/opt/robot-controller-ros-backup"
ROS_BUILD_LOG="/tmp/robot-controller-ros-build.log"
ROS_VERIFY_LOG="/tmp/robot-controller-ros-verify.log"
# 构建/验证环境：顺序（humble → hl_ws → ws_livox → ros_ws）与 remote_update_ros.py 一致 ——
# lidar_tilt_correction 依赖 ws_livox 的 livox_ros_driver2，不 source 会在 find_package 阶段失败。
# ros_ws 必须排在最后（也是本工作区自身）：5 个包装进 install/<pkg>/lib/python3.10/site-packages，
# 只有 source 了 install/setup.bash 才会进 PYTHONPATH —— 少了它，第 4 步的 import 冒烟必然
# ModuleNotFoundError，于是每台车都在"编译成功、验证失败"上回滚（与 remote_update_ros.py 的
# _ENV 对照可见：那边一直带着这一句，所以那边的 IMPORT_OK 是真的过）。
# 逐个 `|| true`：装 ROS 前/缺某个工作区的机器上，source 失败不能把脚本带走（本文件是 set -e）。
# ros_ws 位置 2026-10-14 迁出数据面：新 = ~/ros_ws（与 ~/hl_ws、~/ws_livox 同级，程序面），
# 旧 = ~/sb/v2.0/ros_ws（数据面，卸载要保留 data/maps/logs，不该混放）。两句都留：
# 存量车由 _migrate_ros_ws_legacy 搬迁，搬迁失败/未搬的机器仍能靠旧路径构建。
_ROS_ENV="source /opt/ros/humble/setup.bash 2>/dev/null || true; source ~/hl_ws/install/setup.bash 2>/dev/null || true; source ~/ws_livox/install/setup.bash 2>/dev/null || true; source ~/ros_ws/install/setup.bash 2>/dev/null || true; source ~/sb/v2.0/ros_ws/install/setup.bash 2>/dev/null || true;"

RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
NC='\033[0m'

log_info()    { echo -e "[${CYAN}INFO${NC}]    $1"; }
log_success() { echo -e "[${GREEN}SUCCESS${NC}] $1"; }
log_warning() { echo -e "[${YELLOW}WARNING${NC}] $1"; }
log_error()   { echo -e "[${RED}ERROR${NC}]   $1"; }

_write_status() {
    # quiet 模式只查询不落状态（见 STATUS_QUIET 注释）
    if [ "$STATUS_QUIET" = "1" ]; then
        return 0
    fi
    local status="$1"
    local message="${2:-}"
    echo "{\"status\":\"$status\",\"message\":\"$message\",\"time\":\"$(date -Iseconds)\"}" > "$STATUS_FILE"
}

# ── 升级地址兜底：env 未配置时读后端 config.yaml 的同名键 ──
#     否则会出现「后端 config.yaml 配了地址、脚本却报 no-api」的两套来源矛盾
if [ -z "$UPGRADE_API_URL" ] && [ -f "$INSTALL_DIR/config/config.yaml" ]; then
    UPGRADE_API_URL=$(python3 - "$INSTALL_DIR/config/config.yaml" <<'PYCFG'
import re, sys
try:
    text = open(sys.argv[1], encoding="utf-8", errors="replace").read()
except Exception:
    print(""); raise SystemExit
m = re.search(r"(?m)^\s*app_upgrade_api_url\s*:\s*(.*)$", text)
# 去掉行内 YAML 注释后再剥引号，否则 `"http://…"  # 说明` 会把注释当 URL 的一部分
val = (m.group(1).split("#", 1)[0] if m else "").strip()
if len(val) >= 2 and val[0] == val[-1] and val[0] in "\"'":
    val = val[1:-1]
print(val.strip())
PYCFG
)
    if [ -n "$UPGRADE_API_URL" ]; then
        log_info "升级地址取自 config/config.yaml"
    fi
fi

# ── 读取当前版本 ──
get_current_version() {
    # tr -d '\r'：VERSION 可能带 Windows CRLF，去掉 \r 避免版本比较失败
    if [ -f "$INSTALL_DIR/VERSION" ]; then
        tr -d '\r' < "$INSTALL_DIR/VERSION"
    elif [ -f "$VERSION_FILE" ]; then
        tr -d '\r' < "$VERSION_FILE"
    else
        echo "unknown"
    fi
}

# ── 向升级服务器查询版本 ──
check_update() {
    local current_ver
    current_ver=$(get_current_version)
    log_info "当前版本: $current_ver"

    # TMP_DIR 必须先建：/tmp 重启即清、apply_update 结束时也会 rm -rf，
    # 而下面要把响应写进 $TMP_DIR/.last_check_response.json（供 --apply 复用下载地址）。
    # 目录不存在时重定向失败会被 `set -e` 直接判为脚本出错 —— 表现为「版本检查失败」。
    mkdir -p "$TMP_DIR"

    if [ -z "$UPGRADE_API_URL" ]; then
        _write_status "no-api" "未配置升级服务器地址 (ROBOT_UPGRADE_API_URL)"
        log_warning "未配置升级服务器地址，请设置 ROBOT_UPGRADE_API_URL"
        echo "---"
        echo "current_version=$current_ver"
        echo "update_available=false"
        echo "error=no_api_url"
        return
    fi

    # URL 编码参数
    local encoded_device encoded_app encoded_ver
    encoded_device=$(python3 -c "import urllib.parse; print(urllib.parse.quote('${DEVICE_ID}'))" 2>/dev/null || echo "${DEVICE_ID}")
    encoded_app=$(python3 -c "import urllib.parse; print(urllib.parse.quote('${APP_NAME}'))" 2>/dev/null || echo "${APP_NAME}")
    encoded_ver=$(python3 -c "import urllib.parse; print(urllib.parse.quote('${current_ver}'))" 2>/dev/null || echo "${current_ver}")

    local request_url="${UPGRADE_API_URL}?device_id=${encoded_device}&app_name=${encoded_app}&app_version=${encoded_ver}"
    log_info "查询升级服务器: $request_url"

    # 调用 API
    local http_code response
    response=$(curl -s -w "\n%{http_code}" --connect-timeout 10 --max-time 15 "$request_url" 2>/dev/null || true)
    http_code=$(echo "$response" | tail -1)
    response=$(echo "$response" | sed '$d')

    if [ "$http_code" != "200" ]; then
        _write_status "api-error" "服务器返回 HTTP $http_code"
        log_warning "服务器返回 HTTP $http_code"
        echo "---"
        echo "current_version=$current_ver"
        echo "update_available=false"
        echo "error=http_${http_code}"
        return
    fi

    # 解析 JSON 响应
    local update_available remote_version download_url changelog force_update
    update_available=$(echo "$response" | python3 -c "import sys,json; d=json.load(sys.stdin); print(str(d.get('update_available',False)).lower())" 2>/dev/null || echo "false")
    remote_version=$(echo "$response" | python3 -c "import sys,json; d=json.load(sys.stdin); print(d.get('version',''))" 2>/dev/null || echo "")
    download_url=$(echo "$response" | python3 -c "import sys,json; d=json.load(sys.stdin); print(d.get('download_url',''))" 2>/dev/null || echo "")
    changelog=$(echo "$response" | python3 -c "import sys,json; d=json.load(sys.stdin); print(d.get('changelog',''))" 2>/dev/null || echo "")
    force_update=$(echo "$response" | python3 -c "import sys,json; d=json.load(sys.stdin); print(str(d.get('force_update',False)).lower())" 2>/dev/null || echo "false")

    # 把响应信息写入临时文件，供 --apply 使用
    echo "$response" > "$TMP_DIR/.last_check_response.json"

    if [ "$update_available" = "true" ] && [ -n "$remote_version" ]; then
        _write_status "update-available" "发现新版本: $remote_version"
        log_info "远程版本: $remote_version"
        [ -n "$changelog" ] && log_info "更新说明: $changelog"
        [ -n "$download_url" ] && log_info "下载地址: $download_url"
        echo "---"
        echo "current_version=$current_ver"
        echo "remote_version=$remote_version"
        echo "update_available=true"
        echo "download_url=$download_url"
        echo "changelog=$changelog"
        echo "force_update=$force_update"
    else
        _write_status "up-to-date" "已是最新版本"
        log_success "已是最新版本: $current_ver"
        echo "---"
        echo "current_version=$current_ver"
        echo "remote_version=$current_ver"
        echo "update_available=false"
    fi
}

# ── 从上次 --check 的响应缓存读下载地址 ──
_cached_download_url() {
    if [ -f "$TMP_DIR/.last_check_response.json" ]; then
        python3 -c "
import json
with open('$TMP_DIR/.last_check_response.json') as f:
    d = json.load(f)
print(d.get('download_url', ''))
" 2>/dev/null || echo ""
    fi
}

# ── 应用更新（下载 tar.gz → 解压 → 替换）──
apply_update() {
    local old_version
    old_version=$(get_current_version)

    # ── 串行锁：App 连点、App 与 CLI 并发时，后到的流程直接退出（并发替换 + 重启会互相破坏）──
    exec 9>"$LOCK_FILE"
    if ! flock -n 9; then
        _write_status "error" "已有升级任务在执行，请稍后再试"
        log_error "已有升级任务在执行（锁 $LOCK_FILE），本次退出"
        return 1
    fi

    # 优先使用命令行参数或环境变量指定的下载 URL
    local download_url="${1:-}"
    if [ -z "$download_url" ]; then
        # 从上次检查的响应中读取
        download_url=$(_cached_download_url)
    fi
    if [ -z "$download_url" ] && [ -n "$UPGRADE_API_URL" ]; then
        # 缓存丢失（重启 / 清理过 /tmp）时补一次 --check，避免直接落「缺少下载链接」
        log_info "无下载链接缓存，先向升级服务器检查一次"
        check_update >/dev/null 2>&1 || true
        download_url=$(_cached_download_url)
    fi

    if [ -z "$download_url" ]; then
        _write_status "error" "缺少下载链接，请先执行 --check 检查更新"
        log_error "缺少下载链接，请先执行 --check 检查更新"
        echo "---"
        echo "old_version=$old_version"
        echo "new_version="
        echo "error=no_download_url"
        return 1
    fi

    # 状态口径（05 机器版本页 / RobotUpgradeActivity 只认 updating/done/error）：
    # 升级途中的各阶段统一写 `updating`，阶段明细放在 message 里
    _write_status "updating" "正在下载更新包..."
    log_info "下载更新包: $download_url"

    rm -rf "$TMP_DIR"
    mkdir -p "$TMP_DIR"

    if [[ "$download_url" == file://* ]]; then
        # 本地文件模式（remote_update.py 已上传的包）
        local local_path="${download_url#file://}"
        if [ ! -f "$local_path" ]; then
            _write_status "error" "本地包不存在: $local_path"
            log_error "本地包不存在: $local_path"
            return 1
        fi
        cp "$local_path" "$TMP_DIR/update.tar.gz"
        # 尝试复制同目录的校验文件
        cp "${local_path}.sha256" "$TMP_DIR/update.tar.gz.sha256" 2>/dev/null || true
        cp "${local_path}.sig" "$TMP_DIR/update.tar.gz.sig" 2>/dev/null || true
    else
        # HTTP 模式：下包要十几秒~几十秒，期间状态一直停在「正在下载更新包…」，App 进度条
        # 看着像卡死。进度按「已下载字节 / 总字节」算 —— 不能用 wget 的 dot 进度：它把输出
        # 重定向到文件时**只在结束时刷一行**（实测 8MB 全程只出现一条 `100%`），逐秒采样
        # 一律抓空。总字节优先取调用方给的 ROBOT_OTA_PKG_SIZE（平台 /upgrade 回包的
        # packageSize），没有才退回解析 wget 首行的 Length（故这里强制 LC_ALL=C 固定文案）。
        LC_ALL=C wget --progress=dot:giga -O "$TMP_DIR/update.tar.gz" --timeout=60 "$download_url" \
            2>"$TMP_DIR/.download.progress" &
        dl_pid=$!
        dl_total="${ROBOT_OTA_PKG_SIZE:-}"
        while kill -0 "$dl_pid" 2>/dev/null; do
            if [ -z "$dl_total" ] || [ "$dl_total" -le 0 ]; then
                dl_total=$(grep -aoE 'Length: *[0-9]+' "$TMP_DIR/.download.progress" 2>/dev/null | grep -oE '[0-9]+$' | tail -n 1)
            fi
            if [ -n "$dl_total" ] && [ "$dl_total" -gt 0 ]; then
                dl_now=$(stat -c %s "$TMP_DIR/update.tar.gz" 2>/dev/null || echo 0)
                _write_status "updating" "正在下载更新包... $(( dl_now * 100 / dl_total ))%"
            else
                _write_status "updating" "正在下载更新包..."
            fi
            sleep 1
        done
        if ! wait "$dl_pid"; then
            _write_status "error" "下载失败"
            log_error "下载失败: $download_url"
            rm -rf "$TMP_DIR"
            return 1
        fi
    fi
    log_success "下载完成 (size=$(du -h "$TMP_DIR/update.tar.gz" | cut -f1))"

    # ── 下载校验文件并验证 ──
    _write_status "updating" "正在校验更新包..."
    if [[ "$download_url" != file://* ]]; then
        # HTTP 模式：下载校验文件。⚠️ wget -O 在 404 时**仍会留下空文件**，而平台票据直链
        # （`.../download?ticket=xxx`）下面根本没有 .sha256 / .sig —— 空的 .sig 会被
        # _verify_signature 当成「有签名」而跑 openssl，进而报「Error reading signature file」
        # 把整次升级判失败（2026-09-24 实车踩到）。故空文件一律当没下到，删掉。
        wget -q -O "$TMP_DIR/update.tar.gz.sha256" --timeout=30 "${download_url}.sha256" 2>/dev/null || true
        wget -q -O "$TMP_DIR/update.tar.gz.sig" --timeout=30 "${download_url}.sig" 2>/dev/null || true
        [ -s "$TMP_DIR/update.tar.gz.sha256" ] || rm -f "$TMP_DIR/update.tar.gz.sha256"
        [ -s "$TMP_DIR/update.tar.gz.sig" ] || rm -f "$TMP_DIR/update.tar.gz.sig"
    fi

    # 签名验证（优先，防伪造）
    if ! _verify_signature "$TMP_DIR"; then
        _write_status "error" "签名验证失败，更新包可能被篡改"
        log_error "签名验证失败，更新包可能被篡改"
        rm -rf "$TMP_DIR"
        return 1
    fi
    log_success "签名验证通过"

    _write_status "updating" "正在解压..."
    # 内嵌工作区载荷让包体涨到几百 MB：先确认暂存盘放得下「压缩包 + 解出一份」，
    # 否则 tar 写到一半磁盘满，现场只看到一句「解压失败」，还留下一地半截文件。
    _pkg_mb=$(du -m "$TMP_DIR/update.tar.gz" 2>/dev/null | cut -f1 || true)
    _free_mb=$(df -Pm "$TMP_DIR" 2>/dev/null | awk 'NR==2{print $4}' || true)
    if [ -n "$_pkg_mb" ] && [ -n "$_free_mb" ] && [ "$_free_mb" -lt $(( _pkg_mb * 2 + 200 )) ]; then
        _write_status "error" "暂存目录空间不足，已取消升级"
        log_error "解析包需要约 $(( _pkg_mb * 2 + 200 ))MB，$TMP_DIR 仅剩 ${_free_mb}MB"
        rm -rf "$TMP_DIR"
        return 1
    fi
    tar -xzf "$TMP_DIR/update.tar.gz" -C "$TMP_DIR" || {
        _write_status "error" "解压失败"
        log_error "解压失败"
        return 1
    }
    log_success "解压完成"

    # 包已完整解出，压缩包不再使用：内嵌工作区载荷（几百 MB）会让 TMP_DIR 占用翻倍，
    # 车机 /tmp 常与根分区同盘，先删掉腾出空间，免得后面落位时写满磁盘。
    rm -f "$TMP_DIR/update.tar.gz"

    # ── 内嵌工作区载荷：与 robot-controller/ 同级（build.py 打在 OTA 包根级）──
    #     老包 / --no-ws-payload 打的包没有这个成员 → 变量留空，5.4 段整体 no-op。
    if [ -f "$TMP_DIR/$WS_PAYLOAD_MEMBER" ]; then
        EMBEDDED_WS_PAYLOAD="$TMP_DIR/$WS_PAYLOAD_MEMBER"
        log_info "包内工作区载荷: $WS_PAYLOAD_MEMBER（$(du -h "$EMBEDDED_WS_PAYLOAD" | cut -f1)）"
    fi

    # 查找解压后的顶层目录
    local src_dir
    src_dir=$(_find_src_dir "$TMP_DIR")
    log_info "源码目录: $src_dir"

    # ── 1. 包完整性校验（含 MANIFEST 文件级校验）──
    log_info "校验更新包完整性..."
    if ! _validate_package "$src_dir"; then
        _write_status "error" "更新包结构不完整，已取消升级"
        log_error "更新包结构不完整，已取消升级"
        rm -rf "$TMP_DIR"
        return 1
    fi
    log_success "更新包结构校验通过"

    if ! _verify_manifest "$src_dir"; then
        _write_status "error" "文件完整性校验失败，已取消升级"
        log_error "文件完整性校验失败，已取消升级"
        rm -rf "$TMP_DIR"
        return 1
    fi

    # ── 2. 备份 ──
    #     首次部署：INSTALL_DIR 不存在 → 跳过备份，直接创建父目录
    #     已有安装：完整备份到 BACKUP_DIR（用于后续失败回滚）
    _is_first_install=false
    if [ -d "$INSTALL_DIR" ]; then
        log_info "备份当前安装到 $BACKUP_DIR"
        rm -rf "$BACKUP_DIR"
        cp -a "$INSTALL_DIR" "$BACKUP_DIR"
    else
        _is_first_install=true
        log_warning "未发现旧版本安装 ($INSTALL_DIR) → 首次部署模式，跳过备份"
        mkdir -p "$INSTALL_DIR"
    fi
    # 内嵌工作区备份不跨升级复用：本次没落位载荷（老包 / 包内无工作区成品）时，
    # 留着上次的 .dest 会让 _rollback 把上一版的 install 盖回来。
    rm -rf "$HL_WS_BACKUP_DIR" "$LIVOX_WS_BACKUP_DIR"

    # ── 3. 替换文件：
    #     前置：目标机器未安装 rsync 时 → 自动 apt 安装；仍失败再回退 cp 模式
    #     (a) 先全量同步新包（不排除持久化目录，首次部署能带上默认配置）
    #     (b) 若有旧备份（非首次部署），再把备份里的持久化目录覆盖回来，保证用户原配置/数据/日志/地图/签名密钥不丢
    if ! command -v rsync >/dev/null 2>&1; then
        log_warning "目标机器未安装 rsync，尝试通过 apt-get 安装..."
        if command -v apt-get >/dev/null 2>&1; then
            export DEBIAN_FRONTEND=noninteractive
            if apt-get update -qq 2>/dev/null && apt-get install -y -qq rsync >/dev/null 2>&1; then
                log_success "apt-get 已安装 rsync"
            else
                log_warning "apt-get 安装 rsync 失败，回退为 cp 模式"
            fi
        else
            log_warning "无 apt-get，回退为 cp 模式"
        fi
    fi
    log_info "同步新文件（全量，含默认配置文件与 systemd service 模板）..."
    if command -v rsync >/dev/null 2>&1; then
        rsync -a --delete \
            --exclude='__pycache__/' --exclude='*.pyc' \
            --exclude='*.c' --exclude='.cython-cache/' \
            "$src_dir/" "$INSTALL_DIR/"
    else
        if $_is_first_install; then
            cp -a "$src_dir/." "$INSTALL_DIR/"
        else
            local _stash="$TMP_DIR/.preserve"
            rm -rf "$_stash" && mkdir -p "$_stash"
            # 搬移失败必须中止：下面紧跟着 `rm -rf "$INSTALL_DIR"/*`，若 mv 的失败被吞掉
            # （跨分区复制中断 / 目录被占用 / 权限不足），data/logs/maps/config/signing
            # 会被连根删除且 _stash 里没有副本，不可恢复。
            for d in data logs maps config deploy/signing; do
                [ -e "$INSTALL_DIR/$d" ] || continue
                if ! mkdir -p "$_stash/$(dirname "$d")" || ! mv "$INSTALL_DIR/$d" "$_stash/$d"; then
                    _write_status "error" "持久化目录搬移失败，已中止升级（未删除任何文件）"
                    log_error "持久化目录搬移失败: $INSTALL_DIR/$d -> $_stash/$d，已中止升级"
                    return 1
                fi
            done
            rm -rf "$INSTALL_DIR"/*
            cp -a "$src_dir/." "$INSTALL_DIR/"
            for d in data logs maps config deploy/signing; do
                if [ -e "$_stash/$d" ]; then
                    mkdir -p "$INSTALL_DIR/$(dirname "$d")"
                    rm -rf "$INSTALL_DIR/$d"
                    mv "$_stash/$d" "$INSTALL_DIR/$d"
                fi
            done
            rm -rf "$_stash"
        fi
    fi
    # (b) 恢复旧安装的持久化目录（优先级最高，覆盖新包的默认配置）
    if [ -d "$BACKUP_DIR" ]; then
        log_info "恢复旧安装持久化目录: data/logs/maps/config/deploy/signing"
        for d in data logs maps config deploy/signing; do
            if [ -e "$BACKUP_DIR/$d" ]; then
                mkdir -p "$INSTALL_DIR/$(dirname "$d")"
                # 旧目录覆盖新目录：先删新的再 cp -a
                [ -e "$INSTALL_DIR/$d" ] && rm -rf "$INSTALL_DIR/$d"
                cp -a "$BACKUP_DIR/$d" "$INSTALL_DIR/$d"
            fi
        done
    fi
    # (b2) 机型 profile 是**随包分发**的内容，不是现场配置：build.py 的 firmware_manifest
    #      白名单（read_supported_models）就是 config/models/*.yaml，包内整目录带上。
    #      被 (b) 的旧 config/ 整目录覆盖的后果不是"空转"而是**升级失败**：新版
    #      sbRos/config/models.py 把 defaults 段列为机型 profile 必填键（少写/多写都报错），
    #      新代码 + 旧 profile 会在导入期 resolve_model 抛异常 → 后端起不来 → 健康检查
    #      失败回滚，机型 profile 永远上不了车。故这里把包内这一份盖回去。
    #      config.yaml（device_id / lidar_ip / 平台凭据等现场值）仍按 (b) 保留。
    if [ -d "$BACKUP_DIR/config" ] && [ -d "$src_dir/config/models" ]; then
        rm -rf "$INSTALL_DIR/config/models"
        cp -a "$src_dir/config/models" "$INSTALL_DIR/config/models"
        log_info "机型 profile 以包内版本为准: config/models/（config.yaml 等现场值仍保留）"
    fi
    chmod +x "$INSTALL_DIR/start.sh" "$INSTALL_DIR/stop.sh" 2>/dev/null || true
    # ── 每次部署都做必要初始化（不绑定首次部署，只要缺失就补齐）──
    _ensure_runtime_essentials "$INSTALL_DIR" "$src_dir"

    local new_version
    if [ -f "$INSTALL_DIR/VERSION" ]; then
        new_version=$(cat "$INSTALL_DIR/VERSION")
    else
        new_version="unknown"
    fi
    log_success "文件替换完成: $old_version → $new_version"

    # ── 3.5 增量编译缓存：从备份恢复旧 .so（跳过未变更模块的重新编译）──
    #     二进制包（包内自带预编 .so）必须跳过这一段：包里没有 .py，cython_build 会判
    #     「无源码，用现有 .so」而不重编，若这里先拿备份里的旧 .so 覆盖，结果就是版本号
    #     更新了、代码还是旧的，且健康检查照样通过（静默错版）。包内 .so 由 rsync 铺好，
    #     --delete 也已清掉包内不再存在的旧 .so。
    if [ -n "$(find "$src_dir" -name '*.cpython-*.so' -print -quit 2>/dev/null)" ]; then
        log_info "包内自带预编译 .so（二进制包）→ 跳过旧 .so 恢复"
    elif [ -d "$BACKUP_DIR" ]; then
        local so_restored=0
        for so_file in $(find "$BACKUP_DIR" -name '*.cpython-*.so' 2>/dev/null); do
            rel="${so_file#$BACKUP_DIR/}"
            dest="$INSTALL_DIR/$rel"
            mkdir -p "$(dirname "$dest")"
            cp "$so_file" "$dest"
            so_restored=$((so_restored + 1))
        done
        log_info "增量编译缓存: 恢复 $so_restored 个 .so 文件"
    fi

    # ── 5.4 外部 ROS 工作区落位（hl_ws / ws_livox）──
    #     必须排在第 5.5 段之前 —— 5.5 的 colcon build 里 lidar_tilt_correction 依赖
    #     ws_livox 的 livox_ros_driver2，工作区不在就 build 失败。
    #     常规来源只有包内嵌这一条（平台 OTA 与 .run 承载同一个 tar.gz）：
    #       · EMBEDDED_WS_PAYLOAD → 整份覆盖 hl_ws 里载荷带了的成员，
    #         并整份覆盖 ws_livox/install（现场标定值从备份回填，见 _apply_hl_ws_payload）；
    #         例外：**首次安装**且载荷带 ws_livox/build/（整工作区布局，install 里的软链
    #         指向 build/）时，改走整工作区落位 —— 只拷 install 会全断，colcon 必失败
    #         （2026-10-25 裸板实测）。prebuild_so.py 出的 install 成品（tar czhf 解引用过
    #         软链、不带 build/）不走这条例外，正常覆盖。
    #         该路径对「现场已有 hl_ws 但 install/ 软链悬空」的情况同样会改铺（见
    #         _ensure_external_workspaces），否则新装的 hl_ws 会被原样保留、建图起不来。
    #     包内没有该成员 → 整段 no-op，行为与升级前一致。
    if [ -n "$EMBEDDED_WS_PAYLOAD" ]; then
        # OTA overwrites hl_ws. Lightning/odom_offset are long-running and may
        # live outside the service cgroup, so stop them explicitly before the
        # workspace changes to avoid a successful update that still runs old
        # binaries or loses localization.
        log_info "停掉将被 OTA 覆盖的 hl_ws 定位/里程计进程..."
        pkill -TERM -f \
            'hl_ws/install/lightning/lib/lightning/run_(loc|slam)_online|boustrophedon_navigation.*odom_offset' \
            2>/dev/null || true
        for _i in $(seq 1 5); do
            pgrep -f \
                'hl_ws/install/lightning/lib/lightning/run_(loc|slam)_online|boustrophedon_navigation.*odom_offset' \
                >/dev/null 2>&1 || break
            sleep 1
        done
        pkill -KILL -f \
            'hl_ws/install/lightning/lib/lightning/run_(loc|slam)_online|boustrophedon_navigation.*odom_offset' \
            2>/dev/null || true

        # 落位前的空间预检：解出的载荷在 $TMP_DIR，备份在 /opt，覆盖落点在 /home
        if ! _check_payload_space "$EMBEDDED_WS_PAYLOAD" "$TMP_DIR" /opt /home; then
            log_error "工作区载荷落位空间不足，取消本次升级（避免写满磁盘留下半新半旧工作区）"
            _fail_status "工作区载荷落位空间不足"
            _rollback
            return 1
        fi
        if $_is_first_install && _payload_has_ws_build "$EMBEDDED_WS_PAYLOAD" ws_livox; then
            log_info "首次安装 + 整工作区载荷（含 ws_livox/build）→ 整工作区铺底"
            if ! _ensure_external_workspaces "$EMBEDDED_WS_PAYLOAD"; then
                log_error "包内工作区载荷落位失败，按失败处理"
                _fail_status "包内工作区载荷落位失败"
                _rollback
                return 1
            fi
        elif ! _apply_hl_ws_payload "$EMBEDDED_WS_PAYLOAD"; then
            log_error "包内工作区载荷落位失败，按失败处理"
            _fail_status "包内工作区载荷落位失败"
            _rollback
            return 1
        fi
    fi

    # ── 5.4a 雷达型号文件补缺（launch / config）──
    #     包内 deploy/livox/<型号>/ 是**型号数据文件**（不是工作区成品，故 OTA 包也带），
    #     只补 ~/ws_livox 里缺失的那一份、绝不覆盖现场 config json 里的 IP/外参；
    #     失败只告警，不阻断升级（见 _ensure_livox_models）。
    _ensure_livox_models

    # ── 5.4a-2 lightning 定位配置迁到程序面现场配置（见 _ensure_lightning_yaml）──
    #     配置真源在 $INSTALL_DIR/config/lightning.yaml（与 config.yaml 同目录，随 (b) 一起
    #     被现场值保留）；老车旧 src 里的现场值在这里做一次性迁移并留 *.bak-<ts>。
    #     只补缺、不覆盖，失败只告警不阻断升级。
    _ensure_lightning_yaml

    # ── 5.4b 系统库补全（apt，联网）──
    #     工作区成品（hl_ws / ws_livox / usr-local）还链着一批系统库：PCL 1.12 / OpenCV 4.5d
    #     / glog / gflags / TBB / yaml-cpp 等，不归我们分发，裸板上没有 → 会在 5.5 的
    #     colcon build 或节点启动阶段才炸「error while loading shared libraries」。
    #     幂等：全都在就不联网；脚本末尾还会对成品跑 ldd 复核，必需库仍缺则判失败。
    #     排在工作区落位之后：复核要查成品。
    if [ -f "$INSTALL_DIR/deploy/installer/install_sysdeps.sh" ]; then
        _write_status "updating" "正在补齐系统库..."
        if ! bash "$INSTALL_DIR/deploy/installer/install_sysdeps.sh"; then
            log_error "系统库缺失且无法补齐，按失败处理（否则服务起不来）"
            _fail_status "系统库缺失"
            _rollback
            return 1
        fi
    else
        log_warning "未找到 install_sysdeps.sh，跳过系统库补全（PCL / OpenCV 等需由镜像预置）"
    fi

    # ── 4. Cython 编译（保护核心 Python 代码）──
    #     排在 5.4b 之后：cython_build.py 的 check_dependencies() 是硬门禁 —— 缺 Cython 时
    #     它会用 pip 现场装（离线 wheel 优先），裸板若还没有 pip 就会在此 exit 1 → 回滚。
    if [ -f "$INSTALL_DIR/deploy/cython_build.py" ]; then
        _write_status "updating" "正在更新系统文件..."
        log_info "执行 Cython 编译..."
        _CYTHON_ARGS="$INSTALL_DIR"
        $_FORCE_COMPILE && _CYTHON_ARGS="$_CYTHON_ARGS --force"
        if ! python3 "$INSTALL_DIR/deploy/cython_build.py" $_CYTHON_ARGS; then
            # 编译失败 = 只能以明文 .py 运行 ⟹ 直接判失败并回滚，禁止源码落车
            log_error "Cython 编译失败，按失败处理（禁止源码形式上线）"
            _fail_status "Cython 编译失败"
            _rollback
            return 1
        fi
    else
        # 缺编译脚本 + 包内带业务 .py = 只能明文上线，必须拦下（二进制包没有 .py，不受影响）
        _leftover_py=$(find "$INSTALL_DIR/app" "$INSTALL_DIR/business" "$INSTALL_DIR/sbRosMqtt" \
            -name '*.py' ! -name '__init__.py' -print -quit 2>/dev/null || true)
        if [ -n "$_leftover_py" ]; then
            log_error "未找到 cython_build.py 且包内带明文源码（如 $_leftover_py），禁止源码形式上线"
            _write_status "error" "缺少 Cython 编译脚本，已中止"
            _rollback
            return 1
        fi
        log_info "未找到 cython_build.py（包内无源码，无需编译）"
    fi

    # ── 5. 安装 Python 依赖（离线优先）──
    #     务必排在 5.4b 之后：裸板的 pip 是 5.4b 用 apt 装出来的；若排在 5.4b 之前，
    #     install_deps.sh 里 $PIP 会退化成 `python3 -m pip` 而报 "No module named pip"，
    #     依赖全装不上（后端起不来，健康检查再回滚）。
    # 离线包自带 deploy/installer/wheels/ → pip --no-index 全程不联网；无 wheels 时回退公网。
    # 仍不因依赖失败中止更新（沿用原有容错），但失败会打进日志，不再被静默吞掉。
    if [ -f "$INSTALL_DIR/deploy/installer/install_deps.sh" ]; then
        log_info "更新 Python 依赖（离线优先）..."
        bash "$INSTALL_DIR/deploy/installer/install_deps.sh" "$INSTALL_DIR" || true
    elif [ -f "$INSTALL_DIR/requirements.txt" ]; then
        log_info "更新 Python 依赖..."
        pip install -r "$INSTALL_DIR/requirements.txt" -q 2>&1 | tail -1 || true
    fi

    # ── 5.5 ROS2 工作区（sbRosPackage）──
    #     与主包同生死：colcon build / 源码保护 / 残留扫描任一失败 → 恢复 ROS2 备份 +
    #     主包回滚，不允许出现「后端新、ROS 旧」或「新 ROS + 旧后端」的错配。
    #     必须在重启服务之前完成：重启会拉起 start.sh，届时就要用新的编译产物。
    # —— 新版依赖已装，使用 Common 通用迁移器补齐 config/env 新增键 ——
    # 只增不改：现场端口、设备号、IP、串口、平台凭据等已有值保持不变。
    _write_status "updating" "正在迁移现场配置参数..."
    if ! _migrate_ota_parameters "$src_dir" "$INSTALL_DIR"; then
        log_error "必需配置迁移失败，按失败处理"
        _fail_status "配置迁移失败"
        _rollback
        return 1
    fi

    if ! _deploy_ros_workspace; then
        log_error "ROS2 工作区更新失败，按失败处理"
        _fail_status "ROS2 工作区更新失败"
        _rollback
        return 1
    fi

    # ── 6. 重启服务 ──
    # 2026-08-24: 输出 service_restarted=yes/service_started=yes 供 remote_update.py
    # 判断重启是否真正发生；restart 失败不再被健康检查(打到旧服务)掩盖。
    _write_status "updating" "正在重启服务..."
    if systemctl is-active --quiet robot-controller 2>/dev/null; then
        # 重启前的进程号：健康检查只比版本号，同版本重发（App 实测出现过 2.0.175 → 2.0.175）
        # 时旧进程仍在跑、版本号相同 → 判定通过，而新 .so 一个字节没加载。留个「进程换没换」
        # 的硬证据，见下面第 6 段末尾的断言。
        local _pid_before _pid_after
        _pid_before=$(systemctl show robot-controller -p MainPID --value 2>/dev/null || echo "")

        log_info "重启 robot-controller 服务..."
        if systemctl restart robot-controller; then
            echo "service_restarted=yes"
            log_success "服务已重启"
        else
            # 重启失败不能接着跑健康检查：健康检查只比版本号，旧进程还在跑就会「通过」，
            # 于是落 done 而代码没换。按失败处理并回滚，让调用方拿到真话。
            echo "service_restarted=no"
            _fail_status "服务重启失败"
            log_error "systemctl restart robot-controller 失败，按失败处理"
            _rollback
            return 1
        fi

        # ── 6. 健康检查（校验新版本号）──
        log_info "等待服务启动并进行健康检查..."
        if _health_check "$new_version"; then
            # 进程号必须已变：版本号相同无法区分「新代码已加载」与「旧进程仍在跑」，
            # systemd 没换进程就等于新 .so 根本没生效（同版本重发时这是唯一判据）。
            _pid_after=$(systemctl show robot-controller -p MainPID --value 2>/dev/null || echo "")
            if [ -n "$_pid_before" ] && [ "$_pid_before" != "0" ] && [ "$_pid_before" = "$_pid_after" ]; then
                _fail_status "服务未真正重启（PID 未变化）"
                log_error "服务重启后 MainPID 未变化（$_pid_before）—— 新代码未被加载，按失败处理"
                _rollback
                return 1
            fi
            _done_status
            # 清理备份
            rm -rf "$BACKUP_DIR"
        else
            _fail_status "健康检查失败"
            log_error "❌ 健康检查失败，按失败处理（有备份则回滚）"
            _rollback
            return 1
        fi
    else
        log_info "服务未运行，尝试启动..."
        # 捕获 stderr 输出（之前被 2>/dev/null 吞导致无法定位 systemd 启动失败根因）
        # 必须写成 `&& rc=0 || rc=$?`：本脚本是 set -e，而 `x=$(失败的命令)` 这种
        # 「赋值语句的值来自命令替换」的写法，其退出码就是被替换命令的退出码 ——
        # systemctl start 失败时脚本会在赋值这一行**立刻退出**，下面的 rc 判断、
        # _write_status error、_rollback 全都执行不到：车机停在「文件是新的、服务没起来」，
        # 状态文件还留着 updating，App 侧永远转「正在更新」。这与 R3 的修复是同一处。
        _start_out=$(systemctl start robot-controller 2>&1) && _start_rc=0 || _start_rc=$?
        if [ $_start_rc -eq 0 ]; then
            echo "service_started=yes"
            # ── 健康检查（校验新版本号）──
            log_info "等待服务启动并进行健康检查..."
            if _health_check "$new_version"; then
                _done_status
                rm -rf "$BACKUP_DIR"
            else
                # 失败一律回滚，与「服务在跑」分支口径一致：只写 error 不回滚，车机会停在
                # 「文件是新的、服务起不来」这种最难受的状态（首次安装无备份时 _rollback
                # 自己会 no-op，不会把机器弄得更糟）。
                _fail_status "健康检查失败"
                log_error "服务启动成功但健康检查未通过，按失败处理"
                _rollback
                return 1
            fi
        else
            [ -n "$_start_out" ] && log_error "systemctl start 失败输出: $_start_out"
            _fail_status "服务启动失败"
            log_error "服务启动失败（$old_version → $new_version），按失败处理"
            _rollback
            return 1
        fi
    fi

    # ── 7. WiFi 热点（AP）+ 互联网共享 ──
    # 放在「升级成功」之后（上面两条失败路径都已 return 1 回滚，走不到这里），理由：
    # 热点是 NetworkManager 连接，与本次升级的版本文件/备份无关，回滚也不会把它带回旧状态
    # —— 若在回滚前改网络，就会留下「版本退回去了、网络却变了」这种两边对不上的现场。
    # 幂等：重跑不抖断已开的热点（net_ap.sh 自己比对参数，无变更不 down/up），
    # 故每次 OTA 都跑，让热点参数随包下发到全车队。net_ap.sh 同时建/更新 wlan1 的现场
    # WiFi 上行连接（默认连 禾伦_5G，随包下发；热点与现场 WiFi 并存 AP+STA），并把
    # 出网优先级定为「现场 WiFi 主上行 / 4G usb0 兜底」（见 net_ap.sh 头部「出网优先级」）。
    # 不硬失败：热点配不上不该判升级失败（用户要的是版本更新），只在日志里留话。
    log_step "WiFi 热点（AP）"
    if [ ! -f "$INSTALL_DIR/deploy/net_ap.sh" ]; then
        log_warning "未找到 deploy/net_ap.sh，跳过热点配置"
    elif [ ! -e /sys/class/net/wlan0 ]; then
        log_warning "本机无 wlan0，跳过热点配置"
    elif bash "$INSTALL_DIR/deploy/net_ap.sh"; then
        log_success "热点已就绪（客户端访问 http://192.168.90.1:8000；现场 WiFi 上行见上方日志）"
    else
        log_warning "热点配置失败（不影响本次升级），可稍后手动执行: sudo bash $INSTALL_DIR/deploy/net_ap.sh"
    fi

    # ── 7b. 雷达网口静态地址 ──
    # 与 §7 同属「NetworkManager 连接」类系统动作，同样放在升级成功之后（失败路径都已 return 1，
    # 走不到这里）。把雷达所在的物理有线网口配成车机侧静态地址（默认 192.168.3.50/24，无网关、
    # never-default），使车机与雷达（默认 192.168.3.135）同网段通信 —— 这一步此前只存在于
    # **镜像/产线**，缺它现场就报「雷达网络：eth0 已连通，但没有雷达网段地址」→ 雷达驱动绑定
    # host_ip 失败 → 无点云 → 定位起不来（2026-10-14 在 192.168.90.1 实测），故随包下发到全车队。
    # 幂等：重跑不抖动（net_lidar.sh 自己比对现值，无变更不 mod / down / up）。net_lidar.sh 同时
    # 自动识别网口（本车队 eth1 / 仅 eth0 两种都有）。不硬失败：配不上不该判升级失败，只在日志留话。
    log_step "雷达网口（静态地址）"
    if [ ! -f "$INSTALL_DIR/deploy/net_lidar.sh" ]; then
        log_warning "未找到 deploy/net_lidar.sh，跳过雷达网口配置"
    elif bash "$INSTALL_DIR/deploy/net_lidar.sh"; then
        log_success "雷达网口已配置（地址见上方日志）"
    else
        log_warning "雷达网口配置失败（不影响本次升级），可稍后手动执行: sudo bash $INSTALL_DIR/deploy/net_lidar.sh"
    fi

    # ── 8. 车机 headless 化（卸图形桌面 + 切 multi-user.target）──
    # 与 §7 同属"装完即定形"的系统级动作，同样放在升级成功之后（失败路径都已 return 1，
    # 走不到这里）。触发条件二选一：
    #   · 首次安装 —— 装机阶段的一次性定形；
    #   · --settle-headless（离线一键安装包传入）—— 现场有人值守的装机动作，覆盖升级
    #     存量车时同样该定形（否则像 90 号车那样：桌面一直在，只能事后手动补跑）。
    # 平台 OTA 两者都不满足 → 不动桌面（现场可能临时接屏排障）。headless.sh 本身幂等，
    # 重复执行是 no-op。
    # 不硬失败：桌面包卸不掉（无外网 / 无 apt / 非 xubuntu 镜像）不该判安装失败 ——
    # 服务与热点都已就绪，桌面残留只是白占内存/磁盘，留话让人手动补跑即可。
    if $_is_first_install || $SETTLE_HEADLESS; then
        log_step "车机 headless 化（卸图形桌面）"
        if [ ! -f "$INSTALL_DIR/deploy/headless.sh" ]; then
            log_warning "未找到 deploy/headless.sh，跳过去桌面"
        elif bash "$INSTALL_DIR/deploy/headless.sh" -y; then
            log_success "已去桌面（默认运行级别 multi-user.target，重启后仍为 headless）"
        else
            log_warning "去桌面未完成（不影响安装），可手动执行: sudo bash $INSTALL_DIR/deploy/headless.sh -y"
        fi
    fi

    echo "---"
    echo "old_version=$old_version"
    echo "new_version=$new_version"
    rm -rf "$TMP_DIR"
}

# ═══════════════════════════════════════════════════════════
#  辅助函数 — 签名 & 清单校验
# ═══════════════════════════════════════════════════════════

# ── 签名验证（RSA，签名直接基于 tar.gz）──
_verify_signature() {
    local pkg_dir="$1"
    local pkg_file="$pkg_dir/update.tar.gz"
    local sig_file="$pkg_dir/update.tar.gz.sig"

    if [ ! -f "$PUBLIC_KEY_FILE" ]; then
        log_warning "公钥不存在 ($PUBLIC_KEY_FILE)，跳过签名验证"
        return 0
    fi
    if [ ! -f "$pkg_file" ]; then
        log_warning "无包文件，跳过签名验证"
        return 0
    fi
    # 空文件按「没有签名」处理：若只判 -f，HTTP 下包时 404 留下的空 .sig 会把这里
    # 误导向 openssl 分支并报「Error reading signature file」，挡住本应放行的哈希绑定通道。
    if [ ! -s "$sig_file" ]; then
        # 平台（MQTT 主动升级）通道按协议 09 § 完整性校验：「本册不要求数字签名，
        # 来源真实性由 HTTPS 承担」，设备侧已由 p09 校验 sha256 / size / 版本 / 机型。
        # 此处仅做**哈希绑定**放行：调用方须给出 ROBOT_OTA_PKG_SHA256 且与实收文件
        # 的 sha256 完全一致，否则仍按失败处理（本地/HTTP 通道仍要求 .sig）。
        if [ -n "${ROBOT_OTA_PKG_SHA256:-}" ]; then
            local actual_sha
            actual_sha=$(sha256sum "$pkg_file" | awk '{print $1}')
            if [ "$actual_sha" = "$ROBOT_OTA_PKG_SHA256" ]; then
                log_warning "缺少签名文件，按平台通道哈希绑定放行（sha256 与平台声明一致）"
                return 0
            fi
            log_error "缺少签名文件且 sha256 与平台声明不一致（实收 $actual_sha）"
            return 1
        fi
        log_error "缺少签名文件: $(basename "$sig_file")"
        return 1
    fi
    local verify_out
    verify_out=$(openssl dgst -sha256 -verify "$PUBLIC_KEY_FILE" -signature "$sig_file" "$pkg_file" 2>&1)
    local rc=$?
    if [ $rc -ne 0 ]; then
        log_error "签名验证失败！($verify_out)"
        return 1
    fi
    log_info "openssl: $verify_out"
    log_success "签名验证通过 (RSA)"
    return 0
}

# ── MANIFEST 文件级完整性校验 ──
_verify_manifest() {
    local dir="$1"
    if [ ! -f "$dir/MANIFEST.json" ]; then
        log_warning "无 MANIFEST.json，跳过文件级校验"
        return 0
    fi

    log_info "校验文件完整性..."
    local count
    count=$(python3 -c "
import json, hashlib, os, sys
with open('$dir/MANIFEST.json') as f:
    m = json.load(f)
ok = True
count = 0
for entry in m['files']:
    path = os.path.join('$dir', entry['path'])
    if not os.path.exists(path):
        print(f'[ERROR]   缺失: {entry[\"path\"]}', file=sys.stderr)
        ok = False
        continue
    h = hashlib.sha256()
    with open(path, 'rb') as fh:
        while True:
            chunk = fh.read(65536)
            if not chunk: break
            h.update(chunk)
    if h.hexdigest() != entry['sha256']:
        print(f'[ERROR]   哈希不匹配: {entry[\"path\"]}', file=sys.stderr)
        ok = False
    else:
        count += 1
        print(f'[OK]       {entry[\"path\"]}')
if not ok:
    sys.exit(1)
print(count)
" 2>&1) || {
        log_error "文件完整性校验失败"
        return 1
    }
    log_success "文件完整性校验通过 ($count 个文件)"
    return 0
}

# ═══════════════════════════════════════════════════════════
#  辅助函数
# ═══════════════════════════════════════════════════════════

# ── 查找解压后的源码目录（处理 tar.gz 可能有的顶层目录）──
_find_src_dir() {
    local base_dir="$1"
    local subdirs
    subdirs=$(find "$base_dir" -maxdepth 1 -mindepth 1 -type d 2>/dev/null | head -1)
    if [ -n "$subdirs" ] && [ -f "$subdirs/VERSION" ]; then
        echo "$subdirs"
    else
        echo "$base_dir"
    fi
}

# ── 校验更新包是否包含必要文件 ──
_validate_package() {
    local dir="$1"
    local missing=0

    for required_file in "main.py" "app/__init__.py" "business/__init__.py" "VERSION" "requirements.txt"; do
        if [ ! -f "$dir/$required_file" ]; then
            log_error "缺少必需文件: $required_file"
            missing=$((missing + 1))
        fi
    done

    # 检查 app/ 目录下是否有必要的子模块
    for required_dir in "app/routes"; do
        if [ ! -d "$dir/$required_dir" ]; then
            log_error "缺少必需目录: $required_dir"
            missing=$((missing + 1))
        fi
    done

    return $missing
}

# ── 健康检查：等待 HTTP 返回期望版本号 ──
# 2026-08-24: 之前只检查 HTTP 200，服务还在跑旧进程时也会通过（重启失败被掩盖）。
# 现在校验 /api/v1/system/version 返回的 version 字段 == 期望版本，确保新代码真正生效。
_health_check() {
    local expected_ver="${1:-}"
    local retries=$HEALTH_CHECK_RETRIES
    local interval=$HEALTH_CHECK_INTERVAL
    local attempt=1

    while [ $attempt -le $retries ]; do
        local body ver
        body=$(curl -sf --connect-timeout 3 --max-time 5 "$HEALTH_CHECK_URL" 2>/dev/null) || body=""
        if [ -n "$body" ]; then
            # 解析 {"version":"..."} 字段
            ver=$(echo "$body" | grep -oE '"version"\s*:\s*"[^"]+"' | head -1 | sed -E 's/^[^:]*:\s*"([^"]+)".*$/\1/')
            if [ -n "$ver" ]; then
                if [ -n "$expected_ver" ] && [ "$ver" != "$expected_ver" ]; then
                    log_info "服务版本 $ver != 期望 $expected_ver，继续等待...（${attempt}/${retries}）"
                else
                    log_success "健康检查通过（第 ${attempt} 次）: 版本 $ver"
                    return 0
                fi
            fi
        fi
        log_info "等待服务启动...（${attempt}/${retries}）"
        sleep "$interval"
        attempt=$((attempt + 1))
    done

    log_error "健康检查失败：服务 ${retries} 次重试后仍未返回期望版本(${expected_ver:-*})"
    return 1
}

# ── 状态文案（首装 / 升级分开）──
# 一键安装包走的是本脚本的「首次安装」分支：没有 BACKUP_DIR，也没有可回滚的旧版本。
# 若照抄升级路径，首装失败会写「正在回滚到 」（$old_version 为空）、成功会写
# 「升级完成:  → 2.2.0」，现场和 App 都会被误导。
_fail_status() {   # $1=原因
    if $_is_first_install; then
        _write_status "error" "首次安装失败：$1（无备份可回滚，修复后用同一一键包重跑）"
    else
        _write_status "error" "$1，正在回滚到 $old_version"
    fi
}

_done_status() {
    if $_is_first_install; then
        _write_status "done" "安装完成: $new_version"
        log_success "✅ 首次安装完成！版本: $new_version"
    else
        _write_status "done" "升级完成: $old_version → $new_version"
        log_success "✅ 升级成功！版本: $new_version"
    fi
}

# ── 自动回滚 ──
_rollback() {
    if [ ! -d "$BACKUP_DIR" ]; then
        if $_is_first_install; then
            log_error "首次安装无备份可回滚（一键安装包不是 OTA 升级，车上没有旧版本）"
            log_error "修复后重跑同一一键包即可；要彻底重来先跑 deploy/uninstall.sh"
        else
            log_error "无备份可用，无法回滚"
            log_error "请手动从 Git 恢复或重新安装"
        fi
        return 1
    fi

    log_info "从 $BACKUP_DIR 恢复..."

    # ROS2 侧一并回滚：只回滚后端会留下「新 ROS + 旧后端」的错配。
    # 必须在下面的重启之前完成 —— start.sh 在重启时才按工作区产物拉起节点。
    # 无 ROS2 备份（本次没动 ROS 侧）时是 no-op。
    _ros_restore || true

    # 内嵌载荷覆盖过的 ~/hl_ws/install 也要跟着回去（本次没落位载荷 → no-op）
    _restore_hl_ws || true

    # 内嵌载荷覆盖过的 ~/ws_livox/install 同理（回滚成覆盖前那份，含现场标定值）
    _restore_livox_ws || true

    # 恢复文件（保留当前 data/ logs/ maps/ config/ deploy/signing/）
    # 无 rsync 时降级为 cp：部署路径本来就允许「机器上没有 rsync」（见 apply_update 里的
    # apt 兜底 + cp 模式），回滚不能反过来依赖它 —— 否则那种机器「升得上去、回不来」。
    if command -v rsync >/dev/null 2>&1; then
        # 排除模式必须带前导 `/` 锚定安装根：rsync 里 `config/` 是「任意层级的 config 目录」，
        # 会把 sbRos/config/（APP_VERSION 编译在这里的 .so 中）一并排除掉，回滚后出现
        # 「VERSION=2.1.40、服务自报 2.1.45」的错版（2026-10-22 实测）。
        rsync -a --delete \
            --exclude='/data/' --exclude='/logs/' --exclude='/maps/' \
            --exclude='/config/' --exclude='/deploy/signing/' \
            --exclude='__pycache__/' --exclude='*.pyc' \
            "$BACKUP_DIR/" "$INSTALL_DIR/"
    else
        log_warning "无 rsync，回滚降级为 cp 模式（持久化目录原样保留）"
        local _keep _d
        _keep=$(mktemp -d)
        for _d in data logs maps config deploy/signing; do
            [ -e "$INSTALL_DIR/$_d" ] || continue
            mkdir -p "$_keep/$(dirname "$_d")"
            mv "$INSTALL_DIR/$_d" "$_keep/$_d" 2>/dev/null || true
        done
        rm -rf "$INSTALL_DIR"/*
        cp -a "$BACKUP_DIR/." "$INSTALL_DIR/"
        for _d in data logs maps config deploy/signing; do
            [ -e "$_keep/$_d" ] || continue
            mkdir -p "$INSTALL_DIR/$(dirname "$_d")"
            rm -rf "$INSTALL_DIR/$_d"
            mv "$_keep/$_d" "$INSTALL_DIR/$_d"
        done
        rm -rf "$_keep"
    fi

    local old_version
    if [ -f "$INSTALL_DIR/VERSION" ]; then
        old_version=$(tr -d '\r' < "$INSTALL_DIR/VERSION")
    fi
    # set -u 下未赋值变量一旦被引用就直接报错退出 —— 而这里是回滚路径，是最不能死在
    # 中途的地方（VERSION 缺失本就可能是这次升级坏掉的原因之一）。给个兜底值。
    log_success "已回滚到版本: ${old_version:-unknown}"

    # 重启服务
    # 不能只在 is-active 时才重启：新版最常见的失败形态就是「启动即崩」（import 期异常，
    # 例如 2026-10-22 app/routes/system.py 的 Depends 注解被编译成运行时类型检查），
    # 此时服务已是 inactive/failed；旧逻辑会跳过重启，文件换回旧版后没人把它拉起来，
    # 车机就停在「无服务」状态（实测回滚后 systemctl is-active = inactive）。
    log_info "重启服务..."
    # `|| true`：本脚本是 set -e，restart 失败会在这里直接终止 _rollback，下面的
    # 健康检查与状态落盘全都不执行，状态永远停在「正在回滚」。吞掉退出码，让健康
    # 检查去判定真实结果（失败时由下一段写「回滚后服务仍无法启动」）。
    systemctl restart robot-controller || true

    # 再次健康检查
    if _health_check; then
        log_success "✅ 回滚成功，服务正常运行"
        _write_status "rolled-back" "已回滚到版本: ${old_version:-unknown}"
    else
        log_error "❌ 回滚后服务仍无法启动，请手动检查"
        _write_status "error" "回滚后服务仍无法启动"
    fi
}

# ── 已注册的 systemd 单元：只补齐 [Unit] 段缺失键，不覆盖现场对单元的其它改动 ──
#   为什么需要：StartLimit* 的规范位置是 [Unit]（systemd v230 起从 [Service] 迁来）。老机器的
#   单元文件里这两个键写在 [Service] 段 —— StartLimitBurst 作兼容别名仍生效，但
#   StartLimitIntervalSec 被 systemd 直接忽略并打 "Unknown key name ... ignoring"，限流窗口
#   于是退回默认 10s（本意"3 次/60s"实际成了"3 次/10s"）。而单元文件是"不存在才创建"，
#   OTA 不会刷新它，这句补齐就是老机器唯一的自愈路径。
#   判据是「键在 [Unit] 段体内是否存在」，不是「全文件是否存在」：后者会把写错段的老机器
#   误判成已齐备、什么都不做。补齐不改写既有行 —— 老机器 [Service] 段里那份被忽略的重复键
#   会原样留着（systemd 会继续为它打一行 warning），功能上以 [Unit] 段为准。
_SERVICE_UNIT_KEYS="StartLimitIntervalSec StartLimitBurst"

# 调用方式: _patch_service_unit <目标单元路径> <新包内单元路径>
_patch_service_unit() {
    local dst="$1" src="$2"
    local unit_ln total next_ln key line eol="" added=""
    local block

    unit_ln=$(awk '/^\[Unit\]/{print NR; exit}' "$dst")
    if [ -z "$unit_ln" ]; then
        log_warning "单元文件无 [Unit] 段，跳过补齐: $dst"
        return 0
    fi
    total=$(wc -l < "$dst")
    next_ln=$(awk -v s="$unit_ln" 'NR>s && /^\[/{print NR; exit}' "$dst")
    [ -n "$next_ln" ] || next_ln=$((total + 1))   # [Unit] 是最后一段 → 插到文件尾
    if grep -q $'\r' "$dst"; then eol=$'\r'; fi   # 行尾跟随目标文件（现网单元是 CRLF）

    block=$(mktemp)
    for key in $_SERVICE_UNIT_KEYS; do
        # 只在 [Unit] 段体（段头之后、下一个段头之前）里认键，段外的同名列不算数
        if awk -v s="$unit_ln" -v e="$next_ln" -F= -v k="$key" \
               'NR>s && NR<e && $1==k {f=1} END{exit !f}' "$dst"; then
            continue
        fi
        line=$(grep -m1 "^$key=" "$src" 2>/dev/null | tr -d '\r' || true)
        if [ -n "$line" ]; then
            printf '%s%s\n' "$line" "$eol" >> "$block"
            added="$added$line "
        else
            log_warning "新包单元里也没有 $key=，无法补齐: $dst"
        fi
    done

    if [ -z "$added" ]; then
        rm -f "$block"
        log_info "服务单元已存在且 [Unit] 段齐备: $dst（跳过）"
        return 0
    fi

    # 插在 [Unit] 段最后一行之后（即下一个段头之前）；其余字节原样不动
    sed -i "$((next_ln - 1))r $block" "$dst"
    rm -f "$block"
    chmod 644 "$dst"
    systemctl daemon-reload
    log_success "已补齐 [Unit] 段: ${added% } → $dst"
}

# ── 每次部署补全运行时必需品（目录 / 默认配置 / env / systemd 服务 / 权限；缺失才创建）
#    调用方式: _ensure_runtime_essentials <install_dir> <pkg_src_dir>
#    - pkg_src_dir：本次解压后的新包源码目录（用于首次拷贝默认 config.yaml）
_ensure_runtime_essentials() {
    local install_dir="$1"
    local pkg_src_dir="${2:-$install_dir}"   # 兼容：未传 pkg_src_dir 时用 install_dir（反正 config 在新 rsync 后已经在 install_dir 下）
    local env_dir="/etc/robot-controller"
    local service_name="robot-controller.service"
    local service_src="$install_dir/deploy/robot-controller.service"
    local service_dst="/etc/systemd/system/$service_name"

    log_step() { echo -e "\n${CYAN}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}\n● $1\n${CYAN}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}"; }

    log_step "运行时补全 → 必要目录（不存在才创建）"
    mkdir -p "$install_dir/data" "$install_dir/logs" "$install_dir/maps"
    mkdir -p "$env_dir"
    log_success "data/logs/maps + /etc/robot-controller 目录就绪"

    log_step "运行时补全 → 默认配置文件（不存在才创建）"
    mkdir -p "$install_dir/config"
    if [ ! -f "$install_dir/config/config.yaml" ]; then
        local _copied=false
        if [ -f "$pkg_src_dir/config/config.yaml" ] && [ -r "$pkg_src_dir/config/config.yaml" ]; then
            if cp "$pkg_src_dir/config/config.yaml" "$install_dir/config/config.yaml" 2>/dev/null; then _copied=true; fi
        fi
        if [ "$_copied" = false ] && [ -f "$install_dir/config/config.yaml" ] && [ -r "$install_dir/config/config.yaml" ]; then
            # 如果 rsync 后 install_dir 已经有了（本次全量同步已经带上），则无需再写
            :
        elif [ "$_copied" = false ]; then
            cat > "$install_dir/config/config.yaml" << EOF
# 机器人配置文件 - 用户可手动编辑此文件
device_id: "car_001"
robot_name: "研磨机器人"
robot_type: "robot_grinder_3h"
robot_model: "SB-AGV-001"
lidar_type: "mid360s"
# 雷达 IP（每台各自，与型号无关）。留空 = 参数页「雷达 IP 地址」由现场填，不预置占位值
lidar_ip: ""
server_port: 8000
server_host: "0.0.0.0"
app_upgrade_api_url: ""
EOF
        fi
        log_info "已创建默认配置: $install_dir/config/config.yaml"
    else
        log_info "使用已有配置: $install_dir/config/config.yaml（跳过）"
    fi

    # ── 机型名迁移：老版本默认值 robot_grinder_a 已无对应机型 profile ──
    # 上一版（7dba77b 之前）update.sh 的默认写法与 sbRos/config/__init__.py 的默认值都是
    # robot_grinder_a，自动生成的 config.yaml 里就是它；而 config/models/ 现在只有
    # 1h / 2h / 3h 三份 —— 老值会让 import sbRos.config 抛 FileNotFoundError，
    # 表现成「升级完服务起不来」。这里把老值改写并提示按实车核对头数。
    # 只认这一个已知旧值、不做模糊匹配：其它名字照旧交给 fail-fast 暴露，
    # 免得把真拼错的机型名「顺手修」成别的机型 —— 那是更贵的事故（车按错机型跑）。
    # 幂等：迁移后再跑不匹配，不产生二次改写。
    _cfg_yaml="$install_dir/config/config.yaml"
    if [ -f "$_cfg_yaml" ] && grep -qE "^[[:space:]]*robot_type[[:space:]]*:[[:space:]]*[\"']?robot_grinder_a[\"']?[[:space:]]*(#.*)?$" "$_cfg_yaml"; then
        sed -i -E "s/^([[:space:]]*robot_type[[:space:]]*:[[:space:]]*)[\"']?robot_grinder_a[\"']?/\1\"robot_grinder_3h\"/" "$_cfg_yaml"
        log_warning "机型名迁移: robot_type robot_grinder_a → robot_grinder_3h（老默认值已无对应 profile）"
        log_warning "  本台实为单头/双头机型时，请把该行改成 robot_grinder_1h / robot_grinder_2h 再重启服务"
    fi

    # ── 老机型名识别：Grinder / AGV 已无对应机型 profile ──
    # 与 deploy/install.sh 6.0a 同一段逻辑（两处都是升级入口，行为必须一致）。
    # 这两个名字是机型改造前的叫法（现网实测 192.168.1.112 上就是 Grinder），改造后
    # config/models/ 只有 robot_grinder_1h / 2h / 3h 三份 —— 留着它 import sbRos.config
    # 就抛 FileNotFoundError ＝ 后端起不来（不是某个功能不工作）。
    # **只提醒、不代填**：Grinder / AGV 推不出头数，替它猜一个等于「按错机型跑」
    # （头数决定磨盘转速字段个数、点云主题），比停在旧值上更贵 —— 头数必须现场核对。
    # 与上面 robot_grinder_a 迁移段的区别：那个的目标机型是确定的（3h），这里不是，故不改写。
    if [ -f "$_cfg_yaml" ] && grep -qE "^[[:space:]]*robot_type[[:space:]]*:[[:space:]]*[\"']?(Grinder|AGV)[\"']?[[:space:]]*(#.*)?$" "$_cfg_yaml"; then
        _old_model=$(sed -nE "s/^[[:space:]]*robot_type[[:space:]]*:[[:space:]]*[\"']?([^\"'[:space:]#]+).*/\1/p" "$_cfg_yaml" | head -1)
        log_error "机型名过旧: robot_type = $_old_model 已无对应机型 profile → 服务起不来"
        log_error "  请改成 robot_grinder_1h（单头）/ robot_grinder_2h（双头）/ robot_grinder_3h（三头）之一后重启服务"
        log_error "  头数须现场核对，本脚本不代为填写（猜错＝按错机型跑）"
    fi

    # ── 雷达型号提示：lidar_type 未指定时驱动按默认 mid360s 起 ──
    # 老 config.yaml 没有 lidar_type 键，代码取默认 mid360s（= 本车队实装型号，2026-09-29 由
    # mid360 改为此值）；本台若装的是别的型号，就会用错的 launch/config 起驱动 ＝ 点云链断，
    # 且脚本侧看不出任何异常，必须提醒。
    # 只提醒、不代填：型号是装配时才确定的事实，替它写个值会把「没配」伪装成
    # 「配好了」，比空着更难查。可选型号见 config/models/lidars.yaml。
    # 「未指定」= 键不存在 / 冒号后为空 / 只写了空引号 / 只写了注释，四种都算。
    if [ -f "$_cfg_yaml" ] && ! grep -qE "^[[:space:]]*lidar_type[[:space:]]*:[[:space:]]*[\"']?[^[:space:]#\"']" "$_cfg_yaml"; then
        log_warning "config.yaml 未指定 lidar_type → 雷达驱动将按默认 mid360s 启动"
        log_warning "  本台若不是 MID360s，请加一行 lidar_type: \"<型号>\" 再重启服务（可选值见 config/models/lidars.yaml）"
    fi

    # ── 手动指令看门狗补键：manual_cmd_timeout_ms 缺失时按 3000 补上 ──
    # 与 deploy/install.sh §6.0c 同一段逻辑（两处都是升级入口，行为必须一致）。
    # 与上面 lidar_type 的「只提醒、不代填」**语义不同、故处理不同**：lidar_type 是装配时
    # 才确定的事实（推不出来，代填＝按错型号跑），而本键是**全车队统一的设备侧常量** ——
    # 它由 App 摇杆的保活间隔（RobotJoystickView.HEARTBEAT_MS = 2000ms）决定，与机型 /
    # 装配 / 现场都无关，所以这里直接补写。
    # 缺键的后果不是报错而是静默退化：代码兜底值若小于 2s 保活，按住摇杆也会被周期性强制
    # 归零，形成「转 1s / 停 1s」的 50% 占空比硬停，现场表现就是手动控制一顿一顿
    # （2026-09-29 在 192.168.90.1 实测确认：老 config.yaml 缺此键 + 1000ms 兜底，
    #  每次 move 后约 1.0s 触发「手动指令超时，自动停止」）。
    # 幂等：已有该键则不动（注释掉的行不算已有），不覆盖现场调过的值。
    if [ -f "$_cfg_yaml" ] && ! grep -qE "^[[:space:]]*manual_cmd_timeout_ms[[:space:]]*:" "$_cfg_yaml"; then
        cat >> "$_cfg_yaml" << 'EOF'

# ── 手动指令看门狗（协议 03 § move；超时值属设备侧配置，平台不感知）──
# 必须大于 App 摇杆的保活间隔，否则"按住不放"也会周期性被强制归零：
# App 侧 RobotJoystickView.HEARTBEAT_MS = 2000ms（按住时每 2s 重发同一速度），
# 取 1000 会形成"转 1s / 停 1s"的 50% 占空比硬停。3000 = 2s 保活 + 1s 余量。
manual_cmd_timeout_ms: 3000
EOF
        log_warning "config.yaml 缺 manual_cmd_timeout_ms，已补写 3000（缺该键会退化成手动控制一顿一顿）"
    fi

    # ── 数据 / 地图 / 日志落点补键：dir_data / dir_map / dir_log 缺失时按车队基准补上 ──
    # 与 deploy/install.sh §6.0d 同一段逻辑（两处都是升级入口，行为必须一致）。
    # 为什么必须补：三键缺失时 sbRos/config 的 get_config_path 与 start.sh 都回落到
    # $PROJECT_ROOT/{data,maps,logs}（= /opt/robot-controller/*），而 deploy/config.py 的
    # maps_dir/data_dir/logs_dir 与 deploy/sync_maps.py 等工具全按 /home/linaro/sb/v2.0/* 写死 ——
    # 两处不一致时工具侧看到的是空目录，地图同步 / 备份全线失效
    # （2026-09-30 在 192.168.90.1 实测：数据确实落在 /opt/robot-controller/ 下，
    #  而 /home/linaro/sb/v2.0/ 整个不存在）。
    # 为什么可代填（与 lidar_type 的「只提醒」语义不同）：落点是全车队统一的设备侧常量，
    # 与机型 / 装配 / 现场无关 —— deploy/config.py 对三台车都写同一组值。
    # 三键总是同增同减（包内模板里就是一组），故按 dir_data 一个键判存在性即可。
    # 幂等：已有该键则整段跳过，不覆盖现场调过的值。
    local _DATA_BASE="/home/linaro/sb/v2.0"
    if [ -f "$_cfg_yaml" ] && ! grep -qE "^[[:space:]]*dir_data[[:space:]]*:" "$_cfg_yaml"; then
        cat >> "$_cfg_yaml" << EOF

# ── 数据 / 地图 / 日志落点（设备侧常量；缺键会退化成 \$PROJECT_ROOT/*，与部署工具不一致）──
dir_data: $_DATA_BASE/data
dir_map: $_DATA_BASE/maps
dir_log: $_DATA_BASE/logs
EOF
        log_warning "config.yaml 缺 dir_data/dir_map/dir_log，已补写 $_DATA_BASE/{data,maps,logs}"
        # 存量兼容：老车的数据在 $install_dir/{data,maps,logs}，补键后落点变了 ——
        # 在新落点建软链指回旧目录：零拷贝、进程与部署工具立即可用，撤销只需 rm 软链。
        # 不迁移数据：旧目录原样保留（deploy 的持久化目录备份/恢复本就是按 $install_dir/* 做的）。
        local _sub _new _old
        mkdir -p "$_DATA_BASE"
        for _sub in data maps logs; do
            _new="$_DATA_BASE/$_sub"
            _old="$install_dir/$_sub"
            if [ -e "$_new" ] || [ -L "$_new" ]; then
                log_info "已存在 $_new（跳过软链）"
            elif [ -d "$_old" ]; then
                ln -s "$_old" "$_new" 2>/dev/null \
                    && log_success "存量兼容: $_new -> $_old（软链，未迁移数据）" \
                    || log_warning "软链失败: $_new -> $_old（下次启动会在新落点重建空目录）"
            fi
        done
    fi

    # ── 设备编号缓存迁移：补 dir_data 后落点变了，老缓存必须跟着搬 ──
    # 不搬的后果：新落点读不到 .device_no ⟹ generate_device_no() 按硬件指纹重算，而
    # uuid.getnode() 取哪张网卡不由人定（781 实测：eth0 -> 908609204190781、
    # eth1 -> 905263554774711）⟹ 升级瞬间设备编号变号，MQTT 前缀 /sys/<no>/*、
    # 热点 SSID hl_<no>、平台档案全跟着换。
    # 旧落点两个都要找（取决于当时是源码装还是二进制装 —— 后者 __file__ 浅一层）：
    #   $install_dir/data/.device_no                源码布局兜底
    #   $(dirname $install_dir)/data/.device_no     二进制布局兜底（781 实测 = /opt/data）
    # 幂等：新落点已有非空编号则整段跳过。
    if [ -f "$_cfg_yaml" ]; then
        local _dev_dir _old
        _dev_dir=$(awk -F': *' '/^[[:space:]]*dir_data[[:space:]]*:/{print $2; exit}' "$_cfg_yaml" \
            | tr -d '"\r' | sed 's/[[:space:]]*#.*$//; s/[[:space:]]*$//')
        [ -n "$_dev_dir" ] || _dev_dir="$_DATA_BASE/data"
        if [ ! -s "$_dev_dir/.device_no" ]; then
            for _old in "$install_dir/data" "$(dirname "$install_dir")/data"; do
                [ -s "$_old/.device_no" ] || continue
                mkdir -p "$_dev_dir"
                if cp -n "$_old/.device_no" "$_dev_dir/.device_no" 2>/dev/null; then
                    log_success "设备编号缓存已迁移: $_old/.device_no -> $_dev_dir/.device_no"
                else
                    log_warning "设备编号缓存迁移失败: $_old -> $_dev_dir（启动后可能重算编号）"
                fi
                break
            done
        fi
    fi

    # ── 作业状态文件迁移：~/map/{progress.json,job_checkpoint.json} → 数据面 dir_data ──
    # 与上一条（设备编号缓存）同理，也是"落点变了要跟着搬"。
    # 断点与续打进度原先散在用户家目录根下的 ~/map/ —— 既不在 deploy/config.py 的部署布局表、
    # 也不在本脚本的持久化名单、uninstall.sh 的清单里，无归属且易被清掉。自本次起统一落
    # **数据面 dir_data**（节点侧 paths.state_path()、后端 app/routes/resume.py 一处解析）。
    # 不搬的后果：region_server 读不到进度 ⟹「续打」从头开始；segment_planner 断点丢失 ⟹
    # 断电前的位置记不住，得重头作业。只搬不删旧目录；失败只告警、不阻断升级。
    if [ -f "$_cfg_yaml" ]; then
        local _state_dir _old_home _f
        _state_dir=$(awk -F': *' '/^[[:space:]]*dir_data[[:space:]]*:/{print $2; exit}' "$_cfg_yaml" \
            | tr -d '"\r' | sed 's/[[:space:]]*#.*$//; s/[[:space:]]*$//')
        [ -n "$_state_dir" ] || _state_dir="$_DATA_BASE/data"
        for _old_home in /home/linaro /home/ubuntu; do
            for _f in progress.json job_checkpoint.json; do
                if [ ! -f "$_old_home/map/$_f" ] || [ -e "$_state_dir/$_f" ]; then
                    continue
                fi
                mkdir -p "$_state_dir"
                if cp -n "$_old_home/map/$_f" "$_state_dir/$_f" 2>/dev/null; then
                    if [ "$(id -u)" = "0" ] && id linaro >/dev/null 2>&1; then
                        chown linaro:linaro "$_state_dir/$_f" 2>/dev/null \
                            || log_warning "作业状态属主未交还 linaro: $_state_dir/$_f"
                    fi
                    log_success "作业状态已迁移: $_old_home/map/$_f -> $_state_dir/$_f"
                else
                    log_warning "作业状态迁移失败: $_old_home/map/$_f -> $_state_dir/$_f"
                fi
            done
        done
    fi

    # ── 平台 HTTP 域名补键：platform_http_host 缺失时按车队共有域名补上 ──
    # 与 deploy/install.sh §6.0f 同一段逻辑（两处都是安装/升级入口，行为必须一致）。
    # 为什么必须补：该键是签到 / 日志上报 / OTA 三类 HTTP 能力的**唯一总开关**，
    # 留空即全部关闭（app/services/log_upload.py::_http_ready 直接返回 False，日志只入库不上报）。
    # 而老 config.yaml 里根本没有这个键 —— 它是后加的，install.sh 又只在**首次安装**时生成
    # config.yaml、本函数上面第 3(b) 步原样恢复车机的 config.yaml ⟹ 升级永远补不上。
    # 表现为「操作日志 / 错误日志一条都上不去、也不签到」，但服务一切正常、脚本侧看不出异常
    # （2026-09-30 在 192.168.90.1 实测：sys_log 3277 条 / sys_log_err 10573 条全部积压，
    #  启动日志每次打「[log_upload] 未配置 platform_http_host，签到与日志上报均不跑」）。
    # 为什么可代填（与 lidar_type 的「只提醒、不代填」语义不同）：这是全车队共用的云平台域名，
    # 与机型 / 装配 / 现场无关 —— 设备侧不拼路径，域下四个端点路径全由协议 10 册固定。
    # 幂等：已有该键则整段跳过，不覆盖现场改过的域名（换域名只需改这一处）。
    if [ -f "$_cfg_yaml" ] && ! grep -qE "^[[:space:]]*platform_http_host[[:space:]]*:" "$_cfg_yaml"; then
        cat >> "$_cfg_yaml" << 'EOF'

# ── 平台 HTTP 域名（协议 10 册）：签到 / 日志上报 / OTA 四端点共用这一个域名，必须 https、不带路径 ──
platform_http_host: "https://z2.subei88.com"
# 出厂密钥（协议 10 § 签到换令牌，**备用**）：当前签到免密钥，留空即可；平台要加固签名时才填
platform_device_secret: ""
EOF
        log_warning "config.yaml 缺 platform_http_host，已补写 https://z2.subei88.com（缺该键时签到/日志上报/OTA 全不跑）"
    fi

    # ── lightning 配置路径键补键：lightning_yaml 缺失时补默认落点 ──
    # 与 deploy/install.sh §6.0h 同一段逻辑（两处都是安装/升级入口，行为必须一致）。
    # 为什么可代填：落点是全车队统一的设备侧常量，与机型 / 装配 / 现场无关。
    # 缺键不崩：解析链（robot_actions/paths.py::lightning_yaml / app lidar_apply._lightning_yaml /
    # start.sh 4e-6）都会落到同一默认 $INSTALL_DIR/config/lightning.yaml；补键只是把它
    # 显式声明出来，给现场一个旋钮。文件本身由 :519 的 _ensure_lightning_yaml 补件。
    # 幂等：已有该键则跳过，不覆盖现场改过的路径。
    if [ -f "$_cfg_yaml" ] && ! grep -qE "^[[:space:]]*lightning_yaml[[:space:]]*:" "$_cfg_yaml"; then
        cat >> "$_cfg_yaml" << 'EOF'

# ── Lightning 定位/建图共用配置（现场可改 map_path / 点云主题；缺省 = 下面这个绝对路径）──
lightning_yaml: "/opt/robot-controller/config/lightning.yaml"
EOF
        log_warning "config.yaml 缺 lightning_yaml，已补写 /opt/robot-controller/config/lightning.yaml"
    fi

    log_step "运行时补全 → 机型 profile / 雷达型号表（每次都以包内为准）"
    # config/models/ 是**随包分发**的出厂固定内容（机型 profile + 雷达型号表）；
    # config.yaml 是每台各自的现场配置 —— 第 3(b) 步刚用旧备份把它覆盖回来，这里绝不能碰。
    # 必须每次重铺，否则两处都会丢：
    #   (a) 上面 config/ 整体恢复自旧备份（rm -rf + cp -a）→ 新包里的型号表被一并删掉；
    #   (b) 新机型 / 新雷达型号（lidars.yaml 新增项）下发不到车。
    # 缺表的后果不是「雷达不转」，而是 import sbRos.config 抛 FileNotFoundError = 后端起不来。
    if [ "$pkg_src_dir" = "$install_dir" ]; then
        # 未传包目录时 _ensure_runtime_essentials 会退化成 install_dir：此时"从包内补"
        # 等于自己拷自己，下面的 rm -rf 会把它删掉（cp 随即失败）—— 直接跳过
        log_info "型号表位于安装目录内: $install_dir/config/models（跳过同步）"
    elif [ -d "$pkg_src_dir/config/models" ]; then
        rm -rf "$install_dir/config/models"
        cp -a "$pkg_src_dir/config/models" "$install_dir/config/models"
        log_success "型号表已更新: $(ls "$install_dir/config/models" | tr '\n' ' ')"
    elif [ -d "$install_dir/config/models" ]; then
        log_warning "包内无 config/models/，沿用设备上现有的型号表（新机型 / 新雷达型号不会生效）"
    else
        log_error "包内与设备侧都没有 config/models/，雷达型号解析会失败（import sbRos.config 起不来）"
        log_error "  该包不完整（打包时漏带 config/models/），建议换包重试"
    fi

    if [ ! -f "$env_dir/env" ]; then
        if [ -f "$install_dir/deploy/env.template" ]; then
            sed 's/\r$//' "$install_dir/deploy/env.template" > "$env_dir/env"
            log_info "已创建 ROS 环境文件: $env_dir/env"
        else
            log_warning "未找到 deploy/env.template，跳过 env 文件"
        fi
    else
        log_info "环境文件已存在: $env_dir/env（跳过，仅补齐缺失的 ROS 传输配置）"
        # 2026-08-24: 老机器 env 可能缺失 FastDDS UDPv4 传输配置（RMW 由 start.sh
        # 强制覆盖，但 FASTDDS_BUILTIN_TRANSPORTS 不补的话，root 服务进程与
        # linaro 底盘等节点 DDS 隔离，指令/话题互不可见）。缺失时从新模板补上，
        # 不覆盖用户自定义项。
        if [ -f "$install_dir/deploy/env.template" ]; then
            for _env_key in RMW_IMPLEMENTATION FASTDDS_BUILTIN_TRANSPORTS; do
                if ! grep -q "^$_env_key=" "$env_dir/env" 2>/dev/null; then
                    _env_val=$(grep "^$_env_key=" "$install_dir/deploy/env.template" | head -1)
                    if [ -n "$_env_val" ]; then
                        echo "$_env_val" | tr -d '\r' >> "$env_dir/env"
                        log_info "已补齐 env: $_env_val"
                    fi
                fi
            done
        fi
    fi

    # ── 清理 env 里的模板示例占位符：ROBOT_UPGRADE_API_URL ──
    # 与 deploy/install.sh §6.5a 同一段逻辑（两处都是安装/升级入口，行为必须一致）。
    # 为什么必须清：env.template 老版本的示例行是**未注释**的
    # 「ROBOT_UPGRADE_API_URL=http://your-upgrade-server.com/api/check_update」，
    # 于是每台老车的 /etc/robot-controller/env 里都留着它（2026-09-30 在 192.168.90.1
    # 实测：该车 env 第 21 行正是这一行）。而环境变量优先级高于 config.yaml ⟹ 会永久
    # 盖住 app_upgrade_api_url，update.sh --check 打到这个假域名（DNS 都解析不了）。
    # 新模板已把示例改成注释行，但 env 只在**不存在**时生成 ⟹ 升级补不上，只能在这里清。
    # **只认这两个已知占位符**、不做模糊匹配（与 §6.0 机型名迁移同一原则）：
    # your-upgrade-server.com 是模板占位串、example.com 是 IANA 保留的示例域，两者都
    # 不是真实服务；现场填的真实地址不匹配本模式，绝不会被误注释。
    # 幂等：注释后不再匹配行首赋值形式，重复执行不产生二次改写。
    _up_placeholder='^([[:space:]]*)ROBOT_UPGRADE_API_URL[[:space:]]*=[[:space:]]*(https?://your-upgrade-server\.com/api/check_update|https?://upgrade\.example\.com/api/check_update)[[:space:]]*$'
    if [ -f "$env_dir/env" ] && grep -qE "$_up_placeholder" "$env_dir/env" 2>/dev/null; then
        sed -i -E "s,$_up_placeholder,\1# ROBOT_UPGRADE_API_URL=（模板示例占位符，不是真实升级服务器；已按 env.template 的约定整行注释，改用 config.yaml 的 app_upgrade_api_url）," "$env_dir/env"
        log_warning "env 里的 ROBOT_UPGRADE_API_URL 是模板示例占位符，已整行注释"
        log_warning "  该键优先级高于 config.yaml，留着会永久盖住 app_upgrade_api_url（update.sh --check 会打到假域名）"
    fi

    # ── 内核 UDP 缓冲（DDS 点云链路必需）──
    # 与 deploy/install.sh §6.6 同一段逻辑（两处都是安装入口，行为必须一致）。
    # 老车 / 早前手工装的车可能从来就没有这个文件（2026-09-30 在 192.168.90.1 实测：
    # 缺它时 30s 内核 UDP 丢包率 9.49%、逐 socket drops 8.4e7、run_loc_online 空转 72.6% CPU，
    # 症状是建图残缺 / 定位跳变 / POSE_GATE 大量挡帧）。升级是唯一能把该资产补下去的机会，
    # 所以放在与本段其它运行时补全同样的位置，缺失才装。
    # 资产在 /opt 包内路径 deploy/system/etc/sysctl.d/99-ros-dds.conf（build.py 已入包）。
    # 幂等：已存在则不覆盖 —— 现场若自行调过值，以现场为准。
    local _sysctl_dds="/etc/sysctl.d/99-ros-dds.conf"
    local _sysctl_dds_src="$install_dir/deploy/system/etc/sysctl.d/99-ros-dds.conf"
    if [ -f "$_sysctl_dds" ]; then
        log_info "已存在 $_sysctl_dds（跳过）: rmem_max=$(sysctl -n net.core.rmem_max 2>/dev/null)"
    elif [ -f "$_sysctl_dds_src" ]; then
        install -D -m 644 "$_sysctl_dds_src" "$_sysctl_dds"
        sysctl --system >/dev/null 2>&1 || true
        log_info "已安装 $_sysctl_dds（rmem/wmem = 4MB）"
    else
        log_warning "包内无 deploy/system/etc/sysctl.d/99-ros-dds.conf，跳过内核缓冲固化"
        log_warning "  缺它时点云链路会持续内核 UDP 丢包（丢包率可达 9%+），建议换完整包重试"
    fi

    # ── 日志轮转（防止日志无上限增长）──
    # 与 deploy/install.sh §6.7 同一段逻辑（两处都是安装入口，行为必须一致）。
    # 老车 / 早前手工装的车没有这条规则（run_loc_online.log ~780MB/天，
    # 2026-09-10 实测曾涨到 678MB 撑爆根分区）。升级是唯一能把该资产补下去的机会，
    # 故放在与本段其它运行时补全同样的位置，缺失才装。
    # 规则用 copytruncate —— 启动脚本以 `>>`（O_APPEND）重定向拉起 launch，截断原文件后
    # 写入端无需重启即可继续写。
    # 资产在 /opt 包内路径 deploy/system/etc/logrotate.d/robot-controller（build.py 已入包）。
    # 只保留这一条规则：另发的 human_tracker 单文件规则与它对 logs/ros/human_tracker.log
    # 重复登记，logrotate 会报 duplicate entry 并整条跳过，故顺手删掉旧规则。
    # 幂等：已存在则不覆盖 —— 现场若自行调过策略，以现场为准。
    local _lr_rc="/etc/logrotate.d/robot-controller"
    local _lr_rc_src="$install_dir/deploy/system/etc/logrotate.d/robot-controller"
    local _lr_ht_old="/etc/logrotate.d/human_tracker"
    if [ -f "$_lr_ht_old" ]; then
        rm -f "$_lr_ht_old"
        log_info "已移除旧规则 $_lr_ht_old（与 robot-controller 规则重复登记）"
    fi
    if [ -f "$_lr_rc" ]; then
        log_info "已存在 $_lr_rc（跳过）"
    elif [ -f "$_lr_rc_src" ]; then
        install -D -m 644 "$_lr_rc_src" "$_lr_rc"
        log_info "已安装 $_lr_rc（单文件 50M 轮转，保留 5 份并压缩）"
    else
        log_warning "包内无 deploy/system/etc/logrotate.d/robot-controller，跳过日志轮转配置"
        log_warning "  缺它时 logs/ 会无上限增长（实测可达 780MB/天）"
    fi

    log_step "运行时补全 → 注册 systemd 服务（不存在才注册；已存在则只补齐 [Unit] 段缺失键）"
    if [ ! -f "$service_dst" ]; then
        if [ -f "$service_src" ]; then
            cp "$service_src" "$service_dst"
            chmod 644 "$service_dst"
            systemctl daemon-reload
            systemctl enable robot-controller 2>/dev/null || true
            log_success "服务已注册并 enable: $service_dst"
        else
            log_warning "未找到 $service_src，跳过服务注册"
        fi
    else
        # 已存在：不覆盖（现场可能改过 ExecStart/资源限制等），只把 [Unit] 段缺失的键补齐
        _patch_service_unit "$service_dst" "$service_src"
    fi

    log_step "运行时补全 → 设置权限"
    chown -R root:root "$install_dir" 2>/dev/null || true
    chmod -R u+rwX,go+rX "$install_dir" 2>/dev/null || true
    [ -d "$install_dir/data" ] && chmod 2777 "$install_dir/data" 2>/dev/null || true
    [ -d "$install_dir/logs" ] && chmod 2777 "$install_dir/logs" 2>/dev/null || true
    [ -d "$install_dir/maps" ] && chmod 2777 "$install_dir/maps" 2>/dev/null || true
    [ -f "$install_dir/config/config.yaml" ] && chmod 644 "$install_dir/config/config.yaml" 2>/dev/null || true
    # net_ap.sh 是运维手跑脚本：包在 Windows 上打包时执行位可能丢，`u+rwX` 不会给
    # 无执行位的文件补上，这里显式补，保证 OTA 后 `sudo bash deploy/net_ap.sh` 之外
    # 也能直接 ./deploy/net_ap.sh 执行
    [ -f "$install_dir/deploy/net_ap.sh" ] && chmod +x "$install_dir/deploy/net_ap.sh" 2>/dev/null || true
    [ -f "$install_dir/deploy/net_lidar.sh" ] && chmod +x "$install_dir/deploy/net_lidar.sh" 2>/dev/null || true
    log_success "权限设置完成"
}


# ═══════════════════════════════════════════════════════════
#  ROS2 工作区（sbRosPackage）
#
#  为什么必须跟主包一起升：Action Server（mapping/loc/nav/region + segment_planner）、
#  执行端 path_follower、雷达倾斜矫正 lidar_tilt_correction 都跑在 ~/ros_ws
#  （2026-10-14 前为 ~/sb/v2.0/ros_ws），
#  命令码/话题/Action 接口与后端 sbRos 强耦合。只升后端不升它们，就是
#  「版本升级成功但功能不生效 / 两边协议错配」。
#
#  本段是 deploy/ros2/remote_update_ros.py 的在机版（同一套流程：同步源码 → colcon build
#  → Cython 保护 → 残留扫描），区别是源码由 OTA 包随 /opt/robot-controller 一起送来
#  （build.py 打进 tar 的 sbRosPackage/），不再逐文件 SFTP 上传。
#
#  节点重启：start.sh（4e-2 / 4e-5 / 4e-7）拉起的节点属于 robot-controller.service 的
#  cgroup，第 6 段 systemctl restart 会连它们一起换掉，本不需要在这里 pkill。但部署工具
#  经 SSH 会话 nohup 起的节点落在 user.slice/session-*.scope，restart 碰不到、start.sh 的
#  _ensure_user 又判「运行中 ✓」跳过 —— 那种机器上新 .so 落了盘、进程仍跑旧代码。故本段
#  末尾统一清一遍实例（见 5），重启后由 start.sh 以服务 cgroup 身份重新拉起。
# ═══════════════════════════════════════════════════════════

# ═══════════════════════════════════════════════════════════
#  5.4 外部 ROS 工作区落位（hl_ws / ws_livox）
#
#  载荷只有一处：OTA 包根级 ros-ws-payload.tar.gz（EMBEDDED_WS_PAYLOAD）。
#  平台 OTA 与 .run 一键安装包承载的是**同一个 tar.gz**（.run 只是套了自解压引导头），
#  所以不存在「安装包带、OTA 包不带」的差别 —— 出包带上了，两条通道就都有。
#   · build.py 把 hl_ws 成品与 ws_livox 成品（雷达驱动 livox_ros_driver2 + FAST-LIO）
#     一起打在 OTA 包根级 ros-ws-payload.tar.gz。解包后整份**覆盖**对应工作区里载荷带了的
#     成员（install，可能还有 build/ 与源码树）—— 定位成品与雷达驱动都随主包版本走，
#     不覆盖就是「新后端 + 旧 lightning / 旧雷达驱动」错配，Ros2/livox 的改动也到不了车。
#     覆盖前备份旧成员，失败随主包一起回滚（_restore_hl_ws / _restore_livox_ws）；
#     覆盖后从备份回填**四处**现场标定：ws_livox 三处（雷达 IP、外参、建图参数）+
#     hl_ws 的 boustrophedon_navigation/.../config/odom_offset.yaml（里程计 lidar_x/lidar_y）。
#  落位前按解压后大小 ×2 + 300MB 预检 $TMP_DIR / /opt / /home（_check_payload_space）。
#  包内没有该成员 → 本段整体 no-op。载荷都是**预编译成品**，不带源码。
#  落位路径与构建机一致（/home/linaro/<ws>），保证 colcon 产物里的路径都成立。
#
#  ⚠ 载荷有两种形态，落位范围必须跟着变（2026-10-25 90 号车 v2.1.54 首装实测）：
#   · a) `prebuild_so.py --with-hl-ws` 产物：只含 install/，打包时 `tar czhf` **解引用**
#     了软链、并把 `.egg-link` 落成了实体（代码 + egg-info 拷进 install 内）→ 自洽，单铺就对。
#   · b) `build.py --ws-payload` 手工指定的整工作区包：install/ + build/ + 各源码树（colcon
#     `--symlink-install` 的原样快照）。install 里几百个软链是**绝对路径**指向
#     /home/linaro/hl_ws/{build,<源码树>}，只铺 install 必然全断 →
#     `local_setup.bash` 报 "not found: ..." 但仍返回 0 → 该包从 AMENT_PREFIX_PATH
#     静默消失 → `ros2 run lightning ...` / `ros2 run boustrophedon_navigation ...`
#     直接 "Package not found"（点建图秒失败，日志里只有一行包找不到）。
#     故：载荷带了哪些 hl_ws 顶层成员，就整份覆盖哪些（落位范围 == 回滚备份范围）。
#  判据不是「载荷文件名」而是 `_ws_has_dangling`（install/ 内是否还有悬空软链）——
#  现场已存在的旧工作区同样要过这道判据，「已存在」不等于「可用」。
# ═══════════════════════════════════════════════════════════

# ── 载荷是否带某工作区的 build/ ──
#     install 成品（prebuild_so.py 用 tar czhf 解引用过软链）不带 build/，可直接覆盖；
#     带 build/ 的是「整工作区」布局，install 里的软链指向 build/，只能整份铺底。
#     tar -tzf 会扫完整份载荷，只在 5.4 段用一次，开销可接受（几十 MB）。
_payload_has_ws_build() {   # $1=载荷  $2=工作区目录名
    local _names
    _names=$(tar -tzf "$1" 2>/dev/null) || return 1
    printf '%s\n' "$_names" | grep -qE "^(\./)?$2/build/" && return 0
    return 1
}

# ── 探测某个外部工作区落在哪（候选顺序与 preflight / start.sh 一致）──
_probe_external_ws_dir() {   # $1=工作区目录名 → stdout 打印工作区根，找不到返回 1
    local _d
    for _d in "/home/linaro/$1" "/home/ubuntu/$1" "${HOME:-/root}/$1" "/opt/$1"; do
        [ -n "$_d" ] && [ -f "$_d/install/setup.bash" ] && { printf '%s\n' "$_d"; return 0; }
    done
    return 1
}

_probe_external_ws() {   # $1=工作区目录名
    _probe_external_ws_dir "$1" >/dev/null
}

# ── 工作区可用性判据：install/ 里还有没有悬空软链 / 空转的 .egg-link ──
#  colcon `--symlink-install` 会把 install 的索引 / pythonpath / 可执行件软链到 build/ 与
#  源码树。只铺 install、不铺它指向的那两处（或现场那份 build/ 已被换过），软链就悬空：
#  `local_setup.bash` 逐条 source 时只打一行 "not found: ..."，**返回值仍是 0**，
#  调用方毫无察觉；后果是该包不进 AMENT_PREFIX_PATH → `ros2 run <pkg>` 报 Package not found。
#  所以「install/setup.bash 存在」远不足以判定可用（2026-10-25 90 号车：hl_ws 只有 3.1M
#  的 install/，setup.bash 好端端在，建图却因两个包不可见而 100% 失败）。
#
#  `.egg-link` 单独判：setuptools develop 装的 Python 包（boustrophedon_navigation /
#  grinder_remote）在 install 的 site-packages 里只有一个**纯文本**指针，内容是
#  <工作区>/build/<包名>。它不是软链 —— `find -xtype l` 一条都查不出来，但 build/ 缺了它
#  同样空转，且症状更窄更难查：simple_mapper 的 console script 包装器查包元数据直接抛
#  `importlib.metadata.PackageNotFoundError`，进程退出码 1，建图只报「启动失败(退出码 1)」。
_ws_has_dangling() {   # $1=工作区根目录；有悬空软链或空转 egg-link 返回 0
    [ -d "$1/install" ] || return 1
    if [ -n "$(find "$1/install" -xtype l -print -quit 2>/dev/null)" ]; then
        return 0
    fi
    local _l _t
    while IFS= read -r _l; do
        _t=$(sed -n '1p' "$_l" 2>/dev/null)
        if [ -z "$_t" ] || [ ! -d "$_t" ]; then
            return 0
        fi
    done < <(find "$1/install" -name '*.egg-link' -type f 2>/dev/null)
    return 1
}

# ── 把落位目录交还给 linaro（update.sh 以 root 跑，文件会带 root 属主）──
_fix_ws_owner() {
    local _d="$1"
    [ "$(id -u)" = "0" ] || return 0
    if id linaro >/dev/null 2>&1; then
        chown -R linaro:linaro "$_d" 2>/dev/null || log_warning "交还属主失败(linaro): $_d"
    fi
}

# ── 工作区载荷落位前的空间预检 ──
#  5.4 的峰值是「解出的载荷（$TMP_DIR）+ 旧 install 备份（/opt）+ 新 install」≈ 3 份同时在盘。
#  下面的 _check_space 只覆盖了解包阶段（包大小×2），落位阶段不预检就可能在 cp 半途写满，
#  现场只看到一句「覆盖失败」，还留下半新半旧的工作区（虽能回滚，但白升一次）。
#  $1=载荷文件；$2..=需要写盘的目录（每个都按自己的文件系统查一次）
_check_payload_space() {
    local _payload="$1" _un_mb _d _free
    shift
    _un_mb=$(gzip -l "$_payload" 2>/dev/null | awk 'NR==2{printf "%d", $2/1048576}')
    # 取不到解压后大小（无 gzip / 格式异常）就不拦，交给后续 tar/cp 报错
    [ -n "$_un_mb" ] && [ "$_un_mb" -gt 0 ] || return 0
    for _d in "$@"; do
        [ -d "$_d" ] || continue
        _free=$(df -Pm "$_d" 2>/dev/null | awk 'NR==2{print $4}')
        [ -n "$_free" ] || continue
        # 载荷解压 + 旧目录备份 + 新目录覆盖，约 3 份；留 300MB 余量
        if [ "$_free" -lt $(( _un_mb * 2 + 300 )) ]; then
            log_error "工作区载荷落位空间不足: $_d 仅剩 ${_free}MB，"\
                      "需约 $(( _un_mb * 2 + 300 ))MB（解压 ${_un_mb}MB + 备份 + 覆盖）"
            return 1
        fi
    done
    return 0
}

# ── 落位随包第三方库（Livox-SDK2 / Pangolin）──
#   /usr/local 下的这批库不归工作区，卸载重装就丢；载荷 `usr-local/` 里带了就整份铺上并 ldconfig。
#   livox_ros_driver2 是**运行期 dlopen** liblivox_lidar_sdk_shared.so（不是 DT_NEEDED，`ldd`
#   看不见），铺完必须能被 ldconfig 解析到，否则驱动秒退、点云/定位/自动作业全哑
#   （2026-10-26 90 号车卸载重装实测）。这里当场复核，失败交给调用方回滚。
#   第三方库是叠加式依赖：升级失败时不撤（撤了反而让老程序也起不来），只判「没铺上/解析不到」。
#   $1 = 载荷解压出的临时目录
_place_usr_local() {
    local _tmp="$1"
    [ -d "$_tmp/usr-local" ] || return 0
    if [ "$(id -u)" != "0" ]; then
        log_error "落位第三方库需要 root 权限（当前 uid=$(id -u)）"
        return 1
    fi
    log_info "落位第三方库到 /usr/local（Livox-SDK2 / Pangolin）..."
    if ! cp -a "$_tmp/usr-local/." /usr/local/; then
        log_error "第三方库落位失败: /usr/local（载荷 usr-local/ 写入出错）"
        return 1
    fi
    ldconfig 2>/dev/null || log_warning "ldconfig 执行失败，改用 ldconfig -p 复核"
    # 复核不能用 grep -q：它命中即退出，ldconfig -p 还在往管道里写 → SIGPIPE(141)，
    # set -o pipefail 下整条管道判失败，把「已解析」误报成「解析不到」（2026-10-26 90 号车实测）。
    if [ -f /usr/local/lib/liblivox_lidar_sdk_shared.so ] \
            && ! ldconfig -p 2>/dev/null | grep 'liblivox_lidar_sdk_shared\.so' >/dev/null; then
        log_error "liblivox_lidar_sdk_shared.so 已在 /usr/local/lib，但 ldconfig 仍解析不到"
        log_error "  查 /etc/ld.so.conf.d/ 是否包含 /usr/local/lib，或手工 ldconfig 后重试"
        return 1
    fi
    log_success "第三方库已落位（liblivox_lidar_sdk_shared.so 可解析）"
    return 0
}

# ── 落位外部工作区载荷：<payload> 内含 hl_ws/、ws_livox/、可选 usr-local/ ──
_ensure_external_workspaces() {
    local _payload="$1" _tmp _ws _dest _cur _aside
    if [ ! -f "$_payload" ]; then
        log_warning "外部工作区载荷不存在: $_payload，跳过"
        return 0
    fi
    _tmp=$(mktemp -d /tmp/robot-controller-ws-XXXXXX)
    if ! tar -xzf "$_payload" -C "$_tmp"; then
        log_error "外部工作区载荷解压失败"
        rm -rf "$_tmp"
        return 1
    fi

    for _ws in hl_ws ws_livox; do
        [ -d "$_tmp/$_ws" ] || continue
        _cur=$(_probe_external_ws_dir "$_ws") || _cur=""
        # 「已存在」不等于「可用」：现场那份若 install/ 里全是悬空软链（典型是被旧版
        # 安装程序只铺了 install、没铺 build/ 与源码树），保留它就是保留一个建图起不来的
        # 工作区。此时 hl_ws 改用包内载荷整份覆盖 —— 这也是本判据存在的唯一理由。
        if [ -n "$_cur" ] && ! _ws_has_dangling "$_cur"; then
            log_info "已存在 $_ws（$_cur）且软链自洽，保留现场、跳过落位"
            continue
        fi
        if [ -n "$_cur" ] && [ "$_ws" != "hl_ws" ]; then
            # ws_livox 不整份覆盖：现场雷达 IP / 外参就写在 ws_livox/src 的 config json 里
            # （App 保存雷达参数写的就是那份），拿包内默认值盖掉会把这台车的雷达参数冲掉。
            # 留现场 + 明确指出缺什么，让人工或用 App 重新保存参数来修。
            log_warning "现场 $_ws（$_cur）install/ 内有悬空软链，但该工作区含现场雷达参数，不做整份覆盖"
            log_warning "  修法: 用 App 保存一次雷达参数 / 手工重铺 $_ws 的 build+install（保留 src/）"
            continue
        fi
        # 覆盖前先把旧的整目录挪开（不直接删）：现场可能还有 src/ 改动或旧备份，
        # 留一份 <工作区>.bak.<时间戳> 可随时找回，落脚点也写进日志。
        if [ -n "$_cur" ]; then
            _aside="$_cur.bak.$(date +%s)"
            log_warning "现场 $_ws install/ 内有悬空软链（缺 build/ 或源码树），改用包内载荷整份覆盖"
            if ! mv "$_cur" "$_aside"; then
                log_error "移交旧工作区失败: $_cur → $_aside"
                rm -rf "$_tmp"
                return 1
            fi
            log_info "旧工作区已挪到: $_aside"
        fi
        _dest="${_cur:-/home/linaro/$_ws}"
        mkdir -p "$_dest"
        log_info "落位外部工作区: $_ws → $_dest ..."
        if ! cp -a "$_tmp/$_ws/." "$_dest/"; then
            log_error "外部工作区落位失败: $_ws"
            rm -rf "$_tmp"
            return 1
        fi
        _fix_ws_owner "$_dest"
        if _ws_has_dangling "$_dest"; then
            log_warning "落位后 $_ws/install 仍有悬空软链（载荷本身不自洽），建图/定位可能起不来:"
            find "$_dest/install" -xtype l 2>/dev/null | head -n 5 | while read -r _l; do
                log_warning "  $_l -> $(readlink "$_l" 2>/dev/null)"
            done
        else
            log_success "外部工作区已落位: $_dest"
        fi
    done

    # 可选：随包的 /usr/local 第三方库（Livox-SDK2 / Pangolin），裸板/重装需要
    if ! _place_usr_local "$_tmp"; then
        rm -rf "$_tmp"
        return 1
    fi

    rm -rf "$_tmp"
    return 0
}

# ── 内嵌载荷落位：整份**覆盖** hl_ws 里载荷带了的顶层成员（旧成员先备份，供回滚）──
#    ws_livox 只覆盖 install（覆盖前同样备份、现场标定目录回填），口径见下方 ws_livox 段。
#
#  与 _ensure_external_workspaces 的「已存在即跳过」是**故意不同**的：
#   · 那份是首装铺底，现场已有工作区就不该拿包里的成品盖掉别人编的；
#   · 这份是随主包一起发的 lightning 定位成品，版本与主包绑定 —— 不覆盖就会
#     「新后端 + 旧 lightning」错配（接口/配置项对不上，点建图/定位直接失败）。
#  覆盖范围 = 载荷里 hl_ws/ 的顶层成员（见本节头部 a)/b) 两种形态），备份范围与之相同：
#  已存在的成员整份拷到 $HL_WS_BACKUP_DIR，升级前没有的留 .absent.<成员> 标记。
#  _rollback 里的 _restore_hl_ws 据此还原（主包回滚，工作区跟着回滚）。
#
#  载荷若只含 hl_ws/install（prebuild_so.py --with-hl-ws 的产物，已解引用软链）就只覆盖
#  install；`build.py --ws-payload` 手工指定的整工作区包则连同 build/ 与源码树一起覆盖 —— 少了后者，
#  install 里几百个绝对路径软链会全断，两个包从 AMENT_PREFIX_PATH 静默消失（建图直接起不来）。
#  载荷也可能只带 ws_livox/ 或不含 hl_ws，此时跳过 hl_ws 覆盖段、只落位附带内容。
_apply_hl_ws_payload() {
    local _payload="$1" _tmp _dest="" _d _odom_rel
    if [ ! -f "$_payload" ]; then
        log_warning "内嵌工作区载荷不存在: $_payload，跳过"
        return 0
    fi

    _tmp=$(mktemp -d /tmp/robot-controller-hl-ws-XXXXXX)
    if ! tar -xzf "$_payload" -C "$_tmp"; then
        log_error "内嵌工作区载荷解压失败"
        rm -rf "$_tmp"
        return 1
    fi

    if [ -d "$_tmp/hl_ws" ]; then
        # 最后一道防呆：覆盖整个 install 目录前必须确认包内工作区是可用的
        if [ ! -f "$_tmp/hl_ws/install/setup.bash" ]; then
            log_error "内嵌工作区载荷缺 hl_ws/install/setup.bash，拒绝覆盖（否则现场工作区会被换坏）"
            rm -rf "$_tmp"
            return 1
        fi

        # 目标路径：现场已有的 hl_ws（候选顺序与 _probe_external_ws 一致）；
        # 一个都没有（全裸板）就按 /home/linaro 首建，与载荷里 colcon 产物的绝对路径对齐。
        for _d in /home/linaro/hl_ws /home/ubuntu/hl_ws "${HOME:-/root}/hl_ws" /opt/hl_ws; do
            if [ -f "$_d/install/setup.bash" ]; then _dest="$_d"; break; fi
        done
        if [ -z "$_dest" ]; then
            _dest="/home/linaro/hl_ws"
            log_info "现场没有可用的 hl_ws，按 $_dest 首建"
        fi

        # ── 落位范围 = 载荷里 hl_ws/ 的顶层成员（install + 可能带的 build/、源码树）──
        #  载荷形态见本节头部注释 a)/b)：只铺 install 时，b) 那份 install 里的软链会全断。
        #  这里不按名字挑，凡是包内带了的成员都整份覆盖 —— 与下面的备份范围一一对应。
        local _names=() _e _n
        for _e in "$_tmp/hl_ws"/*; do
            [ -e "$_e" ] || [ -L "$_e" ] || continue
            _names+=("$(basename "$_e")")
        done
        if [ "${#_names[@]}" -eq 0 ]; then
            log_error "内嵌工作区载荷的 hl_ws/ 为空，拒绝覆盖（否则现场工作区会被换坏）"
            rm -rf "$_tmp"
            return 1
        fi

        # ── 备份：覆盖哪些成员就备份哪些，.dest 记住落点是哪台机器上的路径 ──
        #    覆盖范围大于备份范围 = 回滚只能还原一半，留下半新半旧的工作区。
        rm -rf "$HL_WS_BACKUP_DIR"
        mkdir -p "$HL_WS_BACKUP_DIR"
        printf '%s\n' "$_dest" > "$HL_WS_BACKUP_DIR/.dest"
        for _n in "${_names[@]}"; do
            if [ -e "$_dest/$_n" ] || [ -L "$_dest/$_n" ]; then
                log_info "备份现有工作区成员: $_dest/$_n（回滚用）..."
                if ! cp -a "$_dest/$_n" "$HL_WS_BACKUP_DIR/$_n"; then
                    log_error "备份现有工作区失败: $_dest/$_n，中止覆盖（不留半新半旧状态）"
                    rm -rf "$_tmp" "$HL_WS_BACKUP_DIR"
                    return 1
                fi
            else
                : > "$HL_WS_BACKUP_DIR/.absent.$_n"
            fi
        done

        log_info "覆盖工作区: $_dest ← 包内载荷（${_names[*]}）..."
        mkdir -p "$_dest"
        for _n in "${_names[@]}"; do
            rm -rf "${_dest:?}/$_n"
            if ! cp -a "$_tmp/hl_ws/$_n" "$_dest/$_n"; then
                log_error "覆盖工作区失败: $_dest/$_n（由调用方回滚）"
                rm -rf "$_tmp"
                return 1
            fi
        done

        # ── 现场标定回填：odom_offset.yaml ──
        #   它在 hl_ws 的 install 里，但值是**每台车**的：`lidar_x` / `lidar_y` 由 App
        #   「雷达倾斜矫正」保存时写入（robot_param_apply 只替换这两行数值，同文件的
        #   ema_alpha / jump_* / corr_* 与整段标定历史注释原样保留）。整份覆盖会把它冲回
        #   编译机的值 —— 与 ws_livox 的三处标定同理，覆盖后从备份盖回这一份。
        _odom_rel="install/boustrophedon_navigation/share/boustrophedon_navigation/config/odom_offset.yaml"
        if [ -f "$HL_WS_BACKUP_DIR/$_odom_rel" ]; then
            mkdir -p "$(dirname "$_dest/$_odom_rel")"
            if cp -a "$HL_WS_BACKUP_DIR/$_odom_rel" "$_dest/$_odom_rel"; then
                log_info "现场里程计标定已回填: $_dest/$_odom_rel"
            else
                log_warning "现场里程计标定回填失败: $_odom_rel（可在 App 重新保存雷达倾斜参数）"
            fi
        fi

        _fix_ws_owner "$_dest"

        # ── 落位后自检：还剩悬空软链说明载荷本身不自洽，建图/定位会静默起不来 ──
        if _ws_has_dangling "$_dest"; then
            log_warning "工作区落位后 $_dest/install 仍有悬空软链（载荷不自洽），建图/定位可能起不来:"
            find "$_dest/install" -xtype l 2>/dev/null | head -n 5 | while read -r _l; do
                log_warning "  $_l -> $(readlink "$_l" 2>/dev/null)"
            done
            log_warning "  载荷应改用 deploy/prebuild_so.py --with-hl-ws（tar czhf 解引用软链），"
            log_warning "  或整工作区打包（install/ + build/ + 源码树，三者版本一致）"
        else
            log_info "工作区落位自检通过（install/ 无悬空软链）"
        fi
    else
        log_info "载荷不含 hl_ws/，跳过工作区覆盖"
    fi

    # ── ws_livox/install（雷达驱动 livox_ros_driver2 + FAST-LIO 成品）──
    #   与 hl_ws 同口径整份覆盖（旧 install 先备份，失败随主包回滚）：
    #   Ros2/livox 里的驱动/建图算法改动只存在于这份 install 成品里，不覆盖就等于
    #   「新后端 + 老雷达驱动」，改了也到不了车（旧口径「只在缺失时补」只覆盖得到裸板首装）。
    #   但**现场标定/调参必须原样留着**，覆盖后从备份回填三份目录：
    #     · livox_ros_driver2/share/.../config —— 雷达 IP / 安装外参（App 保存雷达参数写的就是它）；
    #     · livox_ros_driver2/share/.../launch_ROS2 —— 同上，App 会一并改写；
    #     · fast_lio/share/fast_lio/config —— 参数页「3D 建图参数」落盘处，派生副本也从它生成。
    #   包内新增的型号文件（launch/config）由 5.4a 的 _ensure_livox_models 只补缺。
    if [ -d "$_tmp/ws_livox/install" ]; then
        local _lv_dest="" _rel
        local _keep_rels=(
            "livox_ros_driver2/share/livox_ros_driver2/config"
            "livox_ros_driver2/share/livox_ros_driver2/launch_ROS2"
            "fast_lio/share/fast_lio/config"
        )
        _lv_dest=$(_probe_external_ws_dir ws_livox) || _lv_dest=""
        if [ -z "$_lv_dest" ]; then
            log_info "现场没有 ws_livox，按 /home/linaro/ws_livox 首建（包内成品）..."
            _lv_dest="/home/linaro/ws_livox"
            mkdir -p "$_lv_dest"
            if ! cp -a "$_tmp/ws_livox/." "$_lv_dest/"; then
                log_error "外部工作区落位失败: ws_livox"
                rm -rf "$_tmp"
                return 1
            fi
            _fix_ws_owner "$_lv_dest"
            # 记「升级前这台车没有 ws_livox」：失败回滚时把本次首建的 install 撤掉
            rm -rf "$LIVOX_WS_BACKUP_DIR"
            mkdir -p "$LIVOX_WS_BACKUP_DIR"
            printf '%s\n' "$_lv_dest" > "$LIVOX_WS_BACKUP_DIR/.dest"
            : > "$LIVOX_WS_BACKUP_DIR/.absent.install"
            log_success "雷达/FAST-LIO 工作区已落位: $_lv_dest"
        else
            if [ ! -f "$_tmp/ws_livox/install/setup.bash" ]; then
                log_error "内嵌载荷缺 ws_livox/install/setup.bash，拒绝覆盖（否则现场雷达驱动会被换坏）"
                rm -rf "$_tmp"
                return 1
            fi
            rm -rf "$LIVOX_WS_BACKUP_DIR"
            mkdir -p "$LIVOX_WS_BACKUP_DIR"
            printf '%s\n' "$_lv_dest" > "$LIVOX_WS_BACKUP_DIR/.dest"
            if [ -e "$_lv_dest/install" ]; then
                log_info "备份现有 ws_livox/install（回滚用）..."
                if ! cp -a "$_lv_dest/install" "$LIVOX_WS_BACKUP_DIR/install"; then
                    log_error "备份 ws_livox/install 失败，中止覆盖（不留半新半旧状态）"
                    rm -rf "$_tmp" "$LIVOX_WS_BACKUP_DIR"
                    return 1
                fi
            else
                : > "$LIVOX_WS_BACKUP_DIR/.absent.install"
            fi
            log_info "覆盖雷达/FAST-LIO 工作区: $_lv_dest/install ← 包内载荷..."
            rm -rf "${_lv_dest:?}/install"
            if ! cp -a "$_tmp/ws_livox/install" "$_lv_dest/install"; then
                log_error "覆盖 ws_livox/install 失败: $_lv_dest（由调用方回滚）"
                rm -rf "$_tmp"
                return 1
            fi
            for _rel in "${_keep_rels[@]}"; do
                [ -d "$LIVOX_WS_BACKUP_DIR/install/$_rel" ] || continue
                mkdir -p "$_lv_dest/install/$_rel"
                cp -a "$LIVOX_WS_BACKUP_DIR/install/$_rel/." "$_lv_dest/install/$_rel/" \
                    || log_warning "现场标定目录回填失败: $_rel（下次保存雷达参数可修）"
            done
            _fix_ws_owner "$_lv_dest"
            if _ws_has_dangling "$_lv_dest"; then
                log_warning "ws_livox 落位后 install/ 仍有悬空软链（载荷不自洽），雷达驱动可能起不来"
            else
                log_success "雷达/FAST-LIO 工作区已更新: $_lv_dest/install（现场标定值已回填）"
            fi
        fi
    fi
    if ! _place_usr_local "$_tmp"; then
        rm -rf "$_tmp"
        return 1
    fi

    rm -rf "$_tmp"
    if [ -n "$_dest" ]; then
        log_success "工作区已更新: $_dest/install"
    fi
    return 0
}

# ── 回滚内嵌载荷落位（无备份记录 → no-op；升级前没有的成员 → 删掉本次落位的）──
#    备份范围与 _apply_hl_ws_payload 的覆盖范围一一对应：目录成员还原、.absent.<成员> 删除。
_restore_hl_ws() {
    local _dest _n _f _restored=0
    [ -f "$HL_WS_BACKUP_DIR/.dest" ] || return 0
    _dest=$(cat "$HL_WS_BACKUP_DIR/.dest")
    [ -n "$_dest" ] || return 0

    for _f in "$HL_WS_BACKUP_DIR"/.absent.*; do
        [ -e "$_f" ] || continue
        _n=${_f##*/}
        _n=${_n#.absent.}
        log_info "回滚工作区: 升级前无 $_dest/$_n，移除本次落位的"
        rm -rf "${_dest:?}/$_n"
    done

    for _f in "$HL_WS_BACKUP_DIR"/*; do
        [ -d "$_f" ] || continue
        _n=$(basename "$_f")
        log_info "回滚工作区: 恢复 $_dest/$_n ..."
        rm -rf "${_dest:?}/$_n"
        mkdir -p "$_dest"
        if ! cp -a "$_f" "$_dest/$_n"; then
            log_warning "工作区回滚失败（拷贝出错）: $_dest/$_n"
            return 1
        fi
        _restored=$((_restored + 1))
    done

    _fix_ws_owner "$_dest"
    if [ "$_restored" -gt 0 ]; then
        log_success "工作区已回滚: $_dest"
    fi
    return 0
}

# ── 回滚内嵌载荷落位的 ws_livox/install（无备份记录 → no-op）──
#    与 _restore_hl_ws 同构，但覆盖范围只有一个成员：install。
#    `.absent.install` = 升级前这台车没有 ws_livox（本次首建）→ 回滚时删掉本次落位的。
_restore_livox_ws() {
    local _dest
    [ -f "$LIVOX_WS_BACKUP_DIR/.dest" ] || return 0
    _dest=$(cat "$LIVOX_WS_BACKUP_DIR/.dest")
    [ -n "$_dest" ] || return 0

    if [ -e "$LIVOX_WS_BACKUP_DIR/.absent.install" ]; then
        log_info "回滚工作区: 升级前无 $_dest/install，移除本次落位的"
        rm -rf "${_dest:?}/install"
        return 0
    fi
    [ -d "$LIVOX_WS_BACKUP_DIR/install" ] || return 0

    log_info "回滚工作区: 恢复 $_dest/install ..."
    rm -rf "${_dest:?}/install"
    mkdir -p "$_dest"
    if ! cp -a "$LIVOX_WS_BACKUP_DIR/install" "$_dest/install"; then
        log_warning "工作区回滚失败（拷贝出错）: $_dest/install"
        return 1
    fi
    _fix_ws_owner "$_dest"
    log_success "雷达/FAST-LIO 工作区已回滚: $_dest/install"
    return 0
}

# ── 5.4a 雷达型号文件补缺（launch / config）──
#     车机 ~/ws_livox/install 由 5.4 的内嵌载荷整份覆盖（或镜像/安装包预置），
#     历史出现过缺件：
#     缺 config/<型号>_config.json → App 保存雷达参数回「未找到可写入的雷达配置文件」，
#     驱动也读不到配置；缺 launch_ROS2/<launch> → 驱动根本起不来（2026-10-13 90 号车实测）。
#     包内 deploy/livox/<型号>/{launch_ROS2,config}/ 由 build.py 的 collect_livox_model_files
#     按 config/models/lidars.yaml 收齐（三个型号共 6 个文件，几十 KB）—— 纯数据/脚本，
#     拷到位即生效，不用 colcon build，所以能走 OTA 补。
#
#     **只补缺、绝不覆盖**：现场改过的雷达 IP / 安装外参就写在该 config json 里
#     （App 保存雷达参数写的就是同一份文件，见 app/services/lidar_apply.py），
#     覆盖等于把已标定好的车冲回出厂值。判据与 lidar_apply._targets 一致：文件存在即跳过。
#
#     失败一律只告警、不阻断升级：老车缺件不该升不动级，但缺了什么必须打出来（不许静默）。
_ensure_livox_models() {
    local _pkg="$INSTALL_DIR/deploy/livox" _ws="" _type _share _src _kind _f _bn _dst
    local _n=0 _d
    if [ ! -d "$_pkg" ]; then
        log_info "包内无 deploy/livox（无雷达型号文件可补），跳过"
        return 0
    fi
    # 工作区候选顺序与 start.sh 4e-0 / lidar_apply._find_ws 一致；
    # ${HOME:-/root} 不能直接写 $HOME：本脚本 set -u，systemd-run 起的独立单元没有 HOME
    for _d in /home/linaro/ws_livox /home/ubuntu/ws_livox "${HOME:-/root}/ws_livox"; do
        if [ -f "$_d/install/setup.bash" ]; then _ws="$_d"; break; fi
    done
    if [ -z "$_ws" ]; then
        log_warning "未找到 ws_livox 工作区（install/setup.bash），跳过雷达型号文件补缺"
        return 0
    fi
    # 型号取**现场** config.yaml 的 lidar_type（升级保留现场值）；缺键时与
    # sbRos/config/__init__.py、start.sh 4e-0 同一兜底值。
    # `|| true`：本文件是 set -e + pipefail，config.yaml 万一读不到（sed 退 2）不能让
    # 整轮升级中止 —— 后面还有 [ -n ] 兜底默认值。
    _type=$(sed -nE "s/^[[:space:]]*lidar_type[[:space:]]*:[[:space:]]*[\"']?([^\"'[:space:]#]+).*/\1/p" \
        "$INSTALL_DIR/config/config.yaml" 2>/dev/null | head -1) || true
    [ -n "$_type" ] || _type="mid360s"
    if [ ! -d "$_pkg/$_type" ]; then
        log_warning "包内没有雷达型号 '$_type' 的型号文件（$_pkg/$_type 不存在），未补件"
        log_warning "  核对 config.yaml 的 lidar_type 拼写，或把该型号补进 config/models/lidars.yaml"
        return 0
    fi
    _share="$_ws/install/livox_ros_driver2/share/livox_ros_driver2"
    _src="$_ws/src/livox_ros_driver2"
    for _kind in launch_ROS2 config; do
        for _f in "$_pkg/$_type/$_kind"/*; do
            [ -f "$_f" ] || continue
            _bn=$(basename "$_f")
            # install(share) 侧与 src 侧各查一次；src 侧只在 src 目录存在时补
            # （镜像预置的车机只有 install 成品，没有 src）
            for _dst in "$_share/$_kind/$_bn" "$_src/$_kind/$_bn"; do
                case "$_dst" in
                    "$_src"/*) [ -d "$_src" ] || continue ;;
                esac
                [ -e "$_dst" ] && continue
                # 每一步都不给 set -e 留中止整轮升级的口子（补件本就不该阻断升级）
                if ! mkdir -p "$(dirname "$_dst")" 2>/dev/null; then
                    log_warning "建目录失败: $(dirname "$_dst")"
                    continue
                fi
                if cp -f "$_f" "$_dst" 2>/dev/null; then
                    _fix_ws_owner "$_dst"    # 本脚本以 root 跑，属主要交还 linaro
                    log_info "补缺: $_dst"
                    _n=$((_n + 1))
                else
                    log_warning "写入失败: $_dst"
                fi
            done
        done
    done
    if [ "$_n" -gt 0 ]; then
        log_success "雷达型号文件补缺完成: $_n 个（型号 $_type；只补缺、不覆盖现场 IP/外参）"
        log_warning "  若本车此前保存雷达参数报「未找到可写入的雷达配置文件」，升级后重新保存一次即可下发"
    else
        log_info "雷达型号文件齐全（型号 $_type），无需补缺 ✓"
    fi
    return 0
}

# ── lightning 定位配置须对**运行用户**可写 ──
#     loc_server 以 linaro 身份跑（start.sh 4e-6 `sudo -u linaro`），切图要就地改 map_path、
#     start.sh 4e-6 要就地改点云主题 ⟹ 该文件须对 linaro 可写。本脚本以 root 跑，补出来的
#     文件带 root 属主，故每次都要交还。
#     只放**文件**、不放目录写权限 —— _ensure_runtime_essentials 里的
#     `chown -R root:root $install_dir` + `chmod -R u+rwX,go+rX` 会把同目录的 config.yaml
#     一起放开，那是现场配置真源，不能被 linaro 改（本函数在 :518，排在那一步之后）。
_lightning_yaml_perm() {
    local _f="$INSTALL_DIR/config/lightning.yaml"
    [ -f "$_f" ] || return 0
    if [ "$(id -u)" = "0" ] && id linaro >/dev/null 2>&1; then
        chown linaro:linaro "$_f" 2>/dev/null || log_warning "lightning 配置属主未交还 linaro: $_f"
    fi
    chmod 644 "$_f" 2>/dev/null || true
}

# ── lightning 定位配置：迁到**程序面**现场配置目录（只补缺、不覆盖）──
#     lightning 的配置（default_livox.yaml）原在**源码路径** hl_ws/src/lightning-lm-master/config/
#     下，被 4 处共同消费：start.sh 4e-6（开机常驻定位就地改点云主题）、robot_actions 的
#     loc_server（切图改 map_path，**Cython 保护包**）、建图 run_slam_online（共用同一份）、
#     app/services/lidar_apply.py（机型点云主题派生）。成品镜像车只有 install 成品、没有 src
#     → 四处一起打不开 → 定位进程 `YAML::BadFile` abort（2026-10-14 在 192.168.90.1 实测）。
#     真源改到与 config.yaml **同目录**的 $INSTALL_DIR/config/lightning.yaml：该目录本就在
#     本脚本的持久化回收名单里（见 :426-452），现场值不会被升级冲掉；也不参与清车 / 清地图。
#     解析链（四处必须口径一致，见 robot_actions/paths.py::lightning_yaml() /
#     app lidar_apply.py::_lightning_yaml / start.sh 4e-6）：env > config.yaml 键 > 本落点
#     > 旧 src（老车未迁移兜底）> install 成品（成品车兜底）。
#     **只补缺、不覆盖**：本落点已有就跳过（现场改过的 map_path 等不被冲）。
#     源候选顺序：**旧 src 现场文件优先**（它含现场 map_path / 主题，做一次性迁移）→
#     install 树 lib/ share/（与本机 lightning 二进制同源）→ 包内 deploy/lightning/。
#     失败只告警、不阻断升级。
_ensure_lightning_yaml() {
    local _ws="" _d _dst _src _old _ts _done=0
    _dst="$INSTALL_DIR/config/lightning.yaml"
    if [ -e "$_dst" ]; then
        log_info "lightning 定位配置已存在: $_dst（只补缺、不覆盖现场值 ✓）"
        _lightning_yaml_perm
        return 0
    fi
    # 工作区候选顺序与 _ensure_livox_models / start.sh 4e-* 一致
    for _d in /home/linaro/hl_ws /home/ubuntu/hl_ws "${HOME:-/root}/hl_ws"; do
        if [ -d "$_d" ]; then _ws="$_d"; break; fi
    done
    mkdir -p "$INSTALL_DIR/config"
    for _src in \
        "${_ws:+$_ws/src/lightning-lm-master/config/default_livox.yaml}" \
        "${_ws:+$_ws/install/lightning/lib/lightning/config/default_livox.yaml}" \
        "${_ws:+$_ws/install/lightning/share/lightning/config/default_livox.yaml}" \
        "$INSTALL_DIR/deploy/lightning/default_livox.yaml"; do
        [ -n "$_src" ] || continue
        [ -f "$_src" ] || continue
        if cp -f "$_src" "$_dst" 2>/dev/null; then
            log_success "lightning 定位配置已就位: $_dst ← $_src（只补缺、不覆盖）"
            _done=1
            break
        fi
        log_warning "写入失败: $_dst（源 $_src）"
    done
    if [ "$_done" -eq 0 ]; then
        log_warning "未找到可用的 default_livox.yaml 源（hl_ws 与包内 deploy/lightning 都缺），未补件"
        log_warning "  缺它时定位 / 建图进程会因 YAML::BadFile 起不来"
        return 0
    fi
    # 迁移收尾：旧 src 的现场值已搬到程序面，把旧文件改名为可回滚备份。
    # **不建软链** —— 软链会让「写新落点」变成「写回源码树」，正是这次要消灭的形态；
    # 解析链以本落点优先，旧文件留着只是冗余真源（误删 / 误改会带来"改了这个不生效"）。
    if [ -n "$_ws" ]; then
        _old="$_ws/src/lightning-lm-master/config/default_livox.yaml"
        if [ -f "$_old" ]; then
            _ts=$(date +%Y%m%d_%H%M%S)
            if mv "$_old" "$_old.bak-$_ts" 2>/dev/null; then
                log_success "旧源码树配置已备份: $_old.bak-$_ts（不再作为真源，可一键回滚）"
            else
                log_warning "旧源码树配置改名失败: $_old（保留原样；解析链仍以新落点优先）"
            fi
        fi
    fi
    _lightning_yaml_perm
    return 0
}

# ── 定位 ROS2 工作区（候选顺序与 start.sh 4e-* 一致）──
#    候选＝新位置 ~/ros_ws 打头、旧位置 ~/sb/v2.0/ros_ws（2026-10-14 前）兜底。
#    ${HOME:-/root} 不能直接写 $HOME：本脚本 set -u，而 App/平台触发的升级走
#    systemd-run 独立单元（见 app/routes/system.py:_launch_apply_detached），
#    systemd 给 transient 单元的环境里**没有 HOME** → `$HOME` 未绑定报错，
#    而这句在 $( ) 里、只带走子 shell → `if ! _ws=$(...)` 判成「未找到工作区」→
#    静默跳过整个 ROS2 段（不 colcon build、不编译、不验证）却照样报「升级完成」。
#    2026-09-24 90 号车踩到：后端升到 2.0.175、ROS 侧一步没做，正是本文件 940-943
#    行警告的「版本升级成功但功能不生效」。前两个候选是绝对路径，本就够用，
#    这里只保证展开安全。
_find_ros_ws() {
    local _d
    # 新位置 ~/ros_ws 优先（与 ~/hl_ws、~/ws_livox 同级）；旧位置 ~/sb/v2.0/ros_ws 兜底，
    # 供 _migrate_ros_ws_legacy 搬迁失败或本轮未搬迁的机器继续工作。
    for _d in /home/linaro/ros_ws /home/ubuntu/ros_ws "${HOME:-/root}/ros_ws" \
              /home/linaro/sb/v2.0/ros_ws /home/ubuntu/sb/v2.0/ros_ws "${HOME:-/root}/sb/v2.0/ros_ws"; do
        if [ -n "$_d" ] && [ -f "$_d/install/setup.bash" ]; then
            echo "$_d"
            return 0
        fi
    done
    return 1
}

# ── 判断本机是否「ROS 机型」（用于区分 _find_ros_ws 失败到底是哪种含义）──
#    _find_ros_ws 返回失败有两种截然相反的语义：
#      · 非 ROS 机型（纯后端机器）→ sbRosPackage 本就不适用，跳过是对的；
#      · ROS 机型却找不到工作区（工作区被删 / 改名 / 挂载丢失）→ 更新包里明明带着
#        sbRosPackage，却一步不做还报「升级完成」，正是本文件 ROS2 段开头警告的
#        「版本升级成功但功能不生效」。
#    故用两条与本脚本无关的外部硬证据判断机型：ROS 装过（/opt/ros/<distro>）
#    且 sb 部署过（/home/{linaro,ubuntu}/sb/v2.0）。两条都成立才认为「本机应该
#    有工作区」，避免误伤纯后端机型。
_looks_like_ros_machine() {
    local _d _has_ros=0 _has_sb=0
    for _d in /opt/ros/humble /opt/ros/*; do
        [ -f "$_d/setup.bash" ] && { _has_ros=1; break; }
    done
    for _d in /home/linaro/sb/v2.0 /home/ubuntu/sb/v2.0; do
        [ -d "$_d" ] && { _has_sb=1; break; }
    done
    [ "$_has_ros" = "1" ] && [ "$_has_sb" = "1" ]
}

# ── 本机是否装过 ROS（/opt/ros/<distro>/setup.bash 存在）──
#    仅用于「首次安装该不该从零建 ROS2 工作区」的判据：
#      · 有 ROS  = 本机要有 ROS 侧 → 首装时工作区缺了就建；
#      · 没有 ROS = 纯后端机型 → sbRosPackage 不适用，跳过。
#    与 _looks_like_ros_machine 的区别：后者把「sb/v2.0 已存在」也当证据，而首装时
#    sb/v2.0 可能正是本轮 install 才建出来的（甚至尚未建），不能当「本该有工作区」的判据。
_ros_installed() {
    local _d
    for _d in /opt/ros/humble /opt/ros/*; do
        [ -f "$_d/setup.bash" ] && return 0
    done
    return 1
}

# ── 首次安装：从零建 ROS2 工作区骨架（ROS 机型此前从未预置过 ~/ros_ws）──
#    update.sh 只会「更新已存在」的工作区，从不新建；OTA 侧 remote_update_ros.py 才会
#    mkdir -p ~/ros_ws/src。一键首装缺这一步 → 新机 / 裸板卡在 5.5 并回滚
#    （2026-10-14 90 号车实测）。这里只建「空工作区 + src/」并交还属主，真正的源码同步 /
#    colcon build / 源码保护 / 残留扫描仍由 _deploy_ros_workspace 后半段完成 —— 不重写一遍，
#    与 OTA 侧口径也不分叉。
#    定位家目录用 sb/v2.0（数据面）：它先于工作区存在、卸载也不删，比工作区本身可靠。
_bootstrap_ros_ws() {
    local _cand _home="" _ws _owner _group
    for _cand in /home/linaro /home/ubuntu; do
        if [ -d "$_cand/sb/v2.0" ]; then _home="$_cand"; break; fi
    done
    if [ -z "$_home" ] && [ -n "${HOME:-}" ] && [ -d "$HOME/sb/v2.0" ]; then
        _home="$HOME"
    fi
    # 都没有时回落 linaro：与 _ensure_external_workspaces 的落位口径（/home/linaro）一致
    [ -n "$_home" ] || _home="/home/linaro"
    _ws="$_home/ros_ws"
    mkdir -p "$_ws/src" || return 1
    # 属主必须交给部署用户：root 身份 colcon build 会在工作区留下 root 属主文件，
    # 之后以属主身份跑的 colcon / 节点会因权限失败（见 _ros_run_as_owner 注释）。
    _owner=$(stat -c %U "$_home" 2>/dev/null || echo linaro)
    [ "$_owner" = "root" ] && _owner="linaro"
    _group=$(stat -c %G "$_home" 2>/dev/null || echo "$_owner")
    [ "$_group" = "root" ] && _group="$_owner"
    chown -R "$_owner:$_group" "$_ws" 2>/dev/null || log_warning "工作区属主交还失败: $_owner"
    echo "$_ws"
    return 0
}

# ── 一次性搬运：把 ROS2 工作区从数据面搬到程序面 ──
#    2026-10-14 起工作区新位置 = ~/ros_ws（与 ~/hl_ws、~/ws_livox 同级）；旧位置
#    ~/sb/v2.0/ros_ws 与 data/maps/logs 混放（那三个是数据面：卸载保留；工作区是程序面：
#    卸载删除），本次收敛掉。同分区 mv 不是拷贝，毫秒级。
#    ⚠ 但 build/ 不能跟着搬：CMake 把**绝对源码路径**烙进去了 —— CMakeCache.txt 记着
#      <旧路径>/build/<pkg>，Makefile 记着 <旧路径>/src/<pkg>。整个目录 mv 之后 colcon 一进
#      cmake_check_build_system 就报 "The current CMakeCache.txt directory … is different
#      than the directory … where CMakeCache.txt was created" 与 "source directory
#      <旧路径>/src/<pkg> does not exist"，整轮升级失败回滚（2026-10-14 90 号车实测）。
#      build/ 是纯中间产物，删掉让 colcon 按新路径从头 cmake 一遍即可；install/ 用相对前缀
#      （COLCON_CURRENT_PREFIX）不受影响，且 colcon build 每轮本就会重新落 install/，
#      故保留不删 —— _find_ros_ws 还要靠它识别机型。
#    三种情形：
#      · 只有旧位置（存量车）→ 搬 + 清 build/；搬不动就 warning 后继续用旧位置
#        （_find_ros_ws 留着兜底）。
#      · 只有新位置（新车 / 已搬过）→ 什么都不做；但若 build/ 里还烙着旧路径
#        （上一轮"搬到一半就失败回滚"留下的 build/），一并清掉 —— 否则这台车此后每次升级
#        都会卡在 colcon 同一步，永远升不上去。
#      · 新旧都有 → 保持原样、一个都不删，交人工确认（自动删＝有丢数据的风险）。
#    必须在 _find_ros_ws 之前调用，否则会先命中旧路径，工作区永远搬不走。
# ── OTA 配置键补齐：保留现场值，只插入新版本模板新增的键 ──
# 必须在新版 Python 依赖安装之后调用（工具来自 subei-sbkit）。
# 清单模式先全量预检再提交；任一 required 项失败时整批不落盘并回滚升级。
_migrate_ota_parameters() {
    local _pkg="$1" _install="$2" _out _rc
    if [ -f "$_pkg/ota_parameters.json" ]; then
        _out=$(python3 -m sbkit.deploy.ota_parameters \
            --manifest "$_pkg/ota_parameters.json" \
            --root "$_pkg" \
            --var "install_dir=$_install" \
            --json 2>&1) && _rc=0 || _rc=$?
        if [ "$_rc" -eq 0 ]; then
            log_success "OTA 参数键批量迁移: $_out"
        else
            log_error "OTA 参数键批量迁移失败（本批未提交，现场文件保持不变）: $_out"
            return 1
        fi
        return 0
    fi

    # 兼容尚未携带 ota_parameters.json 的旧包/定制包。
    if [ -f "$_pkg/config/config.yaml" ] && [ -f "$_install/config/config.yaml" ]; then
        _out=$(python3 -m sbkit.deploy.ota_parameters \
            --template "$_pkg/config/config.yaml" \
            --target "$_install/config/config.yaml" \
            --mode yaml 2>&1) && _rc=0 || _rc=$?
        if [ "$_rc" -eq 0 ]; then
            log_success "config.yaml 参数键迁移: $_out"
        else
            log_error "config.yaml 通用参数键补齐失败（保留现场文件）: $_out"
            return 1
        fi
    fi
    if [ -f "$_pkg/deploy/env.template" ] && [ -f /etc/robot-controller/env ]; then
        _out=$(python3 -m sbkit.deploy.ota_parameters \
            --template "$_pkg/deploy/env.template" \
            --target /etc/robot-controller/env \
            --mode env 2>&1) && _rc=0 || _rc=$?
        if [ "$_rc" -eq 0 ]; then
            log_success "env 参数键迁移: $_out"
        else
            log_warning "env 通用参数键补齐失败（保留现场文件）: $_out"
        fi
    fi
}


_migrate_ros_ws_legacy() {
    local _home _old _new
    for _home in /home/linaro /home/ubuntu "${HOME:-}"; do
        [ -n "$_home" ] || continue
        _old="$_home/sb/v2.0/ros_ws"
        _new="$_home/ros_ws"
        if [ -d "$_old" ]; then
            if [ -d "$_new" ]; then
                log_warning "新旧 ROS2 工作区同时存在，保持原样待人工确认: $_old / $_new"
                continue
            fi
            log_info "ROS2 工作区迁出数据面: $_old → $_new"
            if mv "$_old" "$_new"; then
                rm -rf "$_new/build"
                log_success "ROS2 工作区已迁移: $_new"
            else
                log_warning "ROS2 工作区迁移失败，本轮继续沿用旧位置: $_old"
            fi
        elif [ -d "$_new/build" ] && grep -rIl --include=CMakeCache.txt -e "$_old" "$_new/build" >/dev/null 2>&1; then
            # 已在新位置，旧位置也不在了，但 build/ 仍烙着旧路径 → 上一轮迁移失败回滚的残留。
            # 不清掉的话这台车此后每次升级都在 colcon 同一步失败（2026-10-14 90 号车实测）。
            log_warning "ROS2 工作区已在新位置，但 build/ 残留旧路径，清掉以按新位置重建: $_new/build"
            rm -rf "$_new/build"
        fi
    done
    return 0
}

# ── 以工作区属主身份执行一段脚本（写成临时文件再执行，规避 sudo + bash -lc 的引号嵌套）──
#    ros_ws 属于 linaro：root 身份 colcon build 会在工作区留下 root 属主的文件，
#    之后 linaro 身份跑的 colcon / 节点会因权限失败。
_ros_run_as_owner() {
    local _ws="$1" _body="$2" _owner _tmp _rc=0
    _owner=$(stat -c %U "$_ws" 2>/dev/null || echo root)
    _tmp=$(mktemp /tmp/robot-controller-ros-XXXXXX.sh)
    printf '%s\n' "$_body" > "$_tmp"
    chmod 755 "$_tmp"
    if [ "$_owner" != "root" ] && [ "$(id -u)" = "0" ]; then
        chown "$_owner" "$_tmp" 2>/dev/null || true
        sudo -u "$_owner" bash -lc "bash $_tmp" && _rc=0 || _rc=$?
    else
        bash -lc "bash $_tmp" && _rc=0 || _rc=$?
    fi
    rm -f "$_tmp"
    return $_rc
}

# ── 把工作区里由 root 新建的文件交还属主 ──
#    update.sh 是 root 跑的，rsync -a / cp 会把文件属主写成 root；而 colcon build 与节点
#    都以工作区属主（linaro）身份运行，源码树里混入 root 属主文件会让它们在写 egg-info /
#    __pycache__ 时直接失败。remote_update_ros.py 全程走 SFTP（linaro 身份）所以没这问题，
#    我们在机版必须显式交还。非 root 或属主就是 root 时是 no-op。
_ros_chown() {
    local _ws="$1"; shift
    local _owner _group
    [ "$(id -u)" = "0" ] || return 0
    _owner=$(stat -c %U "$_ws" 2>/dev/null || echo root)
    [ "$_owner" = "root" ] && return 0
    _group=$(stat -c %G "$_ws" 2>/dev/null || echo "$_owner")
    chown -R "$_owner:$_group" "$@" 2>/dev/null || {
        log_warning "交还属主失败($_owner): $*"
        return 0
    }
}

# ── 备份 ROS2 侧（只备份要动的这 5 个包）──
#    install/<pkg> 是运行期真正加载的东西（Cython 后的 .so + bin/lib 入口），回滚必须换回去；
#    src/<pkg> 一并备份，让回滚后的工作区与升级前完全一致。
_ros_backup() {
    local _ws="$1" _p
    rm -rf "$ROS_WS_BACKUP_DIR"
    mkdir -p "$ROS_WS_BACKUP_DIR/src" "$ROS_WS_BACKUP_DIR/install"
    for _p in $ROS_PKGS; do
        if [ -d "$_ws/src/$_p" ]; then
            cp -a "$_ws/src/$_p" "$ROS_WS_BACKUP_DIR/src/" 2>/dev/null || true
        fi
        if [ -d "$_ws/install/$_p" ]; then
            cp -a "$_ws/install/$_p" "$ROS_WS_BACKUP_DIR/install/" 2>/dev/null || true
        fi
    done
    log_info "ROS2 备份完成: $ROS_WS_BACKUP_DIR"
}

# ── 回滚 ROS2 侧（无备份 / 无工作区时是 no-op）──
_ros_restore() {
    local _ws _p
    if [ ! -d "$ROS_WS_BACKUP_DIR" ]; then
        return 0
    fi
    if ! _ws=$(_find_ros_ws); then
        log_warning "未找到 ROS2 工作区，无法恢复 ROS2 备份"
        return 1
    fi
    log_info "恢复 ROS2 工作区: $ROS_WS_BACKUP_DIR → $_ws"
    for _p in $ROS_PKGS; do
        if [ -d "$ROS_WS_BACKUP_DIR/install/$_p" ]; then
            rm -rf "$_ws/install/$_p"
            cp -a "$ROS_WS_BACKUP_DIR/install/$_p" "$_ws/install/$_p"
        fi
        if [ -d "$ROS_WS_BACKUP_DIR/src/$_p" ]; then
            rm -rf "$_ws/src/$_p"
            cp -a "$ROS_WS_BACKUP_DIR/src/$_p" "$_ws/src/$_p"
        fi
    done
    rm -rf "$ROS_WS_BACKUP_DIR"
    return 0
}

# ── ROS2 工作区更新主流程：同步源码 → colcon build → Cython 保护 → 残留扫描 ──
#    返回 0 = 成功，或本机不适用（已跳过）；非 0 = 失败，调用方据此回滚（与主包同生死）。
#    失败路径一律「恢复备份 + 删除暂存源码」，源码不能以明文形式留在车上。
#    本机无 ROS2 工作区时（新机首装 / 被删 / 挂载丢失），先由 _bootstrap_ros_ws 从零建骨架再走同一流程。
_deploy_ros_workspace() {
    local _src="$INSTALL_DIR/sbRosPackage" _cython _ws _p _pkg_dir _n_left _pat _i

    # 先收敛位置：存量车的工作区还在数据面 (~/sb/v2.0/ros_ws)，搬到 ~/ros_ws 后再走后续流程，
    # 否则下面的 _find_ros_ws 会命中旧路径，工作区永远留在数据面。
    _migrate_ros_ws_legacy

    if [ ! -d "$_src" ]; then
        log_info "更新包内无 sbRosPackage，跳过 ROS2 工作区更新"
        return 0
    fi
    if ! _ws=$(_find_ros_ws); then
        # 找不到工作区要先问「本机该不该有」：
        #   · 本机装过 ROS → 工作区本该有：从未预置（新机 / 裸板）/ 被删 / 改名 / 挂载丢失，
        #     一律「缺就建」—— 包内带着完整 sbRosPackage，直接从零建工作区，后面同步 /
        #     colcon build / 保护 / 残留扫描照走，出来的 ROS 侧与后端同版本。不建的话新机
        #     永远装不上、老机也会被这条判死（2026-10-14 90 号车实测：一路走到本行后被判
        #     失败并回滚）。
        #     这不是「静默跳过」：真会 colcon build 出一个新 ROS 侧，原保险要防的
        #     「包里带 sbRosPackage 却一步不做还报成功」并不成立。
        #   · 本机没装 ROS（纯后端机型）→ sbRosPackage 本就不适用，跳过，否则那种机器永远升不了。
        if _ros_installed; then
            if _looks_like_ros_machine; then
                log_warning "本机是 ROS 机型却找不到 ROS2 工作区（被删 / 改名 / 挂载丢失？），从包内 sbRosPackage 从零重建"
            else
                log_info "首次在 ROS 机型上安装，本机尚无 ROS2 工作区，从包内 sbRosPackage 从零创建"
            fi
            if ! _ws=$(_bootstrap_ros_ws); then
                log_error "创建 ROS2 工作区失败"
                rm -rf "$_src"
                return 1
            fi
            log_success "ROS2 工作区就绪: $_ws"
        else
            log_warning "未找到 ROS2 工作区（~/ros_ws/install/setup.bash），本机非 ROS 机型，跳过 sbRosPackage 更新"
            rm -rf "$_src"
            return 0
        fi
    fi
    _cython="$INSTALL_DIR/deploy/ros2/cython_build_ros.py"
    if [ ! -f "$_cython" ]; then
        log_error "更新包缺少 ROS2 源码保护脚本: $_cython"
        rm -rf "$_src"
        return 1
    fi
    log_info "ROS2 工作区: $_ws"

    #     文案留给现场用户看，不出现 colcon/编译 这类术语（同「正在更新系统文件」）
    _write_status "updating" "正在更新系统文件（机器人程序）..."
    _ros_backup "$_ws"

    # ── 1. 同步源码 ──
    #    --delete：包内已下线/改名的模块必须从工作区一起消失，否则 colcon 仍带着旧文件构建
    for _p in $ROS_PKGS; do
        if [ ! -d "$_src/$_p" ]; then
            log_error "更新包缺少 ROS2 包: $_p"
            _ros_restore || true
            rm -rf "$_src"
            return 1
        fi
        if ! rsync -a --delete --exclude='__pycache__/' --exclude='*.pyc' \
                "$_src/$_p/" "$_ws/src/$_p/"; then
            log_error "同步 $_p 源码失败"
            _ros_restore || true
            rm -rf "$_src"
            return 1
        fi
        _ros_chown "$_ws" "$_ws/src/$_p"
    done
    log_success "ROS2 源码已同步: $(echo $ROS_PKGS | tr ' ' ',')"

    # ── 2. colcon build ──
    #    输出落日志文件（可能很长，不能灌进 p09 的管道），只在失败时打末尾几行
    log_info "colcon build --packages-select $ROS_PKGS ..."
    if ! _ros_run_as_owner "$_ws" "$(cat <<EOF
set -e
cd '$_ws'
$_ROS_ENV
colcon build --packages-select $ROS_PKGS
EOF
)" >"$ROS_BUILD_LOG" 2>&1; then
        log_error "colcon build 失败，日志末尾（完整: $ROS_BUILD_LOG）:"
        tail -25 "$ROS_BUILD_LOG" 2>/dev/null | sed 's/^/      /' || true
        _ros_restore || true
        rm -rf "$_src"
        return 1
    fi
    log_success "colcon build 完成"

    # ── 3. 源码保护：install/site-packages 下的 .py 编译成 .so 并删源码 ──
    cp -f "$_cython" "$_ws/cython_build_ros.py"
    _ros_chown "$_ws" "$_ws/cython_build_ros.py"
    for _p in $ROS_PY_PKGS; do
        # -path 精确锚定 '*/site-packages/<包名>'，**不能**用宽松的 '*/site-packages/*'：
        # setuptools 在 site-packages 下落有构建中间目录 build/temp.linux-*/<包名>，
        # 它也满足宽松模式，且 find 常先命中它 —— 于是 cython_build_ros 去编那个空目录，
        # 真正的 site-packages/<包名>/*.py 没被编译，残留扫描判 LEFTOVER、整轮升级回滚
        # （2026-10-04 90 号车实测：sb_ros_log 卡在此处，包与版本都白打一遍）。
        _pkg_dir=$(_ros_run_as_owner "$_ws" "find '$_ws/install/$_p' -type d -name '$_p' -path '*/site-packages/$_p' | head -1")
        if [ -z "$_pkg_dir" ]; then
            log_error "未找到 $_p 的 site-packages 包目录（安装不完整）"
            _ros_restore || true
            rm -rf "$_src"
            return 1
        fi
        log_info "[保护] $_p → $_pkg_dir"
        if ! _ros_run_as_owner "$_ws" "$(cat <<EOF
set -e
cd '$_ws'
python3 cython_build_ros.py '$_pkg_dir'
EOF
)"; then
            log_error "$_p Cython 编译失败（禁止以明文源码形式上线）"
            _ros_restore || true
            rm -rf "$_src"
            return 1
        fi
        # src 下业务源码删除（保留 __init__.py / setup.py / package.xml 等构建文件）
        find "$_ws/src/$_p" -type f -name '*.py' ! -name '__init__.py' ! -name 'setup.py' \
            -delete 2>/dev/null || true
        # colcon/setuptools 在 build/<pkg>/build/lib/ 留的 staging 副本一并清掉
        find "$_ws/build/$_p/build" -type f -name '*.py' ! -name '__init__.py' \
            -delete 2>/dev/null || true
        find "$_ws/build/$_p" -type d -name __pycache__ -exec rm -rf {} + 2>/dev/null || true
    done

    # ── 4. 验证：import 冒烟 + 残留源码扫描（判据与 remote_update_ros.py 同源）──
    #    「编译成功」不等于「源码没了」—— src / build staging 都可能是漏网点，编译后再扫
    #    src/install/build 三棵树取证。有残留即判失败；取不到 LEFTOVER_COUNT 同样判失败
    #    （未知不等于没残留，放行等于拿"没证据"冒充"没残留"）。
    _write_status "updating" "正在校验机器人程序..."
    _ros_run_as_owner "$_ws" "$(cat <<EOF
$_ROS_ENV
python3 -c "import sb_ros_log.log, robot_actions.servers.mapping_server, robot_actions.servers.loc_server, robot_actions.servers.nav_server, robot_actions.servers.region_server, robot_actions.segment_planner, robot_path_follower.path_follower; print('IMPORT_OK')"
WS='$_ws'
TMP=\$(mktemp)
for p in $ROS_PY_PKGS; do
  for d in "\$WS/src/\$p" "\$WS/install/\$p" "\$WS/build/\$p"; do
    [ -d "\$d" ] || continue
    find "\$d" -name '*.py' ! -name '__init__.py' ! -name 'setup.py' ! -path '*/__pycache__/*' ! -path '*/prefix_override/*' >> "\$TMP" 2>/dev/null
  done
done
echo "LEFTOVER_COUNT=\$(wc -l < "\$TMP")"
sed 's|^|    |' "\$TMP"
rm -f "\$TMP"
EOF
)" >"$ROS_VERIFY_LOG" 2>&1
    sed 's/^/      /' "$ROS_VERIFY_LOG" 2>/dev/null || true
    if ! grep -q "IMPORT_OK" "$ROS_VERIFY_LOG" 2>/dev/null; then
        log_error "ROS2 编译产物 import 验证失败（见 $ROS_VERIFY_LOG）"
        _ros_restore || true
        rm -rf "$_src"
        return 1
    fi
    _n_left=$(grep -oE 'LEFTOVER_COUNT=[0-9]+' "$ROS_VERIFY_LOG" 2>/dev/null | head -1 | cut -d= -f2)
    if [ -z "$_n_left" ]; then
        log_error "残留源码扫描未返回结果，无法确认源码未落车（见 $ROS_VERIFY_LOG）"
        _ros_restore || true
        rm -rf "$_src"
        return 1
    fi
    if [ "$_n_left" -gt 0 ]; then
        log_error "ROS2 侧仍残留 $_n_left 个业务 .py —— 源码保护不完整"
        _ros_restore || true
        rm -rf "$_src"
        return 1
    fi
    log_success "ROS2 源码保护完成（src/install/build 三棵树无业务 .py，运行期仅 .so）"

    # ── 5. 清掉在跑的旧实例，让第 6 段的服务重启把它们换成刚落的 .so ──
    #    这些节点正常由 start.sh（4e-2 / 4e-5 / 4e-7）拉起，属于 robot-controller.service
    #    的 cgroup，restart 会自动换掉；但部署工具（deploy/ros2/remote_update_ros.py）是经
    #    SSH 会话 nohup 起的，进程落在 user.slice/session-*.scope —— restart 碰不到它们，
    #    start.sh 的 _ensure_user 又判「运行中 ✓」跳过启动，于是新 .so 落了盘、进程仍跑旧
    #    代码，表现为「升级成功但功能不生效」（2026-09-24 90 号车实测）。显式清一遍把
    #    会话态纠正回服务 cgroup；正跑的作业随之停下，与 restart 的语义一致。
    for _pat in 'install/robot_actions/bin' 'robot_path_follower/lib' 'install/lidar_tilt_correction'; do
        pkill -9 -f "$_pat" 2>/dev/null || true
    done
    # 等它们真正死透：否则 start.sh 的 _ensure_user 会把「正在退出」的实例当成已就绪而跳过启动
    for _i in $(seq 1 5); do
        pgrep -f 'install/robot_actions/bin|robot_path_follower/lib|install/lidar_tilt_correction' \
            >/dev/null 2>&1 || break
        sleep 1
    done

    rm -rf "$ROS_WS_BACKUP_DIR"
    # 暂存源码用完即删：业务源码只在 ros_ws 里以编译产物形式存在
    rm -rf "$_src"
    rm -f "$ROS_BUILD_LOG" "$ROS_VERIFY_LOG"
    return 0
}


# ═══════════════════════════════════════════════════════════
#  主入口
# ═══════════════════════════════════════════════════════════

if [ "$EUID" -ne 0 ]; then
    echo "请以 root 身份运行: sudo bash deploy/update.sh"
    exit 1
fi

mkdir -p "$TMP_DIR" "$(dirname "$STATUS_FILE")"
# 子命令执行前先落 idle；`--status` 只读状态，不能把正在进行的升级进度覆写掉
if [ "${1:-}" != "--status" ]; then
    _write_status "idle" "等待操作"
fi

# ── 预处理：提取 --force-compile 开关（兼容与其他参数共用）──
#     --source-only 已废弃：源码不允许落车，传入即报错退出
_ARGS=()
for _arg in "$@"; do
    if [ "$_arg" = "--source-only" ]; then
        log_error "--source-only 已废弃：后端禁止源码部署，一律走 Cython 编译"
        exit 1
    elif [ "$_arg" = "--force-compile" ]; then
        _FORCE_COMPILE=true
    else
        _ARGS+=("$_arg")
    fi
done
set -- "${_ARGS[@]}"

case "${1:-}" in
    --check)
        check_update
        ;;
    --apply)
        apply_update "${2:-}"
        ;;
    --rollback)
        # 与升级互斥：升级流程内部调 _rollback 时已持锁，此处只覆盖 CLI 直接回滚
        exec 9>"$LOCK_FILE"
        if ! flock -n 9; then
            log_error "已有升级任务在执行，本次回滚退出"
            exit 1
        fi
        _rollback
        ;;
    --download)
        if [ -z "${2:-}" ]; then
            log_error "缺少下载 URL"
            echo "用法: sudo bash deploy/update.sh --download <URL>"
            exit 1
        fi
        apply_update "$2"
        ;;
    --local)
        if [ -z "${2:-}" ]; then
            log_error "缺少本地包路径"
            echo "用法: sudo bash deploy/update.sh --local <path> [--settle-headless]"
            exit 1
        fi
        _local_pkg="$2"; shift 2
        # 可选 --settle-headless：离线一键包要求无论首装/升级都去桌面（见 SETTLE_HEADLESS）
        while [ $# -gt 0 ]; do
            case "$1" in
                --settle-headless) SETTLE_HEADLESS=true; shift ;;
                *) break ;;
            esac
        done
        apply_update "file://$_local_pkg"
        ;;
    --status)
        cat "$STATUS_FILE" 2>/dev/null || echo '{"status":"unknown"}'
        ;;
    *)
        echo "robot-controller 升级工具"
        echo ""
        echo "用法:"
        echo "  sudo bash deploy/update.sh --check           # 检查更新"
        echo "  sudo bash deploy/update.sh --apply           # 应用更新"
        echo "  sudo bash deploy/update.sh --rollback        # 回滚到上一版本"
        echo "  sudo bash deploy/update.sh --download <URL>  # 从指定 URL 更新"
        echo "  sudo bash deploy/update.sh --local <path>    # 从本地路径更新"
        echo "  sudo bash deploy/update.sh --status           # 查看升级状态"
        echo ""
        echo "环境变量:"
        echo "  ROBOT_UPGRADE_API_URL    升级服务器地址 (必填)"
        echo "  ROBOT_DEVICE_ID          设备 ID (默认: car_001)"
        echo "  ROBOT_APP_NAME           应用名称 (默认: robot-controller)"
        echo "  ROBOT_OTA_PKG_SHA256     平台通道哈希绑定：包无 .sig 时按此 sha256 校验放行"
        echo "  ROBOT_UPDATE_NO_STATUS   置 1 只查询不写升级状态（不想覆盖当前升级进度时用）"
        echo ""
        check_update
        echo ""
        if grep -q "update_available=true" <<< "$(check_update 2>/dev/null)"; then
            echo -e "${YELLOW}▶ 有新版本可用！运行 sudo bash deploy/update.sh --apply 升级${NC}"
        fi
        ;;
esac
