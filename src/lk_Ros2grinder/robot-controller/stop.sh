#!/bin/bash

# ══════════════════════════════════════════════════════════════
# robot-controller 停止脚本（研磨机版）
# 停止 Web 后端 (main.py) + 底盘/执行端 ROS 节点 + 清理 DDS 共享内存
# 注意: 定位进程 lightning(run_loc_online) 刻意不停 —— 停服不丢定位/置信度
# ══════════════════════════════════════════════════════════════

PROJECT_ROOT="$(cd "$(dirname "$0")" && pwd)"

# 与 start.sh 同口径解析 dir_log：ROBOT_LOG_DIR > config.yaml 的 dir_log > 项目默认。
# 改前只认 ROBOT_LOG_DIR，而 start.sh 把 grinder_remote.pid 写在 config.yaml 的 dir_log 下
# → 两处指向不同文件，停服时删不到 pidfile，留下陈旧 pid。
CONFIG_FILE="$PROJECT_ROOT/config/config.yaml"
_cfg() { awk -F': ' "/^$1:/{print \$2}" "$CONFIG_FILE" 2>/dev/null | head -1 \
         | sed 's/[[:space:]]#.*$//' | tr -d '"\r' | sed 's/[[:space:]]*$//'; }
if [ -f "$CONFIG_FILE" ]; then
    [ -z "${ROBOT_LOG_DIR:-}" ] && LOG_DIR=$(_cfg dir_log)
fi
LOG_DIR="${ROBOT_LOG_DIR:-${LOG_DIR:-$PROJECT_ROOT/logs}}"
BOOT_LOG_DIR="$LOG_DIR/boot"
mkdir -p "$BOOT_LOG_DIR"
BOOT_LOG_FILE="$BOOT_LOG_DIR/stop_$(date '+%Y%m%d_%H%M%S').log"
echo "[$(date '+%Y-%m-%d %H:%M:%S')] [STOP] ===== 开始停止服务 =====" >> "$BOOT_LOG_FILE"

RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
NC='\033[0m'

log_info()  { echo -e "[${CYAN}INFO${NC}] $1"; }
log_ok()    { echo -e "[${GREEN}OK${NC}] $1"; }
log_warn()  { echo -e "[${YELLOW}WARNING${NC}] $1"; }
log_err()   { echo -e "[${RED}ERROR${NC}] $1"; }

STOPPED=0

# ── 优雅停止 main.py ──
# 注意: systemd 启动时是 "cd /opt/robot-controller && python3 main.py"（相对路径），
# 不能用 $PROJECT_ROOT/main.py 精确匹配，需用宽松正则 python3.*main\.py
MAIN_PIDS=$(pgrep -f "python3.*main\.py" 2>/dev/null)
if [ -n "$MAIN_PIDS" ]; then
    for pid in $MAIN_PIDS; do
        log_info "停止 Web 服务器 (PID=$pid)..."
        kill "$pid" 2>/dev/null
    done
    # 等 15 秒让进程优雅退出
    for i in $(seq 1 15); do
        STILL_ALIVE=$(pgrep -f "python3.*main\.py" 2>/dev/null)
        [ -z "$STILL_ALIVE" ] && break
        sleep 1
    done
    # 还没死就 force kill
    STILL_ALIVE=$(pgrep -f "python3.*main\.py" 2>/dev/null)
    if [ -n "$STILL_ALIVE" ]; then
        log_warn "未退出，尝试强制终止: $STILL_ALIVE"
        echo "$STILL_ALIVE" | xargs -r kill -9 2>/dev/null
        sleep 1
    fi
    # 再次确认是否真的停止（进程可能由 root 启动，普通用户 kill 会失败）
    STILL_ALIVE=$(pgrep -f "python3.*main\.py" 2>/dev/null)
    if [ -n "$STILL_ALIVE" ]; then
        log_err "进程仍在运行: $STILL_ALIVE"
        log_err "服务由 root(systemd) 启动，请使用: sudo bash stop.sh 或 systemctl stop robot-controller"
    else
        log_ok "Web 服务器已停止"
    fi
    STOPPED=1
else
    log_info "Web 服务器未运行"
fi

# 车机退出时由 ROS 会话管理器停止其启动的进程组。

if [ $STOPPED -eq 0 ]; then
    log_info "没有本项目的进程在运行"
    echo "[$(date '+%Y-%m-%d %H:%M:%S')] [STOP] 没有进程需要停止" >> "$BOOT_LOG_FILE"
else
    echo ""
    echo "┌────────────────────────────────────────────┐"
    echo "│  本项目服务已全部停止                       │"
    echo "└────────────────────────────────────────────┘"
    echo "[$(date '+%Y-%m-%d %H:%M:%S')] [STOP] ===== 服务已全部停止 =====" >> "$BOOT_LOG_FILE"
fi
