#!/bin/bash
# ══════════════════════════════════════════════════════════════
# lkmqtt 一键启动 —— 机器人端 MQTT 收发统一节点
#
# 一个脚本完成：source ROS 环境 → 编译 interface_package + lkmqtt →
#              启动统一收发节点（订阅+发布+下发+Action+状态上报）
#
# 用法：
#   ./start.sh                # 编译(如需要)并启动统一节点
#   ./start.sh --no-build     # 跳过编译，直接启动
#   ./start.sh --build-only   # 只编译不启动
#   ./start.sh --stop         # 停止统一节点
#
# 环境变量（可选，均有默认值，见 src/protocol.py）：
#   DEVICE_NO  MQTT_HOST  MQTT_PORT  MQTT_USERNAME  MQTT_PASSWORD
# ══════════════════════════════════════════════════════════════

set -e

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
ROS_DISTRO="${ROS_DISTRO:-humble}"

# 工作区根：向上找到包含 src/ 的目录（colcon 工作区根）。
# lkmqtt 现在作为 robot_stack 工作区的一个包（robot_stack/src/lkmqtt），
# 因此 colcon build 需要在工作区根执行，而非包目录内。
WS_ROOT="$SCRIPT_DIR"
while [ "$WS_ROOT" != "/" ]; do
    if [ -d "$WS_ROOT/src" ]; then
        break
    fi
    WS_ROOT="$(dirname "$WS_ROOT")"
done

# ── 颜色 ──
GREEN='\033[0;32m'; YELLOW='\033[1;33m'; RED='\033[0;31m'; NC='\033[0m'
log()  { echo -e "${GREEN}[lkmqtt]${NC} $*"; }
warn() { echo -e "${YELLOW}[lkmqtt]${NC} $*"; }
err()  { echo -e "${RED}[lkmqtt]${NC} $*"; }

# ── 参数 ──
BUILD=true
BUILD_ONLY=false
STOP=false
for a in "$@"; do
    case "$a" in
        --no-build)   BUILD=false ;;
        --build-only) BUILD_ONLY=true ;;
        --stop)       STOP=true ;;
    esac
done

# ── 停止 ──
if [ "$STOP" = true ]; then
    log "停止 lkmqtt 统一节点 ..."
    pkill -f "mqtt_receiver_node" 2>/dev/null && log "已停止" || warn "没有运行中的节点"
    exit 0
fi

# ── 1. source ROS 环境 ──
if [ ! -f "/opt/ros/$ROS_DISTRO/setup.bash" ]; then
    err "未找到 ROS2 $ROS_DISTRO：/opt/ros/$ROS_DISTRO/setup.bash"
    exit 1
fi
source "/opt/ros/$ROS_DISTRO/setup.bash"
log "已加载 ROS2 $ROS_DISTRO 环境"

# 强制用系统 python3.10（ROS Humble rclpy 只适配 3.10）。
# 关键坑：source ROS 后 PATH 里的 python3 可能是 managed python 3.13，
#        导致 rosidl 生成 Action 消息时 numpy 报错、且缺 em/setuptools。
#        这里把 /usr/bin 前置，让 colcon 用系统 python3.10 编译。
export PATH=/usr/bin:$PATH
log "已强制使用系统 python3.10 ($(python3 --version 2>&1))"

# ── 2. 编译 interface_package + lkmqtt（都在本工作区 src/ 下，一起编译）──
if [ "$BUILD" = true ]; then
    log "编译 interface_package + lkmqtt 包 (colcon build，工作区根=$WS_ROOT) ..."
    cd "$WS_ROOT"
    if colcon build --packages-select interface_package lkmqtt --symlink-install; then
        log "编译完成"
    else
        err "编译失败，请检查错误输出"
        exit 1
    fi
fi

# source 本工作区的 install
if [ -f "$WS_ROOT/install/setup.bash" ]; then
    source "$WS_ROOT/install/setup.bash"
fi

if [ "$BUILD_ONLY" = true ]; then
    log "仅编译，不启动（--build-only）"
    exit 0
fi

# ── 4. 启动统一收发节点 ──
log "启动 lkmqtt 统一收发节点 (ros2 run) ..."
log "   device_no=${DEVICE_NO:-900770477761100}  broker=${MQTT_HOST:-36.137.168.187}:${MQTT_PORT:-1883}"
cd "$SCRIPT_DIR"
# 设备号通过 DEVICE_NO 环境变量传入（protocol.DEVICE_NO 已读取该变量）。
# 如需指定设备号：DEVICE_NO=900770477761100 ./start.sh
exec ros2 run lkmqtt mqtt_receiver_node
