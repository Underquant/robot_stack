#!/bin/bash

# ══════════════════════════════════════════════════════════════
# robot-controller 启动脚本（研磨机版 RK3588S / ROS2 humble）
# 部署目录: /opt/robot-controller（systemd: robot-controller.service）
# 加载 ROS 2 环境并启动由车机管理的 robot_stack 会话。
# ══════════════════════════════════════════════════════════════

# ── 颜色定义 ──
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
PURPLE='\033[0;35m'
CYAN='\033[0;36m'
NC='\033[0m'

PROJECT_ROOT="$(cd "$(dirname "$0")" && pwd)"

# 优先 env var → config.yaml → 项目默认
CONFIG_FILE="$PROJECT_ROOT/config/config.yaml"
# 无条件定义：4e-0 也要用它读 lidar_type，config.yaml 缺失时不能变成 "command not found"
# 取平铺单值键。
# 行内注释必须单独去掉（按 YAML 规则只在「空白 + #」处截断，避免误伤含 # 的路径）：
# tr -d '"\r' 只清引号与 CR，`robot_type: "robot_grinder_2h" # 三头` 会被**整串**当成机型名，
# 拼出的 config/models/<机型>.yaml 不存在 → 4e-0b 点云主题派生被静默跳过（2026-09-25
# 上车实装时实测到，两台车机的 robot_type 行尾都带注释）。lidar_type 同理。
_cfg() { awk -F': ' "/^$1:/{print \$2}" "$CONFIG_FILE" 2>/dev/null | head -1 \
         | sed 's/[[:space:]]#.*$//' | tr -d '"\r' | sed 's/[[:space:]]*$//'; }
if [ -f "$CONFIG_FILE" ]; then
    [ -z "$ROBOT_DATA_DIR" ] && DATA_DIR=$(_cfg dir_data)
    [ -z "$ROBOT_LOG_DIR" ]  && LOG_DIR=$(_cfg dir_log)
    [ -z "$ROBOT_MAP_DIR" ]  && MAP_DIR=$(_cfg dir_map)
fi
DATA_DIR="${ROBOT_DATA_DIR:-${DATA_DIR:-$PROJECT_ROOT/data}}"
LOG_DIR="${ROBOT_LOG_DIR:-${LOG_DIR:-$PROJECT_ROOT/logs}}"
MAP_DIR="${ROBOT_MAP_DIR:-${MAP_DIR:-$PROJECT_ROOT/maps}}"

mkdir -p "$LOG_DIR" "$DATA_DIR" "$MAP_DIR"
# 普通用户可读写 data/logs/maps
chmod -R 777 "$DATA_DIR" "$LOG_DIR" "$MAP_DIR" 2>/dev/null || true

# ── 运行模式 ──
# --ensure-nodes: 节点自愈模式，由后端看门狗在常驻节点缺席时调用。
#   只跑第 2 段(ROS 环境) + 第 4d/4e 段(节点启动；已在跑的由 _ensure_user 跳过)。
#   必须跳过第 1/3/5 段，否则会自伤：
#     第 1a 段 pkill "python3.*main\.py" —— 调用方就是后端 main.py 自己
#     第 1b 段抢 8000 端口 —— 端口正被自己占着，会 exit 1
#     第 1c 段清 /dev/shm —— 抹掉全部在跑节点的 DDS 共享内存
#     第 3 段 pip 校验、第 5 段再起一个 main.py
ENSURE_NODES=false
[ "${1:-}" = "--ensure-nodes" ] && ENSURE_NODES=true

BOOT_LOG_DIR="$LOG_DIR/boot"
mkdir -p "$BOOT_LOG_DIR"
if [ "$ENSURE_NODES" = true ]; then
    # 自愈模式不改写启动历史：追加到独立日志，也不清理 start_*.log
    BOOT_LOG_FILE="$LOG_DIR/node_guard.log"
else
    # 只保留最近 10 次启动日志
    ls -t "$BOOT_LOG_DIR"/start_*.log 2>/dev/null | tail -n +11 | xargs -r rm -f 2>/dev/null || true
    BOOT_LOG_FILE="$BOOT_LOG_DIR/start_$(date '+%Y%m%d_%H%M%S').log"
fi
if [ "$ENSURE_NODES" = true ]; then
    echo "[$(date '+%Y-%m-%d %H:%M:%S')] [GUARD] ===== 常驻节点自愈检查 =====" >> "$BOOT_LOG_FILE"
else
    echo "[$(date '+%Y-%m-%d %H:%M:%S')] [START] ===== 开始启动服务 =====" >> "$BOOT_LOG_FILE"
fi

SCRIPT_START_TS=$(date +%s)
SECTION_START_TS=$SCRIPT_START_TS

ts() { date '+%H:%M:%S'; }

log_duration() {
    local now_ts elapsed
    now_ts=$(date +%s)
    elapsed=$((now_ts - SECTION_START_TS))
    echo "[$(date '+%Y-%m-%d %H:%M:%S')] [TIMING] $1 完成，耗时 ${elapsed}s" >> "$BOOT_LOG_FILE"
    SECTION_START_TS=$now_ts
}

log_info()    { echo -e "[${CYAN}INFO${NC}]    $1"; echo "[$(date '+%Y-%m-%d %H:%M:%S')] [INFO]    $1" >> "$BOOT_LOG_FILE"; }
log_success() { echo -e "[${GREEN}SUCCESS${NC}] $1"; echo "[$(date '+%Y-%m-%d %H:%M:%S')] [SUCCESS] $1" >> "$BOOT_LOG_FILE"; }
log_warning() { echo -e "[${YELLOW}WARNING${NC}] $1"; echo "[$(date '+%Y-%m-%d %H:%M:%S')] [WARNING] $1" >> "$BOOT_LOG_FILE"; }
log_error()   { echo -e "[${RED}ERROR${NC}]   $1"; echo "[$(date '+%Y-%m-%d %H:%M:%S')] [ERROR]   $1" >> "$BOOT_LOG_FILE"; }

log_step() {
    echo ""
    echo -e "${PURPLE}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}"
    echo -e "${BLUE}● $1${NC}"
    echo -e "${PURPLE}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}"
    echo "" >> "$BOOT_LOG_FILE"
    echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━" >> "$BOOT_LOG_FILE"
    echo "[$(date '+%Y-%m-%d %H:%M:%S')] ● $1" >> "$BOOT_LOG_FILE"
}

# 检测进程是否真正存活（排除僵尸/退出中的进程）。
# 2026-08-24: grinder_remote 曾崩溃后残留 defunct 进程，pgrep -f 仍匹配到它
# 导致 4d 误判"已在运行"而跳过自动启动，底盘订阅一直为 0。
_is_alive() {
    local _p _st
    for _p in $(pgrep -f "$1" 2>/dev/null); do
        _st=$(ps -o stat= -p "$_p" 2>/dev/null | tr -d ' ')
        [ -n "$_st" ] && [ "${_st:0:1}" != "Z" ] && return 0
    done
    return 1
}

echo ""
echo "╔══════════════════════════════════════════════════════╗"
echo "║          ROS2 研磨机控制器启动脚本                   ║"
echo "╚══════════════════════════════════════════════════════╝"
echo ""

# ──────────────────────────────────────────────
# 0. 节点启动互斥锁
#    防止「自愈」与「正常启动 / 另一次自愈」并发拉起同一个节点（会拉出双实例：
#    两个 livox 抢雷达连接、两个执行端同时发 /cmd_vel_auto，车机上已多次踩过）。
#      正常启动：最多等 60s（等正在跑的自愈结束，之后 _ensure_user 会跳过已拉起的节点）
#      自愈模式：不等待，拿不到就直接退出（已有流程在跑，无需重复）
#    ⚠ 正常启动必须在 exec main.py 之前释放（见第 5 段）：main.py 是前台阻塞的，
#      锁会被它占用整个生命周期，之后所有自愈都会被永久挡掉。
# ──────────────────────────────────────────────
if command -v flock >/dev/null 2>&1 && touch "$LOG_DIR/.node_guard.lock" 2>/dev/null; then
    exec 9>"$LOG_DIR/.node_guard.lock"
    if [ "$ENSURE_NODES" = true ]; then
        if ! flock -n 9; then
            log_info "已有启动/自愈流程在跑，本次自愈跳过"
            exit 0
        fi
    elif ! flock -w 60 9; then
        log_warning "等待节点启动锁超时（60s），继续启动流程"
    fi
else
    log_warning "flock 不可用，跳过节点启动互斥（自愈可能与启动并发）"
fi

# ──────────────────────────────────────────────
# 1. 清理旧进程和端口
# ──────────────────────────────────────────────
if [ "$ENSURE_NODES" = true ]; then
    # 自愈模式必须跳过本段：第 1a 会杀掉调用方 main.py 自己，第 1b 抢端口，第 1c 清 /dev/shm
    log_info "自愈模式：跳过第 1 段（清理旧进程/端口/共享内存）"
else
log_step "清理旧进程 & 端口"

# 1a. 清理本项目的 main.py 进程
# 注意: systemd 启动时是 "cd $PROJECT_ROOT && python3 main.py"（相对路径），
# 不能用 ${PROJECT_ROOT}/main.py 匹配，需用宽松正则 python3.*main\.py
MAIN_PIDS=$(pgrep -f "python3.*main\.py" 2>/dev/null || true)
if [ -n "$MAIN_PIDS" ]; then
    log_warning "发现旧的 main.py 进程: $MAIN_PIDS，关闭中..."
    echo "$MAIN_PIDS" | xargs -r kill 2>/dev/null || true
    sleep 3
    STILL_ALIVE=$(pgrep -f "python3.*main\.py" 2>/dev/null || true)
    if [ -n "$STILL_ALIVE" ]; then
        echo "$STILL_ALIVE" | xargs -r kill -9 2>/dev/null || true
        sleep 1
    fi
    log_success "旧 main.py 已关闭 ✓"
else
    log_success "无旧的 main.py 进程 ✓"
fi

# 1b. 清理端口（通过环境变量 ROBOT_SERVER_PORT 或默认 8000）
SERVER_PORT="${ROBOT_SERVER_PORT:-8000}"
for i in $(seq 1 5); do
    PORT_PID=$(fuser -n tcp "$SERVER_PORT" 2>/dev/null | grep -oE '[0-9]+' | head -1 || true)
    [ -z "$PORT_PID" ] && break
    log_warning "端口 $SERVER_PORT 被 PID=$PORT_PID 占用，释放中..."
    fuser -kn tcp "$SERVER_PORT" 2>/dev/null || true
    sleep 1
done
if fuser -n tcp "$SERVER_PORT" 2>/dev/null | grep -q .; then
    log_error "端口 $SERVER_PORT 无法释放，请手动处理"
    exit 1
fi
log_success "端口 $SERVER_PORT 已就绪 ✓"

# 1c. 清理 DDS 共享内存
rm -f /dev/shm/cyclone_* /dev/shm/fastrtps_* 2>/dev/null
log_duration "清理旧进程 & 端口"
fi  # ← 第 1 段：仅正常启动执行（自愈模式跳过）

# ──────────────────────────────────────────────
# 2. Source ROS 环境（研磨机: RK3588S + humble + fastrtps）
# ──────────────────────────────────────────────
log_step "加载 ROS2 环境"

# ── ROS2 工作区归位：~/sb/v2.0/ros_ws（数据面，与 data/maps/logs 混放）→ ~/ros_ws ──
# 为什么兜在这一层：OTA 通道执行的是**车机上已装的**那份旧 update.sh
# （deploy/ota/apply.sh:23 取 $INSTALL_DIR/deploy/update.sh），而搬迁逻辑 `_migrate_ros_ws_legacy`
# 只在新包脚本里 —— 从旧版一次性 OTA 升上来那一跳不会搬。但 OTA 装完必然
# `systemctl restart robot-controller`（单元 User=root / ExecStart=start.sh），本脚本就是
# 新代码在 OTA 后**第一次运行的落点**，故把归位兜在这里：任何版本 OTA 上来，
# 第一次起服务就搬好，不必等下一跳。一键安装包无此问题（它跑的是解包出来的新脚本）。
# 三处与 deploy/update.sh 的 _migrate_ros_ws_legacy 保持一致：
#   · 同分区 mv 是 rename，毫秒级；新旧同时存在时不动，留人工确认；
#   · build/ 必须删：CMake 把绝对源码路径（<旧路径>/build/<pkg>、<旧路径>/src/<pkg>）烙在
#     CMakeCache.txt 与 Makefile 里，整目录搬走后 colcon 第一步 cmake_check_build_system
#     就报 "CMakeCache.txt directory ... is different"（2026-10-14 实机实测）；
#   · install/ 保留：setup.bash 用相对前缀（COLCON_CURRENT_PREFIX），每轮 colcon 也会重铺。
# 本段只搬不重建 —— install/ 完好即可起节点，重建交给下一次升级的 colcon。
# 用 $HOME 不可靠：systemd 下 User=root，$HOME 是 /root，故显式列候选家目录。
_ros_ws_relocate() {
    local _home _old _new
    for _home in /home/linaro /home/ubuntu "${HOME:-}"; do
        [ -n "$_home" ] || continue
        _old="$_home/sb/v2.0/ros_ws"
        _new="$_home/ros_ws"
        [ -d "$_old" ] || continue
        if [ -d "$_new" ]; then
            log_warning "新旧 ROS2 工作区同时存在，保持原样待人工确认: $_old / $_new"
            continue
        fi
        log_info "ROS2 工作区迁出数据面: $_old → $_new"
        if mv "$_old" "$_new"; then
            rm -rf "$_new/build"
            log_success "ROS2 工作区已归位: $_new（build/ 已清，本次沿用 install/ 启动）"
        else
            log_warning "ROS2 工作区迁移失败，本轮继续沿用旧位置: $_old"
        fi
    done
}
_ros_ws_relocate

# ── 工作区探测（候选清单本脚本只写一份）──
# 为什么要有它: 同一份候选清单原在 4d/4e-0/4e-0b/4e-2/4e-5/4e-7/尾部补 source 各写一遍 for 循环,
# 顺序靠注释手工对齐; 某处改漏不会报错, 只表现为"那个节点找不到工作区起不来"。
# 跨 ROS 包边界无法再合一: ROS 节点自持一份等价清单(sbRosPackage/robot_actions/robot_actions/
# paths.py 的 WS_LIVOX_CANDIDATES / ROS_WS_CANDIDATES), app 侧唯一实现是 app/services/node_restart.py
# (find_ws_livox / find_ros_ws)。**三处改一处必须同步另外两处。**
# 用法: ws=$(_probe_ws ros_ws) —— 打印首个含 install/setup.bash 的候选(都没有则输出为空)
#       判空用 [ -n "$ws" ]; 返回码 0=找到 1=没找到(本脚本未 set -e, 命令替换处不关心)
_probe_ws() {
    local _kind="$1" _d _cands=()
    case $_kind in
        # hl_ws 多一个 /opt/hl_ws（next 版本可能把 hl 侧源码装到系统目录）
        hl_ws)    _cands=("$HOME/hl_ws" /home/linaro/hl_ws /opt/hl_ws /home/ubuntu/hl_ws) ;;
        ros_ws)   _cands=("$HOME/ros_ws" /home/linaro/ros_ws /home/ubuntu/ros_ws "$HOME/sb/v2.0/ros_ws" /home/linaro/sb/v2.0/ros_ws /home/ubuntu/sb/v2.0/ros_ws) ;;
        ws_livox) _cands=("$HOME/ws_livox" /home/linaro/ws_livox /home/ubuntu/ws_livox) ;;
        *)        log_error "_probe_ws: 未知工作区类型 '$_kind'"; return 1 ;;
    esac
    for _d in "${_cands[@]}"; do
        [ -n "$_d" ] && [ -f "$_d/install/setup.bash" ] && { echo "$_d"; return 0; }
    done
    return 1
}

ROS_DISTRO="${ROS_DISTRO:-humble}"
if [ -f "/opt/ros/$ROS_DISTRO/setup.bash" ]; then
    source "/opt/ros/$ROS_DISTRO/setup.bash"

    # ── RMW 实现（2026-08-21 实测：机器仅装 FastDDS，未装 CycloneDDS）──
    # ros2 doctor 显示 middleware=rmw_fastrtps_cpp；/opt/ros/humble/lib/ 下
    # 只有 librmw_fastrtps_cpp.so（无 librmw_cyclonedds_cpp.so）。
    # 固定用 rmw_fastrtps_cpp，避免探测逻辑每次启动打 WARNING；
    # 若日后要切 CycloneDDS：先 apt 安装 rmw 实现，再改回自动探测。
    export RMW_IMPLEMENTATION="rmw_fastrtps_cpp"
    log_success "ROS2 $ROS_DISTRO + $RMW_IMPLEMENTATION ✓"
else
    log_error "未找到 ROS2 $ROS_DISTRO 环境（/opt/ros/$ROS_DISTRO/setup.bash）"
    log_error "请安装 ROS2 或设置 ROS_DISTRO 环境变量"
    exit 1
fi

# ── ROS_DOMAIN_ID：同局域网多机隔离（各台不同才互不可见）──
# 取值优先级：/etc/robot-controller/env 的 ROS_DOMAIN_ID > 管理网段网卡 IP 尾数 > 0
# 为什么不能取「任意一张网卡的 IP」：车机同时有 wlan0 热点 192.168.90.1、雷达 eth1
# 192.168.3.x、4G usb0 10.x —— 取错一张网卡域号就变，同一台车的节点会互相看不见。
# 所以只认管理网段（默认 192.168.1.0/24，现场换网段用 ROBOT_ROS_MGMT_PREFIX 覆盖）。
# 跟 IP 走意味着 IP 变域号也变；要「IP 怎么变域号都不变」，就在 env 里把它写死。
ROS_MGMT_PREFIX="${ROBOT_ROS_MGMT_PREFIX:-192.168.1.}"

# 打印管理网段上网卡的 IPv4 尾数（1~232）；取不到或越界返回空
_ros_domain_from_ip() {
    local _ip="" _oct=""
    for _ip in $(ip -4 -o addr show scope global 2>/dev/null | awk '{print $4}' | cut -d/ -f1); do
        case "$_ip" in
            ${ROS_MGMT_PREFIX}*) break ;;
        esac
        _ip=""
    done
    [ -n "$_ip" ] || return 0
    _oct="${_ip##*.}"
    case "$_oct" in ''|*[!0-9]*) return 0 ;; esac
    [ "$_oct" -ge 1 ] 2>/dev/null && [ "$_oct" -le 232 ] || return 0
    echo "$_oct"
}

if [ -z "$ROS_DOMAIN_ID" ]; then
    _domain_derived=$(_ros_domain_from_ip)
    if [ -n "$_domain_derived" ]; then
        ROS_DOMAIN_ID="$_domain_derived"
        _domain_src="管理网段 IP 尾数"
    else
        ROS_DOMAIN_ID=0
        _domain_src="默认（未取到 ${ROS_MGMT_PREFIX}0/24 上的地址）"
        log_warning "未从 ${ROS_MGMT_PREFIX}0/24 推出 ROS_DOMAIN_ID，回退 0：同网段多台时必须在该车 /etc/robot-controller/env 显式配置"
    fi
else
    _domain_src="env"
fi
export ROS_DOMAIN_ID
log_success "ROS_DOMAIN_ID=$ROS_DOMAIN_ID（来源：$_domain_src）"
unset _domain_derived _domain_src

# ROS 日志目录
export ROS_LOG_DIR="${ROS_LOG_DIR:-$LOG_DIR/ros}"
mkdir -p "$ROS_LOG_DIR"
chmod 777 "$ROS_LOG_DIR" 2>/dev/null || true
log_duration "加载 ROS2 环境"

# ──────────────────────────────────────────────
# 3. 依赖安装（仅在 requirements.txt 变更时才装）
# ──────────────────────────────────────────────
if [ "$ENSURE_NODES" = true ]; then
    log_info "自愈模式：跳过第 3 段（依赖安装）"
else
log_step "检查依赖"
HASH_FILE="$PROJECT_ROOT/.requirements_hash"
CURRENT_HASH=$(md5sum "$PROJECT_ROOT/requirements.txt" 2>/dev/null | awk '{print $1}')
if [ ! -f "$HASH_FILE" ] || [ "$(cat "$HASH_FILE")" != "$CURRENT_HASH" ]; then
    log_info "依赖有变更，正在安装..."
    pip install -r "$PROJECT_ROOT/requirements.txt" -q 2>&1 | tail -1
    echo "$CURRENT_HASH" > "$HASH_FILE"
    log_success "依赖安装完成 ✓"
else
    log_success "依赖无变更，跳过安装 ✓"
fi
fi  # ← 第 3 段：仅正常启动执行（自愈模式跳过）

# robot_stack 会话由 FastAPI 生命周期管理，App 指令按需启动建图或定位。
if [ "$ENSURE_NODES" = true ]; then
    flock -u 9 2>/dev/null || true
    exit 0
fi

ROBOT_STACK_WS="${ROBOT_STACK_WS:-$(cd "$PROJECT_ROOT/../../.." && pwd)}"
if [ ! -f "$ROBOT_STACK_WS/install/local_setup.bash" ]; then
    log_error "未找到 robot_stack 安装空间，请配置 ROBOT_STACK_WS"
    exit 1
fi
source "$ROBOT_STACK_WS/install/local_setup.bash"
log_info "已加载 robot_stack 工作区环境 ($ROBOT_STACK_WS)"

# ──────────────────────────────────────────────
# 5. 启动 Web 控制器
# ──────────────────────────────────────────────
log_step "启动服务"

echo ""
echo "┌──────────────────────────────────────────────────────┐"
echo "│  Web 服务器: http://localhost:${SERVER_PORT}                   │"
echo "│  ROS2 节点:  robot_controller                       │"
echo "│  数据目录:   $DATA_DIR                              │"
echo "│  日志目录:   $LOG_DIR                               │"
echo "│  地图目录:   $MAP_DIR                               │"
echo "│  停止:       bash stop.sh                           │"
echo "└──────────────────────────────────────────────────────┘"
echo ""

# 禁止运行时写 .pyc：cython_build.py 的清理发生在编译阶段，而服务重启在其之后，
# 重启时解释器会重新生成 __pycache__（含受保护模块目录），等于白清。这里从源头掐掉。
export PYTHONDONTWRITEBYTECODE=1
# 释放节点启动锁（第 0 段）：main.py 前台阻塞，持锁会把后续所有自愈永久挡在门外
flock -u 9 2>/dev/null || true
exec 9>&-
log_info "启动控制器..."
cd "$PROJECT_ROOT"
export ROBOT_SERVER_PORT="$SERVER_PORT"
# 放开 core dump 的 soft limit：systemd 的 LimitCORE=infinity 只写了 hard limit，
# 实测本机 main.py 的 "Max core file size" soft 仍是 0（2026-10-24 三次段错误
# 都没留下 core，就是被这里挡掉的）。崩溃现场是定位本次 rclpy 回调段错误的唯一线索。
ulimit -c unlimited 2>/dev/null || log_warning "ulimit -c unlimited 失败，本次崩溃不会留下 core"
echo "[$(date '+%Y-%m-%d %H:%M:%S')] [START] ===== 启动控制器 =====" >> "$BOOT_LOG_FILE"
python3 main.py
EXIT_CODE=$?
if [ $EXIT_CODE -ne 0 ]; then
    echo "[$(date '+%Y-%m-%d %H:%M:%S')] [FATAL] 控制器异常退出 (exit=$EXIT_CODE)" >> "$BOOT_LOG_FILE"
else
    echo "[$(date '+%Y-%m-%d %H:%M:%S')] [START] 控制器正常退出" >> "$BOOT_LOG_FILE"
fi
# 必须把 main.py 的退出码透传给 systemd。脚本末尾若是一条 if/else，其退出码来自
# 分支里的 echo（恒为 0），systemd 就认为 Start 成功 —— Restart=on-failure 永不触发。
# 实测（2026-10-24 19:56 / 20:18 / 20:38 三次段错误）：main.py 崩了以后单元停在
# inactive(dead)，Result=success / ExecMainStatus=0，只能人工上车 systemctl start。
exit $EXIT_CODE
