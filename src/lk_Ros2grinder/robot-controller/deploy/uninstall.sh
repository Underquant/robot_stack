#!/bin/bash
# ============================================================
# robot-controller 车机端全量卸载（只删「程序」，保留数据 / 地图 / 日志）
#
# 用途: 把已装过 robot-controller 的车机还原到「未安装」状态，用于验证
#       deploy/installer/bootstrap.sh 的一键安装（curl -fsSL <基址>/bootstrap.sh | sudo bash）。
#       删的是安装器铺下去的**程序**，含两套第三方成品工作区（hl_ws / ws_livox）——
#       自 2.1.54 起首次安装包自带这两份载荷（ros-ws-payload.tar.gz），它们确属程序面。
#       数据面（data/maps/logs）一律不动，重装后直接沿用。
#
# 用法（在车机上，root）:
#   sudo bash deploy/uninstall.sh --dry-run            # 只列出将删除 / 保留的内容，不落刀
#   sudo bash deploy/uninstall.sh                      # 交互确认后执行
#   sudo bash deploy/uninstall.sh -y                   # 免确认
#   sudo bash deploy/uninstall.sh --home /home/linaro  # 指定业务用户家目录（默认自动探测）
#
# ── 删除清单（程序面）──
#   systemd    : robot-controller.service（先 disable --now，再删单元 + drop-in）
#   安装目录   : /opt/robot-controller、/opt/robot-controller-backup、
#                /opt/robot-controller-ros-backup、/opt/robot-controller-hl-ws-backup、
#                /opt/robot-controller-livox-ws-backup
#   环境目录   : /etc/robot-controller（env）
#   ROS2 工作区: <home>/ros_ws（2026-10-14 前为 <home>/sb/v2.0/ros_ws，程序面，卸载删除）
#   第三方工作区: <home>/hl_ws、<home>/ws_livox（lightning/human_tracker、livox_ros_driver2
#                + fast_lio 的成品；首次安装包自带载荷，故属程序面）
#   系统库     : /usr/local/include/pangolin、/usr/local/include/livox_lidar_*.h、
#                /usr/local/lib/libpango_*、/usr/local/lib/liblivox_lidar_sdk_*
#                （载荷 usr-local/ 铺的 Pangolin 与 Livox-SDK2，故属程序面）
#   预编缓存   : <home>/.so-build、<home>/.so-build-ros
#   内核缓冲   : /etc/sysctl.d/99-ros-dds.conf（安装器每次会重铺，删掉恢复内核默认）
#   日志轮转   : /etc/logrotate.d/robot-controller（安装器每次会重铺，删掉即停止日志轮转）
#   临时文件   : /tmp/robot-controller-*（升级锁 / ROS 构建与验证日志）、/dev/shm 下 DDS 共享内存
#
# ── 保留清单（数据面 / 系统共享状态）──
#   <home>/sb/v2.0/{data,maps,logs}  —— 含 .device_no 设备编号（保住才不会重算出新编号）
#   pip 依赖 / apt 系统库、/dev/ttyS3 —— 装的是系统级共享依赖，没有归属清单，不随卸载回滚
#   网络 / 热点配置（net_ap.sh 建的 sb-ap 连接 + 4 个 systemd 单元）—— 刻意不动：
#                删了车立刻失联，且不属于「安装包铺下的程序」；要关热点单独跑
#                sudo bash deploy/net_ap.sh --off
#
# 注意: 卸载是**破坏性且不可逆**的 —— /opt/robot-controller 下的 config/config.yaml
#       （含现场 robot_type / lidar_ip / 设备编号等）会一并删除，重装走「首次安装」分支，
#       包内 config.yaml 会成为新的现场配置。要留档请先备份该文件。
#       hl_ws / ws_livox 也一并删除：重装时由包内 ros-ws-payload.tar.gz 重新铺底，
#       所以只有「带 ws 载荷的安装包」才能装回完整功能 —— 用 --no-ws-payload 打的包
#       在裸机上会再次卡在 colcon build（缺 livox_ros_driver2）。
# ============================================================
set -uo pipefail

INSTALL_DIR="/opt/robot-controller"
BACKUP_DIR="/opt/robot-controller-backup"
ROS_BACKUP_DIR="/opt/robot-controller-ros-backup"
# 升级时 hl_ws/install / ws_livox/install 的临时备份（update.sh 的 HL_WS_BACKUP_DIR /
# LIVOX_WS_BACKUP_DIR），失败回滚用，成功也不清 —— 所以卸载必须一并收走，
# 否则 /opt 下永远留一份第三方工作区。
HL_WS_BACKUP_DIR="/opt/robot-controller-hl-ws-backup"
LIVOX_WS_BACKUP_DIR="/opt/robot-controller-livox-ws-backup"
ENV_DIR="/etc/robot-controller"
SERVICE_NAME="robot-controller.service"
SERVICE_UNIT="/etc/systemd/system/$SERVICE_NAME"
SERVICE_DROPIN="/etc/systemd/system/$SERVICE_NAME.d"
SYSCTL_DDS="/etc/sysctl.d/99-ros-dds.conf"
LOGROTATE_RC="/etc/logrotate.d/robot-controller"

RED='\033[0;31m'; GREEN='\033[0;32m'; YELLOW='\033[1;33m'; CYAN='\033[0;36m'; NC='\033[0m'
log_info()    { echo -e "[${CYAN}INFO${NC}]    $1"; }
log_success() { echo -e "[${GREEN}SUCCESS${NC}] $1"; }
log_warning() { echo -e "[${YELLOW}WARNING${NC}] $1"; }
log_error()   { echo -e "[${RED}ERROR${NC}]   $1" >&2; }
log_step() {
    echo ""
    echo -e "${CYAN}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}"
    echo -e "${CYAN}● $1${NC}"
    echo -e "${CYAN}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}"
}

HOME_DIR=""
DRY_RUN=0
ASSUME_YES=0

while [ $# -gt 0 ]; do
    case "$1" in
        --home)     HOME_DIR="${2:-}"; shift 2 ;;
        --home=*)   HOME_DIR="${1#*=}"; shift ;;
        --dry-run)  DRY_RUN=1; shift ;;
        -y|--yes)   ASSUME_YES=1; shift ;;
        -h|--help)  sed -n '2,40p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *) log_error "未知参数: $1（可用: --home <目录> / --dry-run / -y / --help）"; exit 1 ;;
    esac
done

# ── root：卸载要动 /opt、/etc/systemd/system ──
if [ "$(id -u)" != "0" ]; then
    log_error "请以 root 身份运行: sudo bash $0"
    exit 1
fi

# ── 业务用户家目录：优先 --home，其次按「哪个家目录下真装着 ros_ws」探测 ──
# 不能直接用 $HOME：sudo 下 $HOME 常是 /root，会把删除目标指错。
if [ -z "$HOME_DIR" ]; then
    for _d in /home/linaro /home/ubuntu "${HOME:-}"; do
        [ -n "$_d" ] && { [ -d "$_d/sb/v2.0" ] || [ -d "$_d/ros_ws" ]; } && { HOME_DIR="$_d"; break; }
    done
fi
[ -n "$HOME_DIR" ] || HOME_DIR="/home/linaro"

DATA_BASE="$HOME_DIR/sb/v2.0"

# ── 安全护栏：删除目标必须非空且不是根，路径形态必须符合预期 ──
# 一个拼错的变量（空串 / "/"）经 rm -rf 就是删根，这里一次性挡住。
if [ -z "$HOME_DIR" ] || [ "$HOME_DIR" = "/" ]; then
    log_error "家目录非法（'$HOME_DIR'），拒绝执行"
    exit 1
fi

# 待删目标（程序面）
REMOVE_PATHS=(
    "$SERVICE_UNIT"
    "$SERVICE_DROPIN"
    "$INSTALL_DIR"
    "$BACKUP_DIR"
    "$ROS_BACKUP_DIR"
    "$HL_WS_BACKUP_DIR"
    "$LIVOX_WS_BACKUP_DIR"
    "$ENV_DIR"
    "$HOME_DIR/ros_ws"
    "$DATA_BASE/ros_ws"
    "$HOME_DIR/hl_ws"
    "$HOME_DIR/ws_livox"
    "$HOME_DIR/.so-build"
    "$HOME_DIR/.so-build-ros"
    "$SYSCTL_DDS"
    "$LOGROTATE_RC"
)

# 保留目标（数据面）——只用于回显
KEEP_PATHS=(
    "$DATA_BASE/data"
    "$DATA_BASE/maps"
    "$DATA_BASE/logs"
)

# 载荷 usr-local/ 铺到 /usr/local 的第三方库（Pangolin / Livox-SDK2）——逐项点名删除，
# 不用 rm -rf /usr/local：那里还混着系统包与现场自己装的东西。
SYS_LOCAL_PATHS=(
    /usr/local/include/pangolin
    /usr/local/include/livox_lidar_api.h
    /usr/local/include/livox_lidar_cfg.h
    /usr/local/include/livox_lidar_def.h
    /usr/local/lib/liblivox_lidar_sdk_shared.so
    /usr/local/lib/liblivox_lidar_sdk_static.a
)
# libpango_* 是 14 个库的「真名 + .so/.so.0 软链」三连，逐个点名太脆，用通配收
SYS_LOCAL_GLOB="/usr/local/lib/libpango_*"

echo ""
echo "╔══════════════════════════════════════════════════════╗"
echo "║   robot-controller 车机端全量卸载（只删程序）        ║"
echo "╚══════════════════════════════════════════════════════╝"

log_step "0/6 目标清单"
log_info "业务用户家目录: $HOME_DIR"
for _p in "${REMOVE_PATHS[@]}"; do
    if [ -e "$_p" ] || [ -L "$_p" ]; then
        echo -e "  ${RED}将删除${NC}  $_p"
    else
        echo -e "  ${YELLOW}不存在${NC}  $_p（跳过）"
    fi
done
for _p in "${SYS_LOCAL_PATHS[@]}" $SYS_LOCAL_GLOB; do
    if [ -e "$_p" ] || [ -L "$_p" ]; then
        echo -e "  ${RED}将删除${NC}  $_p"
    else
        echo -e "  ${YELLOW}不存在${NC}  $_p（跳过）"
    fi
done
for _p in "${KEEP_PATHS[@]}"; do
    if [ -e "$_p" ] || [ -L "$_p" ]; then
        echo -e "  ${GREEN}保留  ${NC}  $_p"
    fi
done
echo -e "  ${GREEN}保留  ${NC}  网络 / 热点配置（sb-ap 连接 + 4 个 systemd 单元）"

if [ "$DRY_RUN" = "1" ]; then
    echo ""
    log_info "dry-run：以上为将执行的全部改动，本次未落刀。"
    exit 0
fi

log_step "确认"
if [ "$ASSUME_YES" != "1" ]; then
    echo -e "${YELLOW}即将删除上述程序文件（含 /opt/robot-controller/config/config.yaml、"
    echo -e "hl_ws / ws_livox 两套第三方工作区、/usr/local 下 Pangolin 与 Livox-SDK2，"
    echo -e "均不可恢复）${NC}"
    printf "确认继续？输入 yes 执行，其它任意键取消: "
    read -r _ans < /dev/tty || _ans=""
    if [ "$_ans" != "yes" ]; then
        log_warning "已取消，未改动任何文件"
        exit 0
    fi
fi

# ── 1. 停止并注销 systemd 服务（disable 必须在前，否则 Restart= 会把它拉回来）──
log_step "1/6 停止并注销服务"
if systemctl list-unit-files "$SERVICE_NAME" >/dev/null 2>&1 || [ -f "$SERVICE_UNIT" ]; then
    systemctl disable --now "$SERVICE_NAME" 2>/dev/null \
        && log_success "服务已停止并禁止自启: $SERVICE_NAME" \
        || log_warning "systemctl disable --now 未成功（服务可能本就没在跑），继续删除"
else
    log_info "未注册 $SERVICE_NAME，跳过"
fi

# ── 2. 停止残留进程 ──
# start.sh 经 SSH/nohup 拉起的节点可能落在 user.slice（不在服务 cgroup 内），
# 光 systemctl stop 带不走。这里复用仓库自带的 stop.sh（它就是干这个的，模式清单
# 只有一份，不在这里手抄），再补它**刻意保留**的定位进程（在 cgroup 之外）。
log_step "2/6 停止残留进程"
if [ -f "$INSTALL_DIR/stop.sh" ]; then
    bash "$INSTALL_DIR/stop.sh" || log_warning "stop.sh 返回非 0，继续"
else
    log_info "无 $INSTALL_DIR/stop.sh（可能已删），直接按模式清理"
fi
pgrep -f "python3.*main\.py" >/dev/null 2>&1 && pkill -9 -f "python3.*main\.py" 2>/dev/null || true
# run_loc_online 被 stop.sh 刻意保留（不随停服丢定位）；全量卸载要连它一起清
pgrep -f "run_loc_online" >/dev/null 2>&1 && pkill -9 -f "run_loc_online" 2>/dev/null || true
sleep 1
rm -f /dev/shm/cyclone_* /dev/shm/fastrtps_* 2>/dev/null || true
log_success "残留进程与 DDS 共享内存已清理"

# ── 3. 删除 systemd 单元（含 disable 可能留下的 wants 软链与 drop-in）──
log_step "3/6 删除 systemd 单元"
rm -rf -- "$SERVICE_DROPIN"
rm -f "$SERVICE_UNIT"
rm -f "/etc/systemd/system/multi-user.target.wants/$SERVICE_NAME"
systemctl daemon-reload 2>/dev/null || true
systemctl reset-failed "$SERVICE_NAME" 2>/dev/null || true
log_success "systemd 单元已删除"

# ── 4. 删除程序目录 ──
# 网络 / 热点配置（net_ap.sh 建的 sb-ap 连接与 4 个 systemd 单元）刻意不动：
# 删了车立刻失联，且不属于「安装包铺下的程序文件」；要关热点单独跑 net_ap.sh --off。
log_step "4/6 删除程序目录"
for _p in "$INSTALL_DIR" "$BACKUP_DIR" "$ROS_BACKUP_DIR" "$HL_WS_BACKUP_DIR" \
          "$LIVOX_WS_BACKUP_DIR" "$ENV_DIR" \
          "$HOME_DIR/ros_ws" "$DATA_BASE/ros_ws" \
          "$HOME_DIR/hl_ws" "$HOME_DIR/ws_livox" \
          "$HOME_DIR/.so-build" "$HOME_DIR/.so-build-ros"; do
    if [ -e "$_p" ] || [ -L "$_p" ]; then
        rm -rf -- "$_p" && log_info "已删除 $_p" || log_error "删除失败: $_p"
    fi
done
# 载荷 usr-local/ 的落点：Pangolin / Livox-SDK2。删完必须 ldconfig，
# 否则 /etc/ld.so.cache 里留着已消失的库路径，个别程序启动会报 cannot open shared object。
for _p in "${SYS_LOCAL_PATHS[@]}" $SYS_LOCAL_GLOB; do
    if [ -e "$_p" ] || [ -L "$_p" ]; then
        rm -rf -- "$_p" && log_info "已删除 $_p" || log_error "删除失败: $_p"
    fi
done
ldconfig 2>/dev/null || true
log_success "程序目录与 /usr/local 第三方库已删除"

# ── 6. 内核缓冲 / 日志轮转 / 临时文件 ──
log_step "5/6 内核缓冲与临时文件"
rm -f "$SYSCTL_DDS"
sysctl --system >/dev/null 2>&1 || true
rm -f "$LOGROTATE_RC"
rm -f /etc/logrotate.d/human_tracker
rm -f /tmp/robot-controller-*.log /tmp/robot-controller-update.lock 2>/dev/null || true
log_success "已移除 $SYSCTL_DDS（DDS 内核缓冲恢复默认）"
log_success "已移除 $LOGROTATE_RC（日志停止轮转）"

# ── 6. 校验 ──
log_step "6/6 校验卸载结果"
_leak=0
for _p in "$INSTALL_DIR" "$BACKUP_DIR" "$ROS_BACKUP_DIR" "$HL_WS_BACKUP_DIR" \
          "$LIVOX_WS_BACKUP_DIR" "$ENV_DIR" \
          "$HOME_DIR/ros_ws" "$DATA_BASE/ros_ws" \
          "$HOME_DIR/hl_ws" "$HOME_DIR/ws_livox" \
          "$SERVICE_UNIT" "$HOME_DIR/.so-build" "$HOME_DIR/.so-build-ros" \
          "${SYS_LOCAL_PATHS[@]}" $SYS_LOCAL_GLOB; do
    if [ -e "$_p" ] || [ -L "$_p" ]; then
        log_error "仍存在: $_p"; _leak=1
    fi
done
if systemctl is-enabled "$SERVICE_NAME" >/dev/null 2>&1; then
    log_error "服务仍处于 enabled 状态"; _leak=1
fi

echo ""
if [ "$_leak" = "0" ]; then
    log_success "卸载完成：车机已还原为「未安装」状态，可直接跑一键安装验证"
else
    log_warning "上述残留项请手动确认（不影响重装：一键安装会按首次安装覆盖）"
fi

log_info "已保留的数据面（重装后仍可用）:"
for _p in "$DATA_BASE/data" "$DATA_BASE/maps" "$DATA_BASE/logs"; do
    [ -e "$_p" ] && echo "        $_p"
done
echo ""
log_info "未回滚:"
echo "        pip 依赖 / apt 系统库 —— install_deps.sh 只在缺失时才装，无从区分「我们装的」"
echo "                                    与镜像自带的，硬卸会打断系统 Python"
echo "        网络与热点配置（sb-ap 连接 + 4 个 systemd 单元）—— 刻意保留，删了车立刻失联"
echo "        headless 化（桌面已卸、默认 target 为 multi-user）—— 卸载不恢复桌面"
echo ""
log_info "下一步（一键安装）:"
echo "        curl -fsSL <基址>/bootstrap.sh | sudo bash"
