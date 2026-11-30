#!/bin/bash
# ============================================================
# 车机前置条件体检 —— 一键安装包动手前先跑一遍（也可单独执行）
#
# 用法:
#   bash deploy/installer/preflight.sh            # 体检
#   bash deploy/installer/preflight.sh --strict   # 保留参数（引导头传它）；工作区一项现按告警处理
#
# 为什么单独成文件：install.sh / update.sh / 离线安装包 (.run) 都要先问同一句话 ——
# 「这台车满不满足我们自持部分的前提」。前提不满足时安装必然失败，且失败点往往在
# 很靠后的 colcon build，报错难懂。这里在动手前一次性列清楚，谁能补、怎么补。
#
# 检查的是**我们不自带、必须由镜像/现场预置**的东西：
#   ROS2 humble、编译链、运行目录空间、系统库（PCL / OpenCV / glog 等）。
# 系统库一项告警而非致命：安装程序会联网 apt 补齐（deploy/installer/install_sysdeps.sh）。
# 我们自带的（后端 .so / sbRosPackage / python wheel / config/models）不在本表内。
# 第三方工作区 hl_ws / ws_livox 也不再判致命：hl_ws 随 OTA 包内嵌（根级 ros-ws-payload.tar.gz），
#   ws_livox 不随包（依赖镜像/现场预置），缺失只是告警。
# ============================================================
set -uo pipefail

RED='\033[0;31m'; GREEN='\033[0;32m'; YELLOW='\033[1;33m'; CYAN='\033[0;36m'; NC='\033[0m'

_ok=0; _warn=0; _fail=0

_ok_()   { echo -e "[${GREEN}OK${NC}]   $1"; _ok=$((_ok + 1)); }
_warn_() { echo -e "[${YELLOW}WARN${NC}] $1"; _warn=$((_warn + 1)); }
_fail_() { echo -e "[${RED}FAIL${NC}] $1"; _fail=$((_fail + 1)); }

# 与 start.sh 4d 一致的第三方工作区探测顺序（systemd 下 $HOME 可能为空）
_probe_ws() {
    local _d
    for _d in "$HOME/$1" "/home/linaro/$1" "/opt/$1" "/home/ubuntu/$1"; do
        [ -n "$_d" ] && [ -f "$_d/install/setup.bash" ] && { echo "$_d"; return 0; }
    done
    return 1
}

echo ""
echo -e "${CYAN}━━━ 车机前置条件体检 ━━━${NC}"
echo ""

# ── 权限 / 平台 ──
if [ "$(id -u)" = "0" ]; then
    _ok_ "root 权限"
else
    _fail_ "非 root —— 安装要写 /opt 与 /etc/systemd/system，请用 sudo 运行"
fi

_arch=$(uname -m)
if [ "$_arch" = "aarch64" ]; then
    _ok_ "架构 aarch64"
else
    _warn_ "架构为 $_arch（非 aarch64）—— 包内 .so 是 aarch64，装上后服务起不来；仅开发机可忽略"
fi

if command -v systemctl >/dev/null 2>&1; then
    _ok_ "systemd (systemctl)"
else
    _fail_ "无 systemctl —— 无法注册 robot-controller 服务"
fi

# ── ROS2 ──
ROS_DISTRO="${ROS_DISTRO:-humble}"
if [ -f "/opt/ros/$ROS_DISTRO/setup.bash" ]; then
    _ok_ "ROS2 $ROS_DISTRO: /opt/ros/$ROS_DISTRO/setup.bash"
else
    _fail_ "未找到 ROS2 $ROS_DISTRO（/opt/ros/$ROS_DISTRO/setup.bash）—— 本包不自带 ROS2，需镜像预置"
fi

# ── 编译链（ROS2 侧 sbRosPackage 要在车机上 colcon build + Cython 保护）──
if command -v colcon >/dev/null 2>&1; then
    _ok_ "colcon"
else
    _fail_ "无 colcon —— 无法构建 sbRosPackage（ROS2 侧 Action Server / 执行端）"
fi

if command -v gcc >/dev/null 2>&1 || command -v cc >/dev/null 2>&1; then
    _ok_ "C 编译器 (gcc/cc)"
else
    _fail_ "无 gcc/cc —— 无法编译 lidar_tilt_correction 与 Cython 保护；补: sudo apt install build-essential"
fi

if command -v python3 >/dev/null 2>&1; then
    _ok_ "python3 ($(python3 -V 2>&1))"
else
    _fail_ "无 python3"
fi

if command -v pip >/dev/null 2>&1 || command -v pip3 >/dev/null 2>&1; then
    _ok_ "pip"
else
    _warn_ "无 pip —— 依赖装不上（本包离线 wheelhouse 也需要 pip 才能装）"
fi

# ── 第三方工作区（hl_ws / ws_livox）──
# 既有机器：由镜像/供应商预置，这里只做确认。
# 全裸板：两个工作区都由 OTA 包内嵌载荷（根级 ros-ws-payload.tar.gz）带上，
#         安装程序按整份覆盖/铺底落位。
#         两者都可能由安装程序补，故本处缺失**不判致命** —— 否则引导头会在装之前就把裸板挡在门外。
_hl=$(_probe_ws hl_ws || true)
if [ -n "$_hl" ]; then
    _ok_ "hl_ws: $_hl（底盘 grinder_remote / 定位 lightning / 建图）"
else
    _warn_ "未找到 hl_ws —— 若本次包内带工作区载荷（OTA 包根级 ros-ws-payload.tar.gz）将由安装程序落位"
fi

_livox=$(_probe_ws ws_livox || true)
if [ -n "$_livox" ]; then
    _ok_ "ws_livox: $_livox（雷达驱动 livox_ros_driver2 / fast_lio）"
else
    _warn_ "未找到 ws_livox —— 若本次包内带工作区载荷将由安装程序落位（裸板需含 ws_livox/ 的载荷）"
fi

# ── 系统库（工作区成品链的 PCL / OpenCV / glog 等）──
# 这些不属于我们分发范围、也不随包携带，由安装程序联网 apt 补（install_sysdeps.sh）。
# 故缺失只是告警 —— 装不上时安装程序会明确报错并回滚，不会装出「起不来的版本」。
_sysdeps="$(dirname "$0")/install_sysdeps.sh"
if [ -f "$_sysdeps" ]; then
    if _sysdeps_out=$(bash "$_sysdeps" --check 2>&1); then
        _ok_ "系统库齐备（PCL 1.12 / OpenCV 4.5d / glog / gflags / TBB / yaml-cpp 等）"
    else
        _warn_ "系统库不全 —— 安装程序会联网 apt 补齐（本机需能上外网）:"
        echo "$_sysdeps_out" | sed 's/^/         /'
    fi
else
    _warn_ "包内无 install_sysdeps.sh，无法检查系统库（需由镜像预置 PCL / OpenCV 等）"
fi

# ── 运行期资源 ──
_avail_mb=$(df -Pk / 2>/dev/null | awk 'NR==2{print int($4/1024)}')
if [ -n "${_avail_mb:-}" ] && [ "$_avail_mb" -lt 3000 ]; then
    _warn_ "根分区可用 ${_avail_mb} MB（< 3000 MB）—— colcon build 与 Cython 临时产物可能写满磁盘"
else
    _ok_ "根分区可用 ${_avail_mb:-?} MB"
fi

if [ -e /dev/ttyS3 ]; then
    _ok_ "底盘串口 /dev/ttyS3"
else
    _warn_ "无 /dev/ttyS3 —— 底盘（众辰遥控器 Modbus）不可用；不影响安装，装完需现场确认接线"
fi

# ── 汇总 ──
echo ""
echo -e "${CYAN}━━━ 结果: ${_ok} OK / ${_warn} WARN / ${_fail} FAIL ━━━${NC}"
echo ""
if [ "$_fail" -eq 0 ]; then
    echo -e "${GREEN}前置条件满足，可以安装。${NC}"
    exit 0
fi
echo -e "${RED}存在 ${_fail} 项致命缺失，安装会失败。请先补齐上面标 FAIL 的项。${NC}"
exit 1
