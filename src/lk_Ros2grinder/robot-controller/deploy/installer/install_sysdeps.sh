#!/bin/bash
# ============================================================
# 系统库补全 —— hl_ws / ws_livox 成品 + PCL/OpenCV 等**系统级**依赖（apt，联网）
#
# 用法:
#   bash deploy/installer/install_sysdeps.sh          # 补齐缺的（幂等；一个不缺则不联网）
#   bash deploy/installer/install_sysdeps.sh --check  # 只列缺哪些，不安装（preflight 用）
#
# ── 为什么需要本脚本 ──
# 「完整首次安装包」只带**工作区成品**（hl_ws / ws_livox / usr-local），成品二进制还链着
# 一批不属于我们分发范围的**系统库**（实测自载荷内 ELF 的 DT_NEEDED）：
#   libpcl_*.so.1.12        fast_lio / lightning / libdetector_lib
#   libopencv_*.so.4.5d     lightning / pango_image
#   libglog.so.0 / libgflags.so.2.2、libtbb.so.12、libyaml-cpp.so.0.7
#   liblz4 / libzstd / libjpeg / libtiff / libopenexr / libdc1394 / libpng …
# 裸板上没有这些，会在 colcon build 或节点启动阶段才报
#   「error while loading shared libraries」—— 装到最后一步才炸，报错难懂。
#
# ── 分级处理 ──
#   系统库（SYS_PKGS）装不上 → **失败**（返回 1），调用方按失败回滚。
#   ROS 侧包（ROS_PKGS）装不上 → **仅告警**：可能本机 apt 源里没有（如离线的 ROS 镜像），
#       到底有没有影响交给末尾的 ldd 复核判定，不在这里替它下结论。
#
# ── 末尾 ldd 复核（证据说话）──
#   装完对工作区成品挨个 ldd，把 `not found` 全列出来：
#     命中 CRITICAL_LIBS（我们确认必需的那些）→ 返回 1（避免装出「服务起不来」的版本）
#     其余（如 Pangolin 的 libtinyobj.so.0，jammy 无提供者）→ 只告警并指名是哪个文件要它
#
# ── 幂等 ──
#   逐个 dpkg 查状态，只装缺的；一个都不缺 → 不 `apt-get update`、不碰网络。
#
# 清单依据：docs/第三方依赖清单.md §4.2（由 .run 载荷内 ELF 实测得出，勿凭感觉改）
# ============================================================
set -uo pipefail

RED='\033[0;31m'; GREEN='\033[0;32m'; YELLOW='\033[1;33m'; CYAN='\033[0;36m'; NC='\033[0m'
log_info()    { echo -e "[${CYAN}INFO${NC}]    $1"; }
log_success() { echo -e "[${GREEN}SUCCESS${NC}] $1"; }
log_warning() { echo -e "[${YELLOW}WARNING${NC}] $1"; }
log_error()   { echo -e "[${RED}ERROR${NC}]   $1"; }

MODE="install"
for _a in "$@"; do
    case "$_a" in
        --check) MODE="check" ;;
        -h|--help) sed -n '2,20p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *) log_warning "未知参数: $_a（可用: --check）" ;;
    esac
done

# ── 系统库（Ubuntu 22.04 jammy；装不上=失败）──
# 注释里写的是「本包提供哪些成品链的 .so」，便于日后核对。
SYS_PKGS=(
    python3-pip             # pip3 —— 装 Python 依赖链的系统级前置（install_deps.sh 靠它装 wheel）
    python3-serial          # grinder_remote 节点 import serial（pyserial）直驱 /dev/ttyS3；
                            # 缺它 = 底盘串口 / 上装通讯进程启动即崩（ModuleNotFoundError: No module named 'serial'），
                            # 底盘电机通讯中断、/odom_base 无数据。2026-10-14 在 192.168.90.1 实测
    libpcl-dev              # libpcl_common/io/filters/search/segmentation/features.so.1.12
    python3-opencv          # libopencv_core/imgproc/imgcodecs/highgui.so.4.5d + Python cv2
    libzbar0                # ZBar 条码/二维码底层库
    python3-pyzbar          # Python ZBar 绑定
    libgoogle-glog-dev      # libglog.so.0
    libgflags-dev           # libgflags.so.2.2
    libtbb-dev              # libtbb.so.12
    libyaml-cpp-dev         # libyaml-cpp.so.0.7
    liblz4-1                # liblz4.so.1
    libzstd1                # libzstd.so.1
    libpng16-16             # libpng16.so.16
    libjpeg-turbo8          # libjpeg.so.8（OpenCV imgcodecs）
    libtiff5                # libtiff.so.5
    libopenexr25            # libIlmImf-2_5.so.25（Pangolin image）
    libdc1394-25            # libdc1394.so.25（Pangolin video）
    libopenni0              # libOpenNI.so.0（Pangolin video）
    libopenni2-0            # libOpenNI2.so.0（Pangolin video）
    libepoxy0               # libepoxy.so.0（Pangolin OpenGL）
    libegl1                 # libEGL.so.1（Pangolin windowing）
    libopengl0              # libOpenGL.so.0（lightning）
    libx11-6                # libX11.so.6（Pangolin windowing）
    libwayland-client0      # libwayland-client.so.0
    libwayland-cursor0      # libwayland-cursor.so.0
    libwayland-egl1         # libwayland-egl.so.1
    libxkbcommon0           # libxkbcommon.so.0
)

# ── ROS 侧依赖包（成品二进制直接链的 ros-humble-*；装不上只告警）──
ROS_PKGS=(
    ros-humble-rosbag2-cpp              # librosbag2_cpp.so（lightning）
    ros-humble-rosbag2-storage          # librosbag2_storage.so（lightning）
    ros-humble-class-loader             # libclass_loader.so（livox_ros_driver2_node）
    ros-humble-console-bridge-vendor    # libconsole_bridge.so.1.0（livox_ros_driver2_node）
    ros-humble-tracetools               # libtracetools.so（7 个成品）
    ros-humble-tf2-ros                  # libtf2_ros.so（lightning / fast_lio）
    ros-humble-tf2-msgs                 # libtf2_msgs__rosidl_typesupport_cpp.so
    ros-humble-nav-msgs                 # libnav_msgs__rosidl_typesupport_cpp.so
    ros-humble-std-srvs                 # libstd_srvs__rosidl_typesupport_cpp.so
    ros-humble-visualization-msgs       # libvisualization_msgs__rosidl_typesupport_cpp.so
    ros-humble-statistics-msgs          # libstatistics_msgs__rosidl_typesupport_cpp.so
    ros-humble-libstatistics-collector  # liblibstatistics_collector.so
    ros-humble-fastcdr                  # libfastcdr.so.1（fastrtps 序列化）
    ros-humble-pangolin                 # libpango_*.so（lightning 建图/定位；USTC ROS 源 0.9.1）
)

# ── ldd 复核里「缺了就是真故障」的库（其余缺失只告警）──
CRITICAL_LIBS=(
    libpcl_common.so.1.12 libpcl_io.so.1.12 libpcl_filters.so.1.12 libpcl_search.so.1.12
    libpcl_segmentation.so.1.12 libpcl_features.so.1.12
    libopencv_core.so.4.5d libopencv_imgproc.so.4.5d libopencv_imgcodecs.so.4.5d libopencv_highgui.so.4.5d
    libglog.so.0 libgflags.so.2.2 libtbb.so.12 libyaml-cpp.so.0.7
    librosbag2_cpp.so librosbag2_storage.so libclass_loader.so libconsole_bridge.so.1.0
    libtracetools.so libtf2_ros.so liblibstatistics_collector.so libfastcdr.so.1
    libnav_msgs__rosidl_typesupport_cpp.so libtf2_msgs__rosidl_typesupport_cpp.so
    libstd_srvs__rosidl_typesupport_cpp.so libvisualization_msgs__rosidl_typesupport_cpp.so
)

# ── 工具 ──
_is_installed() {   # $1=包名
    [ "$(dpkg-query -W -f='${Status}' "$1" 2>/dev/null)" = "install ok installed" ]
}

# 与 start.sh 4d / preflight.sh 一致的第三方工作区探测顺序（systemd 下 $HOME 可能为空）
_probe_ws() {
    local _d
    for _d in "$HOME/$1" "/home/linaro/$1" "/opt/$1" "/home/ubuntu/$1"; do
        [ -n "$_d" ] && [ -f "$_d/install/setup.bash" ] && { echo "$_d"; return 0; }
    done
    return 1
}

_missing_of() {   # 只打印未安装的包名
    local _p
    for _p in "$@"; do
        _is_installed "$_p" || echo "$_p"
    done
}

# ── 1. 先算缺什么（--check 到此为止）──
_miss_sys=$(_missing_of "${SYS_PKGS[@]}")
_miss_ros=$(_missing_of "${ROS_PKGS[@]}")

if [ "$MODE" = "check" ]; then
    if [ -z "$_miss_sys" ] && [ -z "$_miss_ros" ]; then
        log_success "系统库齐备（PCL / OpenCV / glog / gflags / TBB / yaml-cpp 等）"
        exit 0
    fi
    [ -n "$_miss_sys" ] && log_warning "缺系统库: $(echo $_miss_sys)"
    [ -n "$_miss_ros" ] && log_warning "缺 ROS 侧包: $(echo $_miss_ros)"
    exit 1
fi

if [ -z "$_miss_sys" ] && [ -z "$_miss_ros" ]; then
    log_success "系统库齐备，无需联网安装"
else
    if ! command -v apt-get >/dev/null 2>&1; then
        log_error "无 apt-get —— 无法补系统库；本机需由镜像预置 PCL / OpenCV / glog 等"
        exit 1
    fi

    log_info "需要安装: $(echo $_miss_sys $_miss_ros)"
    # apt-cache 要读包索引；索引过旧/缺失时先更新（失败不致命，后面按 dpkg 复核）
    if ! apt-get update -qq 2>&1 | tail -n 3; then
        log_warning "apt-get update 失败（无网？）—— 继续尝试安装，失败由复核判定"
    fi

    # 源里查不到的包名直接跳过：不让一个写错的包名把整批 apt 拖失败
    # （典型的：libtinyobj.so.0 在 jammy 无提供者，属已知无解项）
    _ok_sys=(); _unknown=()
    for _p in $_miss_sys; do
        if apt-cache show "$_p" >/dev/null 2>&1; then _ok_sys+=("$_p"); else _unknown+=("$_p"); fi
    done
    if [ "${#_unknown[@]}" -gt 0 ]; then
        log_warning "apt 源里没有这些包名，已跳过: ${_unknown[*]}"
    fi

    if [ "${#_ok_sys[@]}" -gt 0 ]; then
        log_info "安装系统库: ${_ok_sys[*]}"
        DEBIAN_FRONTEND=noninteractive apt-get install -y -qq --no-install-recommends "${_ok_sys[@]}" 2>&1 | tail -n 5
        _still=$(_missing_of "${_ok_sys[@]}")
        if [ -n "$_still" ]; then
            log_error "系统库安装失败，仍缺: $(echo $_still)"
            log_error "  请确认本机能上外网（apt 源可达），或由镜像预置上述库后重试"
            exit 1
        fi
        log_success "系统库安装完成"
    fi

    # ROS 侧包：装不上只告警 —— 可能源里就没有，由末尾 ldd 复核给结论
    if [ -n "$_miss_ros" ]; then
        _ok_ros=()
        for _p in $_miss_ros; do
            if apt-cache show "$_p" >/dev/null 2>&1; then _ok_ros+=("$_p"); else _unknown+=("$_p"); fi
        done
        if [ "${#_ok_ros[@]}" -gt 0 ]; then
            log_info "安装 ROS 侧包: ${_ok_ros[*]}"
            DEBIAN_FRONTEND=noninteractive apt-get install -y -qq --no-install-recommends "${_ok_ros[@]}" 2>&1 | tail -n 5 \
                || log_warning "ROS 侧包安装未全部成功，交由末尾 ldd 复核判定"
            _still_ros=$(_missing_of "${_ok_ros[@]}")
            [ -n "$_still_ros" ] && log_warning "ROS 侧包仍缺: $(echo $_still_ros)"
        fi
    fi
fi

# ── 2. ldd 复核：对工作区成品逐个 ldd，列出 not found ──
#   只在工作区已落位时做（OTA 包不带工作区载荷，本机原有工作区同样会被查到）。
_scan_dirs=""
for _ws in hl_ws ws_livox; do
    _d=$(_probe_ws "$_ws" || true)
    [ -n "$_d" ] && _scan_dirs="$_scan_dirs $_d/install"
done
[ -d /usr/local/lib ] && _scan_dirs="$_scan_dirs /usr/local/lib"

if [ -z "$_scan_dirs" ]; then
    log_info "未发现已落位的 hl_ws / ws_livox，跳过 ldd 复核"
    exit 0
fi

# 让 ldd 能解析 ROS 与工作区的**运行期**库：与 start.sh 一致地 source 各 setup.bash。
# 不 source 的话 /opt/ros/<distro>/lib 下的库对 ldd 一律不可见（它们只走 LD_LIBRARY_PATH），
# 复核会把「其实都在、只是没进搜索路径」的库全误报 not found，把好端端的安装判失败。
_ros_distro="${ROS_DISTRO:-humble}"
_ws_setups=""
for _ws in hl_ws ws_livox; do
    _d=$(_probe_ws "$_ws" || true)
    [ -n "$_d" ] && _ws_setups="$_ws_setups $_d/install/setup.bash"
done
set +u   # 第三方 setup.bash 在 set -u 下常引用未定义变量
[ -f "/opt/ros/$_ros_distro/setup.bash" ] && source "/opt/ros/$_ros_distro/setup.bash" >/dev/null 2>&1 || true
for _s in $_ws_setups; do
    source "$_s" >/dev/null 2>&1 || true
done
set -u

log_info "复核成品动态库依赖（ldd）..."
_bad=""      # 严重缺失
_warnlibs="" # 非致命缺失
_n_scanned=0
for _f in $(find $_scan_dirs -type f \( -name '*.so' -o -name '*.so.*' -o -perm -u+x \) 2>/dev/null); do
    # 只看 ELF：避免对 .py / .cmake / 文本文件空跑 ldd
    [ "$(head -c4 "$_f" 2>/dev/null | od -An -tx1 | tr -d ' \n')" = "7f454c46" ] || continue
    _n_scanned=$((_n_scanned + 1))
    _nf=$(ldd "$_f" 2>/dev/null | awk '/not found/ {print $1}')
    [ -n "$_nf" ] || continue
    for _l in $_nf; do
        _hit=false
        for _c in "${CRITICAL_LIBS[@]}"; do
            [ "$_l" = "$_c" ] && { _hit=true; break; }
        done
        if $_hit; then
            _bad="$_bad
      $_l  ← $_f"
        else
            _warnlibs="$_warnlibs
      $_l  ← $_f"
        fi
    done
done

log_info "复核了 $_n_scanned 个 ELF 文件"
if [ -n "$_warnlibs" ]; then
    log_warning "以下库未解析（非必需项，通常不影响主链；如需消除请按名 apt 安装）:$_warnlibs"
fi
if [ -n "$_bad" ]; then
    log_error "必需系统库缺失，装了也起不来:$_bad"
    exit 1
fi

# ── 3. 运行期 dlopen 的库（ldd 看不见）──
#   livox_ros_driver2 是起来之后才 dlopen liblivox_lidar_sdk_shared.so（不是 DT_NEEDED），
#   ldd 对谁都查不出来；缺了只有 livox.log 一行 LibraryLoadException，表现为
#   「雷达驱动秒退、点云/定位/自动作业全哑」。它不在工作区 install 里，只在 /usr/local，
#   卸载重装就会丢（2026-10-26 90 号车实测）。
#   复核不能用 grep -q：命中即退出，ldconfig -p 还在写管道 → SIGPIPE(141)，pipefail 下误判成缺库
if [ -n "$(_probe_ws ws_livox || true)" ] \
        && ! ldconfig -p 2>/dev/null | grep 'liblivox_lidar_sdk_shared\.so' >/dev/null; then
    log_error "缺 liblivox_lidar_sdk_shared.so（Livox-SDK2）—— 雷达驱动运行期 dlopen 它，ldd 查不出来"
    log_error "  修法: 载荷 usr-local/lib/ 带上它（deploy/prebuild_so.py --with-hl-ws 自动收）；"
    log_error "        或在车机上装 Livox-SDK2: cd Livox-SDK2 && cmake -B build -DCMAKE_BUILD_TYPE=Release && \\"
    log_error "        cmake --build build -j4 && sudo cmake --install build && sudo ldconfig"
    exit 1
fi

log_success "系统库复核通过（必需库全部可解析）"
exit 0
