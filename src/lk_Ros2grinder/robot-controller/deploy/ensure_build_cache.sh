#!/bin/bash
# 车机侧「编译加速」就绪：ccache + swap —— 让**安装设备自己**也具备编译缓存与内存兜底。
#
# 为什么需要：OTA 升级 / 首装时车机上要真编译两步（update.sh 的 _deploy_ros_workspace）：
#   1. colcon build（interface_package 的 .action 生成、lidar_tilt_correction 的 C++）
#   2. cython_build_ros.py（ROS 侧 3 个 ament_python 包的 .py → C → gcc 编成 .so）
# 这两步每台车每次升级都跑一遍，而升级包通常只改了几个模块 —— 没缓存就是每次全量。
#
#   · ccache：按「预处理后的源码 + 编译参数」做内容寻址缓存。源码没变的编译单元直接
#     命中，跳过 gcc。缓存目录在 $HOME/.cache/ccache（在 ~/.sbros2 之外，发版清理
#     编译根不会清掉它），跨版本累计，升级越多次越省。
#   · swap：升级时生产程序（定位 lightning / 建图）往往还在跑，7.7G 内存被占掉一半时
#     colcon build 很容易被内核 OOM 杀掉 —— 报错长这样：
#       c++: fatal error: 已杀死 signal terminated program cc1plus
#     看着像编译错误，其实是内存不够。8G swap 就能扛过去。
#
# 作用范围（要说清）：只加快「安装 / 升级时的编译」，**不影响机器人运行时性能**
# （定位、建图、点云处理是运行期的事，与编译器缓存无关）。
#
# 幂等：装过 / 已有的都不重做；apt 不通、磁盘不够、非 root 时只告警并返回 0
# —— 这是加速项，绝不能因为它阻断升级。
#
# 用法（车机上，root）：
#   sudo bash /opt/robot-controller/deploy/ensure_build_cache.sh
# 环境变量可调：SWAP_SIZE_GB（默认 4）、CCACHE_MAX_GB（默认 5）、DEPLOY_USER（默认自动识别）

set -u

SWAP_SIZE_GB="${SWAP_SIZE_GB:-4}"
CCACHE_MAX_GB="${CCACHE_MAX_GB:-5}"
SWAPFILE="${SWAPFILE:-/swapfile}"
PROFILE_SH="/etc/profile.d/00-sbros-build-cache.sh"

say()  { echo "  $*"; }
ok()   { echo "  [OK]   $*"; }
warn() { echo "  [WARN] $*"; }

echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo "● 编译加速就绪（ccache + swap）"
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"

# ── 0. 权限 ──
if [ "$(id -u)" -ne 0 ]; then
    warn "非 root 运行，跳过（需要 root 装包 / 建 swap）"
    exit 0
fi

# 部署用户：编译以工作区属主身份跑（update.sh 的 _ros_run_as_owner），
# ccache 配置与缓存目录都要落在那个用户下，否则命中不到。
DEPLOY_USER="${DEPLOY_USER:-${SUDO_USER:-}}"
if [ -z "$DEPLOY_USER" ] || [ ! -d "/home/$DEPLOY_USER" ]; then
    for _u in linaro ubuntu nvidia; do
        if [ -d "/home/$_u" ]; then DEPLOY_USER="$_u"; break; fi
    done
fi
[ -n "$DEPLOY_USER" ] && say "部署用户: $DEPLOY_USER" || warn "未能识别部署用户，只做系统级配置"

# ── 1. ccache ──
echo
say "1) ccache"
if ! command -v ccache >/dev/null 2>&1; then
    say "   未安装，尝试 apt 安装（需要联网）..."
    if timeout 180 apt-get install -y -qq ccache >/dev/null 2>&1; then
        ok "ccache 已安装"
    else
        warn "ccache 安装失败（离线或 apt 源不可用）—— 本次按原速编译，不影响升级"
    fi
else
    ok "ccache 已存在: $(ccache --version 2>/dev/null | head -1)"
fi

if command -v ccache >/dev/null 2>&1; then
    # Ubuntu 的 ccache 包会在 /usr/lib/ccache 放 gcc/g++/cc/c++ 软链，把该目录排到 PATH
    # 最前面，cmake / distutils 全部自动走缓存。镜像里偶尔缺这个目录，这里补上。
    if [ ! -d /usr/lib/ccache ]; then
        mkdir -p /usr/lib/ccache
        for _c in gcc g++ cc c++ gcc-11 g++-11; do
            ln -sf /usr/bin/ccache "/usr/lib/ccache/$_c" 2>/dev/null || true
        done
        ok "已补建 /usr/lib/ccache 编译器软链"
    else
        ok "/usr/lib/ccache 软链已存在"
    fi

    # 缓存上限与目录（按部署用户，编译就是以他的身份跑的）
    if [ -n "$DEPLOY_USER" ]; then
        sudo -u "$DEPLOY_USER" env CCACHE_DIR="/home/$DEPLOY_USER/.cache/ccache" \
            ccache -M "${CCACHE_MAX_GB}G" >/dev/null 2>&1 \
            && ok "ccache 上限 ${CCACHE_MAX_GB}G（缓存目录 /home/$DEPLOY_USER/.cache/ccache）" \
            || warn "ccache 上限设置失败（不影响使用，走默认 5G）"
    fi
fi

# ── 2. 让 colcon / Cython 编译真正用上 ccache ──
# 光装 ccache 不够：车机侧编译是 `sudo -u <owner> bash`（非 login shell），
# 读不到 /etc/profile.d。这里落一份 profile 供人工 SSH 时用，
# update.sh / install.sh 的编译段会**显式** export CMAKE_*_COMPILER_LAUNCHER 兜底。
echo
say "2) 编译环境"
if command -v ccache >/dev/null 2>&1; then
    cat > "$PROFILE_SH" <<'EOF'
# 车机侧编译加速（由 deploy/ensure_build_cache.sh 生成）
export PATH="/usr/lib/ccache:$PATH"
export CMAKE_C_COMPILER_LAUNCHER=ccache
export CMAKE_CXX_COMPILER_LAUNCHER=ccache
EOF
    chmod 0644 "$PROFILE_SH"
    ok "已写 $PROFILE_SH"
else
    rm -f "$PROFILE_SH"
    warn "无 ccache，跳过编译环境配置"
fi

# ── 3. swap ──
echo
say "3) swap（内存兜底，防升级编译时 OOM）"
if swapon --show 2>/dev/null | grep -q '^/'; then
    ok "已有 swap: $(swapon --show 2>/dev/null | awk 'NR==2{print $1, $2}')"
    # 已启用但没写 fstab（比如人工 swapon 出来的）→ 补上持久化，否则重启就没了
    if [ -f "$SWAPFILE" ] && ! grep -q "^\s*$(printf '%s' "$SWAPFILE" | sed 's/[.*^$/[]/\\&/g')\s" /etc/fstab 2>/dev/null; then
        echo "$SWAPFILE none swap sw 0 0" >> /etc/fstab && ok "已补写 /etc/fstab（原 swap 未持久化）"
    fi
else
    _avail_gb=$(df -k / | awk 'NR==2{print int($4/1048576)}')
    _need=$((SWAP_SIZE_GB + 2))
    if [ "$_avail_gb" -lt "$_need" ]; then
        warn "根分区可用 ${_avail_gb}G，不足 ${_need}G，跳过建 swap（可用 SWAP_SIZE_GB 调小）"
    else
        say "   创建 ${SWAP_SIZE_GB}G swapfile: $SWAPFILE ..."
        if fallocate -l "${SWAP_SIZE_GB}G" "$SWAPFILE" 2>/dev/null \
           || dd if=/dev/zero of="$SWAPFILE" bs=1M count=$((SWAP_SIZE_GB * 1024)) status=none; then
            chmod 600 "$SWAPFILE"
            if mkswap "$SWAPFILE" >/dev/null 2>&1 && swapon "$SWAPFILE" 2>/dev/null; then
                ok "swap 已启用 ${SWAP_SIZE_GB}G"
                # 持久化：重启后仍生效（幂等去重）
                grep -q "^\s*$(printf '%s' "$SWAPFILE" | sed 's/[.*^$/[]/\\&/g')\s" /etc/fstab 2>/dev/null \
                    || echo "$SWAPFILE none swap sw 0 0" >> /etc/fstab
                ok "已写入 /etc/fstab（重启后仍生效）"
                # 降低换页倾向：物理内存还够时别把运行中的定位进程换出去
                sysctl -w vm.swappiness=10 >/dev/null 2>&1 || true
                grep -q '^vm.swappiness' /etc/sysctl.conf 2>/dev/null \
                    || echo "vm.swappiness=10" >> /etc/sysctl.conf
            else
                rm -f "$SWAPFILE"
                warn "swap 启用失败，已清理（不影响升级）"
            fi
        else
            rm -f "$SWAPFILE"
            warn "swapfile 创建失败（不支持 fallocate 且 dd 空间不足）"
        fi
    fi
fi

# ── 4. 摘要 ──
echo
say "当前状态:"
[ -n "${DEPLOY_USER:-}" ] && command -v ccache >/dev/null 2>&1 && [ -d "/home/$DEPLOY_USER" ] && \
    sudo -u "$DEPLOY_USER" env CCACHE_DIR="/home/$DEPLOY_USER/.cache/ccache" ccache -s 2>/dev/null \
        | grep -E "cache size|Hits|Misses" | head -4 | sed 's/^/    /'
free -h 2>/dev/null | awk 'NR<=3{print "    "$0}'
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
exit 0
