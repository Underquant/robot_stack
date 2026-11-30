#!/bin/bash
# ============================================================
# 车机「雷达网口」静态地址配置（幂等，可反复执行）
#
# 作用：给雷达所在的**物理有线网口**配上车机侧静态地址（默认 192.168.3.50/24），
#       让车机能与雷达（默认 192.168.3.135）同网段通信。
#
# 为什么要有这个脚本（2026-10-14 在 192.168.90.1 实测）：
#   雷达网口的地址此前只存在于**镜像/产线**，产品侧既不配也不查 —— 现场表现为
#   自检「雷达网络：eth0 已连通，但没有雷达网段 192.168.3.135 的地址」：eth0 有
#   link，NM 的默认有线连接却停在 DHCP(activating)，而雷达网段没有 DHCP 服务器
#   → 永远拿不到地址 → 雷达驱动绑定 host_ip 失败、无点云、定位起不来。
#   故把这一步纳入安装/升级流程，随包自动配好；配合 config/models/lidars.yaml 的
#   型号文件补缺，才算把「雷达链路」在产线之外完整闭环。
#
# 关键设计（改前先读）：
#   * **地址默认 192.168.3.50/24，无网关、never-default**：雷达网段是点对点专用
#     网段，绝不能抢默认路由（上行由 net_ap.sh 定的「现场 WiFi 主 / 4G 兜底」负责）。
#     该地址必须与**雷达驱动 config json 里 host_net_info 的 host_ip 一致**
#     （mid360s / mid360l 均为 192.168.3.50），且与 config.yaml 的 lidar_ip 同网段。
#   * **网卡自动识别**：本车队两种机型都有（雷达挂 eth1 / 只挂 eth0），故不写死网卡名。
#     识别顺序：
#       1) 已有网口持有雷达网段地址 → 视为已配好，直接跳过（幂等）；
#       2) --iface / config.yaml 的 lidar_net_iface（非空）→ 钉死用它；
#       3) 自动：物理有线网口（/sys/class/net 下 type==1，排除 usb*/wwan*/enx*/ppp*
#          等 USB/4G 上行类）恰好一个 → 用它；多个 → 取「有载波(carrier=1) 且当前
#          无 IPv4」的那个；仍不唯一 → 告警并跳过（请用 --iface 或 config.yaml 钉死）。
#   * **复用现有连接、不攒多余 profile**：优先改绑定该网口的既有有线连接（现场手工
#     建的「有线连接 1」就是这形态）；没有才新建 sb-lidar。与 net_ap.sh 同约定。
#   * **幂等**：先比对现值，一致则不 mod、不 down/up，避免反复抖动；重跑是 no-op。
#   * **不硬失败**：非车机 / 无 NetworkManager / 识别不出网口，都只告警、退出 0，
#     不让安装或升级失败（与 net_ap.sh / headless.sh 同约定）。
#
# 用法（车机上 root 运行，幂等）：
#   sudo bash deploy/net_lidar.sh                       # 自动识别并配好雷达网口
#   sudo bash deploy/net_lidar.sh --iface=eth1          # 钉死网口
#   sudo bash deploy/net_lidar.sh --host-ip=192.168.3.50 --prefix=24
#   sudo bash deploy/net_lidar.sh --status              # 只看状态，不改动
# ============================================================

# 不用 set -e：本脚本大量探测（nmcli 缺、网口无 carrier）都是预期内分支，
# 一律走显式判断 + 末尾 exit 0，绝不因某个探测失败而中断安装/升级。
set -uo pipefail

RADAR_HOST_IP="192.168.3.50"        # 车机雷达网口默认地址（须与驱动 config 的 host_ip 一致）
RADAR_PREFIX="24"                   # 网段前缀（车队统一 /24）
SUBNET_HINT="192.168.3."            # 「已配好」判定用的网段前缀；read 到 lidar_ip 会覆盖
CON_NEW="sb-lidar"                  # 新建连接名（复用既有有线连接时不建）

IFACE_ARG=""
STATUS_ONLY=0

log_info()    { printf '  %s\n' "$*"; }
log_warning() { printf '  [警告] %s\n' "$*"; }
log_success() { printf '  %s\n' "$*"; }
log_error()   { printf '  [错误] %s\n' "$*"; }

usage() {
    cat <<'EOF'
用法: sudo bash deploy/net_lidar.sh [选项]
  （无选项）                   自动识别雷达网口并配好静态地址
  --iface=<网口>               钉死雷达网口（如 eth1）
  --host-ip=<IP>               车机雷达网口地址（默认 192.168.3.50）
  --prefix=<位数>              网段前缀（默认 24）
  --status                     只看状态，不改动
EOF
}

# ── 参数 ──
for _a in "$@"; do
    case "$_a" in
        --iface=*)    IFACE_ARG="${_a#*=}" ;;
        --host-ip=*)  RADAR_HOST_IP="${_a#*=}" ;;
        --prefix=*)   RADAR_PREFIX="${_a#*=}" ;;
        --status)     STATUS_ONLY=1 ;;
        -h|--help)    usage; exit 0 ;;
        *)            log_error "未知参数: $_a"; usage; exit 0 ;;
    esac
done

# ── config.yaml：取 lidar_ip（同网段判定）/ lidar_net_iface（钉死网口）/ lidar_host_ip ──
CFG_FILE=""
for _c in /opt/robot-controller/config/config.yaml \
          "$(cd "$(dirname "$0")/.." 2>/dev/null && pwd)/config/config.yaml" \
          /home/linaro/sb/v2.0/config/config.yaml; do
    if [ -n "$_c" ] && [ -f "$_c" ]; then CFG_FILE="$_c"; break; fi
done

# 读顶层 `key: value`（剥行内注释 / 引号 / 首尾空白），读不到输出空
cfg_get() {
    local _f="$1" _k="$2"
    [ -f "$_f" ] || return 0
    sed -nE "s/^[[:space:]]*${_k}[[:space:]]*:[[:space:]]*(.*)$/\1/p" "$_f" | head -1 \
      | sed -E 's/[[:space:]]*#.*$//; s/^["'"'"']//; s/["'"'"']$//; s/^[[:space:]]+//; s/[[:space:]]+$//'
}

LIDAR_IP="$(cfg_get "$CFG_FILE" lidar_ip)"
if [ -n "$LIDAR_IP" ]; then
    SUBNET_HINT="$(printf '%s' "$LIDAR_IP" | awk -F. '{print $1"."$2"."$3"."}')"
fi
[ -n "$IFACE_ARG" ] || IFACE_ARG="$(cfg_get "$CFG_FILE" lidar_net_iface)"
_host_cfg="$(cfg_get "$CFG_FILE" lidar_host_ip)"
[ -n "$_host_cfg" ] && RADAR_HOST_IP="$_host_cfg"

WANT_ADDR="$RADAR_HOST_IP/$RADAR_PREFIX"

# ── 工具 ──
phys_wired_ifaces() {   # 物理有线网口（排除无线 / USB-4G 上行 / dummy 等虚拟口）
    local _n _t
    # 首选 nmcli：TYPE==ethernet 最权威（无线是 wifi、虚拟口是 dummy/bridge/can…）。
    # 不能只看 /sys/class/net/*/type —— mac80211 的无线虚拟口（wlan0/1）那里同样是 1，
    # 会把无线网口误当雷达口配（2026-10-14 在 192.168.90.1 实测踩到）。
    if command -v nmcli >/dev/null 2>&1; then
        nmcli -t -f DEVICE,TYPE device status 2>/dev/null | awk -F: '$2=="ethernet"{print $1}' \
          | while IFS= read -r _n; do
                case "$_n" in usb*|wwan*|enx*|ppp*) continue ;; esac   # USB/4G 上行类排除
                printf '%s\n' "$_n"
            done
        return 0
    fi
    # 兜底（无 nmcli）：type==1(ARPHRD_ETHER) 且 有 device 实体目录 且 无 wireless 目录
    # —— 排除 mac80211 无线虚拟口（有 wireless）、dummy0 等无实体设备的虚拟口
    for _n in /sys/class/net/*; do
        [ -e "$_n" ] || continue
        _n="${_n##*/}"
        [ "$_n" = "lo" ] && continue
        case "$_n" in usb*|wwan*|enx*|ppp*) continue ;; esac
        _t="$(cat "/sys/class/net/$_n/type" 2>/dev/null || echo "")"
        [ "$_t" = "1" ] || continue
        [ -e "/sys/class/net/$_n/device" ] || continue
        [ -e "/sys/class/net/$_n/wireless" ] && continue
        printf '%s\n' "$_n"
    done
}

ipv4_of() { ip -o -4 addr show "$1" 2>/dev/null | awk '{print $4}'; }

pick_iface() {          # 多网口时的选择：≥1 个物理有线网口，优先「有载波且当前无 IPv4」
    local _list _n _carrier
    _list="$(phys_wired_ifaces)"
    [ -n "$_list" ] || return 1
    if [ "$(printf '%s\n' "$_list" | wc -l)" -eq 1 ]; then printf '%s' "$_list"; return 0; fi
    for _n in $_list; do
        _carrier="$(cat "/sys/class/net/$_n/carrier" 2>/dev/null || echo 0)"
        if [ "$_carrier" = "1" ] && [ -z "$(ipv4_of "$_n")" ]; then printf '%s' "$_n"; return 0; fi
    done
    return 1
}

find_con_for_iface() {  # 找绑定该网口的既有有线连接名（复用，避免攒重复 profile）
    local _c _d
    while IFS= read -r _c; do
        [ -n "$_c" ] || continue
        _d="$(nmcli -g connection.interface-name con show "$_c" 2>/dev/null || true)"
        if [ "$_d" = "$1" ]; then printf '%s' "$_c"; return 0; fi
    done < <(nmcli -t -f NAME con show 2>/dev/null || true)
    return 1
}

print_status() {
    log_info "config.yaml: ${CFG_FILE:-（未找到）}"
    log_info "目标地址: $WANT_ADDR   雷达 IP: ${LIDAR_IP:-（未配置）}"
    log_info "物理有线网口: $(phys_wired_ifaces | tr '\n' ' ')"
    local _n _picked
    for _n in $(phys_wired_ifaces); do
        log_info "  $_n  ipv4=[$(ipv4_of "$_n")]  carrier=$(cat "/sys/class/net/$_n/carrier" 2>/dev/null || echo '?')"
    done
    if [ -n "$IFACE_ARG" ]; then
        log_info "钉死网口: $IFACE_ARG"
    elif _picked="$(pick_iface)"; then
        log_info "将自动选用: $_picked"
    else
        log_info "自动识别不出唯一网口（需 --iface 或 config.yaml 的 lidar_net_iface 钉死）"
    fi
}

# ── 前置：root + nmcli ──
if [ "$(id -u 2>/dev/null)" != "0" ]; then
    log_warning "未以 root 运行，nmcli 改配置会失败；请用: sudo bash $0"
fi
if ! command -v nmcli >/dev/null 2>&1; then
    log_warning "本机无 nmcli（非 NetworkManager 环境），跳过雷达网口配置"
    exit 0
fi

if [ "$STATUS_ONLY" = "1" ]; then
    print_status
    exit 0
fi

# ── 1) 已配好？任一物理有线网口持有雷达网段地址即视为完成（幂等）──
for _n in $(phys_wired_ifaces); do
    if ipv4_of "$_n" | grep -q "^${SUBNET_HINT}"; then
        log_success "$_n 已持有雷达网段地址 $(ipv4_of "$_n")，无需配置"
        exit 0
    fi
done

# ── 2) 选网口 ──
if [ -n "$IFACE_ARG" ]; then
    IFACE="$IFACE_ARG"
    if [ ! -e "/sys/class/net/$IFACE" ]; then
        log_warning "指定的网口 $IFACE 不存在，跳过雷达网口配置"
        exit 0
    fi
    log_info "使用指定网口: $IFACE"
else
    if ! IFACE="$(pick_iface)"; then
        log_warning "无法唯一确定雷达网口（物理有线网口为: $(phys_wired_ifaces | tr '\n' ' ')）"
        log_warning "  请用 --iface=<网口> 或 config.yaml 的 lidar_net_iface 钉死后重跑；本次跳过"
        exit 0
    fi
    log_info "自动识别雷达网口: $IFACE"
fi

# ── 3) 复用/新建连接，配静态地址（幂等：一致则不动）──
if CON="$(find_con_for_iface "$IFACE")"; then
    log_info "复用既有连接: $CON（网口 $IFACE）"
else
    CON="$CON_NEW"
    if ! nmcli -t -f NAME con show 2>/dev/null | grep -qx -- "$CON"; then
        log_info "新建连接: $CON（网口 $IFACE）"
        if ! nmcli con add type ethernet ifname "$IFACE" con-name "$CON" \
                 ipv4.method manual ipv4.addresses "$WANT_ADDR" \
                 ipv4.never-default yes ipv6.method ignore >/dev/null 2>&1; then
            log_warning "新建连接失败（$CON @ $IFACE），跳过雷达网口配置"
            exit 0
        fi
    fi
fi

_cur_method="$(nmcli -g ipv4.method con show "$CON" 2>/dev/null || true)"
_cur_addrs="$(nmcli -g ipv4.addresses con show "$CON" 2>/dev/null || true)"
if [ "$_cur_method" = "manual" ] && [ "$_cur_addrs" = "$WANT_ADDR" ]; then
    log_info "连接配置已符合（manual $WANT_ADDR），无需修改"
else
    log_info "写入静态地址: $WANT_ADDR（无网关 / never-default）"
    if ! nmcli con mod "$CON" ipv4.method manual ipv4.addresses "$WANT_ADDR" \
             ipv4.gateway "" ipv4.never-default yes ipv6.method ignore \
             connection.autoconnect yes >/dev/null 2>&1; then
        log_warning "配置写入失败（$CON），跳过雷达网口配置"
        exit 0
    fi
fi

# ── 4) 激活并校验 ──
if ! ipv4_of "$IFACE" | grep -q "^${RADAR_HOST_IP}/"; then
    log_info "激活连接: $CON"
    nmcli con up "$CON" >/dev/null 2>&1 || true
fi

if ipv4_of "$IFACE" | grep -q "^${RADAR_HOST_IP}/"; then
    log_success "雷达网口已就绪: $IFACE = $WANT_ADDR（连接 $CON）"
else
    log_warning "地址未生效: $IFACE 当前为 [$(ipv4_of "$IFACE")]，期望 $WANT_ADDR"
    log_warning "  可手动重试: sudo nmcli con up $CON；仍不行请检查 NetworkManager 日志"
    exit 0
fi

# ── 5) 顺带探一下雷达是否在线（不通只提示，不算失败）──
if [ -n "$LIDAR_IP" ] && command -v ping >/dev/null 2>&1; then
    if ping -c 1 -W 1 "$LIDAR_IP" >/dev/null 2>&1; then
        log_success "雷达 $LIDAR_IP 可达 ✓"
    else
        log_warning "雷达 $LIDAR_IP ping 不通（检查雷达是否上电 / 网线 / 雷达 IP 是否为 $LIDAR_IP）"
        # 雷达侧地址是**车队固定值**（config.yaml 的 lidar_ip），驱动只认它：现场有人用
        # Livox Viewer 把雷达改成 .152 之类后，驱动日志只会「found lidar not defined in the
        # user-defined config」，点云/IMU 话题一个都不建，建图必然失败（2026-10-26 实测）。
        # 故固定地址 ping 不通时广播搜雷达、把地址写回固定值并重启它。
        _TOOLS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" 2>/dev/null && pwd)/tools"
        if [ -f "$_TOOLS_DIR/livox_set_ip.py" ] && command -v python3 >/dev/null 2>&1; then
            log_warning "  尝试自动校准雷达 IP（现场被改过时会拉回固定值）"
            if python3 "$_TOOLS_DIR/livox_set_ip.py" --target "$LIDAR_IP" \
                    --bind "$RADAR_HOST_IP" --gw "${LIDAR_IP%.*}.1"; then
                log_success "雷达已固定为 $LIDAR_IP ✓"
            else
                log_warning "  自动校准未成功：请检查雷达上电/网线，或用 Livox Viewer 手动改回 $LIDAR_IP"
            fi
        fi
    fi
fi

exit 0
