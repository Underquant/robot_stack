#!/bin/bash
# ============================================================
# 车机 WiFi 热点（AP）+ 互联网共享
#
# 作用：车机自带 WiFi 热点，平板/手机连上后
#   1) 直连车机服务（http://<热点地址>:8000 + /ws）；
#   2) 通过车机上行出网（**现场 WiFi 为主上行，4G usb0 仅兜底**，见下「出网优先级」）。
#
# 关键设计（都是现场踩过的坑，改前先读）：
#   * **AP 与 STA 并发**：这颗 AIC8800 驱动支持多虚拟接口（iw list:
#     `#{managed, mesh point} <= 1, #{AP} <= 1, ... #channels <= 3`），所以热点**不必独占射频**：
#     wlan0 做 AP，另建 station 虚拟接口 wlan1 连现场 WiFi（现场 WiFi 的 NM 连接
#     绑 `connection.interface-name=wlan1`）。虚拟接口由
#     sb-wlan-sta.service 开机自建（本脚本负责安装），两者互不抢设备。
#     **内置三套站点 WiFi 凭据**（禾伦_5G / Ahl6666 / subei888，见 STA_PROFILES）：脚本逐条
#     复用/新建绑定 wlan1 的 NM 连接（现场手工建的 xxx-STA 也复用，避免攒重复 profile
#     互相抢；与 app/routes/wifi.py 同约定），都设 autoconnect + 各自优先级 →
#     车机开机后 NM 按「在范围内 + 优先级」自动选一套出网；
#     传 `--sta-ssid=<SSID> --sta-psk=<密码>` 只内置那一套，`--sta-ssid=` 留空则跳过
#     （退回"只管接口、凭据只在设备 NM 里"的旧行为）。
#     AP 侧仍要 autoconnect-priority=100：否则 wlan0 会被现场 WiFi 抢走、热点起不来。
#     **不需要 hostapd** —— NM 的 shared 模式用 wpa_supplicant 的 AP 模式起热点，
#     并自动拉起 dnsmasq 做 DHCP/DNS。
#   * **热点信道自动跟随上行 STA**：wlan0(AP) 与 wlan1(STA) 是同一颗单射频芯片
#     （wiphy 0），跨信道时单 radio 只能时分切换 → 客户端关联后迅速丢包/掉线
#     （2026-10-08 实测：AP ch6 / STA ch7，客户端 ping 20/20 全丢；把 AP 对齐到 ch7
#     后丢包 3%，DNS/出网/H5 全通）。故 AP 信道**始终跟随**上行 STA 当前信道
#     （见 follow_sta_channel）；显式 --band/--channel 仅作「无现场 WiFi」时的兜底，
#     不再是「钉死信道」——现场 禾伦_5G 落在 ch36/ch48，热点若钉 ch44 必跨信道被打断
#     （连 WiFi 时分不出热点，2026-12 现场踩坑）。
#     上行未连接时保持现有 AP 配置不动，避免用默认值把已对的信道改回错。
#     车机平时不跑本脚本，故另装 NM dispatcher（见 write_ap_follow_dispatcher）：
#     wlan1 每次连上/换网就按它的信道对齐 sb-ap，覆盖开机自启与 App 内切换 WiFi。
#   * **STA 钉 BSSID（单射频同信道的前提）**：同一 SSID 常有多个 BSSID 落在不同信道
#     （现场 禾伦_5G 就有 ch36 与 ch48 两个）。不钉的话 wpa_supplicant 按信号强弱挑，
#     挑到与热点不同信道的那个时，单射频驱动直接回
#     `CTRL-EVENT-ASSOC-REJECT bssid=00:00:00:00:00:00 status_code=1`（**全零 BSSID = 驱动层
#     拒绝，不是密码错**），NM 重试约 75s 后 `failed(reason 'no-secrets')` 并**不再自动重连**
#     → 车机整轮离线（无默认路由、MQTT 断），只能人工 `nmcli con up`（2026-10-22 现场实证：
#     开机一小时没连上，就是这个形态）。故本脚本开机/OTA 时会扫一次，**优先选与热点同信道
#     的 BSSID 并钉进 STA profile**（见 pick_sta_bss），开机 NM 自动连也只走它；
#     dispatcher 只在连上后对齐信道，救不了"连之前信道就不对"（先有鸡先有蛋）。
#     路由器换信道/BSSID 时由 failover timer 周期重钉（见 repin_sta_bss_if_stale）。
#   * **AP 射频挂死看门狗**：跟随上行信道要对 sb-ap 做 down+up（单射频下换信道只能重建 AP），
#     这次「拆 AP 再建」偶发把 AIC8800 固件的命令队列搞崩（2026-10-14 01:35 现场实证：
#     dmesg `cmd queue crashed` / `Failed to start AP (-5)`；此后 vif_table 损坏、整颗射频
#     废掉——热点再也发不出 beacon（客户端搜不到 SSID）、上行 wlan1 一起失效，NM 重试 276 次
#     都无效，只能整机复位）。故装 sb-ap-watchdog.{service,timer}（每 WATCHDOG_INTERVAL 秒
#     巡检，见 ap_watchdog_once）：确诊后重载 AIC8800 驱动复位芯片、重建 wlan1 并拉起热点，
#     仍无效则兜底整机复位，把「永久失联、须人工上电」收敛成一次十几秒的自动抖动。
#     手动跑: sudo bash deploy/net_ap.sh --ap-watchdog-status。
#   * 出网 MASQUERADE **不绑定出接口**（NM shared 的默认行为）：车机默认路由走哪，
#     热点客户端就走哪 —— 故「谁当主上行」完全由默认路由的 metric 决定，见下一条。
#   * **出网优先级 = 现场 WiFi > 4G usb0**（现场靠 WiFi 出网，4G 只做兜底）：NM 按
#     **设备类型**给默认 metric —— 以太网类 100、WiFi 600；而 4G dongle 是 cdc_ether
#     （USB 以太网，归"以太网类"）→ 4G 拿 100 把 WiFi 的 600 压在下面，表现成
#     "现场 WiFi 明明连上了，车机/客户端却上不了网"（2026-10-12 在 198 号车实测：
#     IPv4 默认路由走了没外网的 usb0，只有 IPv6 侥幸还走 wlan1 撑着）。
#     故这里显式定序：现场 WiFi 上行连接 metric=50（主上行）、USB/4G 上行连接
#     metric=700（兜底）；现场 WiFi 掉了它的路由随之消失，4G 的路由自然顶上来。
#     不写死 4G 接口名/连接名 —— 按 usb*/wwan*/enx*/ppp* 前缀识别，现场各种 dongle 都对得上。
#   * **连通性探测兜底（静态 metric 的死角）**：静态定序解决不了「接口在、却没网」——
#     最典型是没插 SIM 的 4G 棒：usb0 有网关、metric 也小，默认路由照样给它，可它出不了网
#     （表现成「WiFi 连着却上不了网」，界面出网方式还显示 4G）。故另装
#     sb-uplink-failover.{service,timer}（每 FAILOVER_INTERVAL 秒）：分别绑 wlan1/usb*
#     探公网，谁通谁当主（都通时现场 WiFi 优先），只在「期望 ≠ 当前默认路由」时才切。
#     手动跑: sudo bash deploy/net_ap.sh --failover / --failover-status。
#   * rk3588 的 5.10.209 内核没有 nf_tables 模块，而 /usr/sbin/iptables 默认是 nft
#     后端 → NM 装 shared 防火墙规则会失败（journal 里 iptables ... 退出码 2）：
#     表现成"热点能连但上不了网"。故激活后**校验 MASQUERADE**，缺了就切
#     iptables-legacy 并重激活。只在探测到 NAT 缺失时才动 alternatives。
#   * 热点网段固定 192.168.90.1/24：各车独立、互不冲突，App 侧地址少变。
#     与 eth0(192.168.1.x)、雷达 eth1(192.168.3.x)、4G usb0(10.x) 都不重叠。
#   * 默认走 5G ch44（非 DFS），因为现场 2.4G 很挤：禾伦 ch1/ch8、Xiaomi 与 DIRECT ch11、
#     宏锐铭创与 DY-013240 ch9；5G 只有禾伦_5G 占 ch36（-33dBm 很近），故避开 36 用 44。
#     这块 AIC8800 两个band 都能发 AP（实测 2.4G ch1/ch6、5G ch36 客户端均可见），
#     碰到只支持 2.4G 的客户端：若上行本就是 2.4G，**不传参**即自动跟随，无需手动回退；
#     确需手动指定时，**必须与上行同信道/同频段**，否则又会跨信道掉线。
#
# 用法（车机上 root 运行，幂等，可反复执行）：
#   sudo bash deploy/net_ap.sh                        # 建/更新热点并启用（SSID 取硬件设备编号）
#   sudo bash deploy/net_ap.sh --status                # 只看状态，不改动
#   sudo bash deploy/net_ap.sh --off                   # 关闭热点并取消开机自启
#   sudo bash deploy/net_ap.sh --no=901234567890123    # 显式指定设备编号
#   sudo bash deploy/net_ap.sh --ssid=hl_90 --psk=12345678
#   sudo bash deploy/net_ap.sh --failover-status       # 看两条上行的连通性探测与当前默认路由
# ============================================================

set -euo pipefail

CON_NAME="sb-ap"
IFACE="wlan0"
STA_IFACE="wlan1"                       # AP+STA 并发的 station 虚拟接口（见 ensure_sta_vif）
STA_UNIT="sb-wlan-sta.service"          # 开机自建 STA_IFACE 的 unit（本脚本负责安装）
STA_UNIT_PATH="/etc/systemd/system/$STA_UNIT"
STA_CON_PREFIX="sb-sta-"                # 现场 WiFi 上行连接名前缀（与 app/routes/wifi.py 一致）
STA_METRIC="50"                         # 现场 WiFi 上行默认路由 metric（< 以太网类默认 100 → 主上行）
STA_BSS_STATE="/run/sb-ap-sta-bss"      # BSSID 重钉冷却戳目录（tmpfs，重启即清）
STA_BSS_COOLDOWN="120"                  # 两次重钉的最小间隔（秒；failover timer 每 20s 跑一次，别每次都扫）
STA_SCAN_FORCE=false                    # 是否主动触发全信道扫描（默认关，见 refresh_sta_scan：单射频扫描会打断热点）
STA_BGSCAN="simple:120:-70:300"         # STA 背景漫游扫描（长间隔+宽松阈值：单射频下任何扫描都打断热点）
STA_HEALTH_STATE="/run/sb-ap-sta-health" # DHCP 假在线计数/冷却（tmpfs，重启即清）
STA_IPV4_REAPPLY_AFTER="3"              # 连续 N 次探测无 IPv4 才先 reapply（默认 3×20s，避开正常续租）
STA_IPV4_REAPPLY_COOLDOWN="60"           # reapply 自身也限频，避免连续触发 IP 配置重载
STA_IPV4_RECONNECT_AFTER="6"            # 连续 N 次仍无 IPv4 才断开重连（默认 2min，不在 DHCP 等待期打断）
STA_IPV4_RECONNECT_COOLDOWN="120"        # 断线重连的最小间隔，避免 DHCP 异常时周期性抖断
USB_METRIC="700"                        # 4G/USB 上行降级后的 metric（远大于 WiFi/以太网 → 仅兜底）
# 4G 自动拨号（移远 EC800K 等 RNDIS/ECM 模组）：原版假设 4G 已自拨号、usb0 有 IP，但 EC800K
# 是 RNDIS 模式必须靠 quectel-CM 拨号，且联通卡 APN 是 3gnet（不是移动 cmnet）。故补一个独立
# 拨号服务，自动按 IMSI 识别运营商选 APN，拨号后 usb0 出 IP，demote_usb_uplink / failover 照常兜底。
DIAL_UNIT="sb-quectel-dial.service"     # 4G 拨号常驻服务（本脚本负责安装，与热点/上行解耦）
DIAL_UNIT_PATH="/etc/systemd/system/$DIAL_UNIT"
DIAL_SCRIPT="/usr/local/bin/sb-quectel-dial.sh"
DIAL_QUECTEL_CM="/usr/local/bin/quectel-CM"   # 移远官方拨号工具路径
DIAL_USB_IFACE="usb0"                   # EC800K 的 RNDIS/ECM 网卡（拔插或换模组时按需改）
DIAL_DNS="223.5.5.5 119.29.29.29"       # 公共 DNS（4G 拨上号后写入，供车机与热点客户端解析）
# 出网探测自动切换：静态 metric 解决不了「接口在、却没网」，靠周期探测兜底（见 failover_once）
FAILOVER_UNIT="sb-uplink-failover.service"
FAILOVER_TIMER="sb-uplink-failover.timer"
FAILOVER_UNIT_PATH="/etc/systemd/system/$FAILOVER_UNIT"
FAILOVER_TIMER_PATH="/etc/systemd/system/$FAILOVER_TIMER"
FAILOVER_INTERVAL="20"                  # 探测周期（秒）
FAILOVER_HOSTS="223.5.5.5 114.114.114.114"   # 探测目标：任一有回包即算“这条能出网”
FAILOVER_PING_COUNT="3"                 # 单目标发几个包（1 个易被偶发丢包误判成“没网”）
FAILOVER_PING_WAIT="2"                  # 单包等待上限（秒）
FAILOVER_FAIL_THRESHOLD="2"             # WiFi 连续 N 次探不通才切 4G（防单次抖动来回切）
FAILOVER_FAIL_STATE="/run/sb-uplink-failover.fails"  # 连续失败计数（tmpfs，重启清零）
UPLINK_PREF_FILE="/opt/robot-controller/uplink_pref"  # 手动出网偏好：auto / wifi / 4g
UPLINK_PREF=""                           # --uplink-pref 传入值
# AP 射频挂死看门狗（AIC8800 固件命令队列崩溃后重载驱动自愈，见 ap_watchdog_once）
AP_WATCHDOG_UNIT="sb-ap-watchdog.service"
AP_WATCHDOG_TIMER="sb-ap-watchdog.timer"
AP_WATCHDOG_UNIT_PATH="/etc/systemd/system/$AP_WATCHDOG_UNIT"
AP_WATCHDOG_TIMER_PATH="/etc/systemd/system/$AP_WATCHDOG_TIMER"
WATCHDOG_INTERVAL="20"                  # 巡检周期（秒）
WATCHDOG_DOWN_STREAK="9"                # 连续 N 次「该在线却不在线」即确诊（无 dmesg 签名时的兜底判据）
WATCHDOG_COOLDOWN="180"                 # 一次自愈后 N 秒内不重复自愈（避免同一挂死反复重载）
WATCHDOG_RELOAD_MAX="2"                 # 连续 N 次「重载后仍起不来」→ 升级为整机复位
WATCHDOG_REBOOT_ENABLED="true"          # 自愈失败是否允许自动整机复位（false 则仅告警等人工）
WATCHDOG_REBOOT_MIN_INTERVAL="1800"     # 两次自动复位的最小间隔（秒，防重启循环）
WATCHDOG_MODULE_DIR="/lib/modules"      # AIC8800 .ko 目录（本机非标准布局：.ko 直接放这里，非 <release>/）
WATCHDOG_STATE_DIR="/run/sb-ap-watchdog"          # 巡检运行态（tmpfs，重启即清）
WATCHDOG_REBOOT_STAMP="/var/lib/sb-ap-watchdog/last_reboot"   # 自动复位时间戳（需持久，防重启循环）
SELF_PATH="$(cd "$(dirname "$0")" 2>/dev/null && pwd)/$(basename "$0")"   # 供 systemd unit 回调本脚本
# 现场 WiFi 预置凭据（一键安装包内置，装机即逐条建 NM 连接，NM 按「在范围内 + 优先级」自选）：
#   格式 SSID|密码|自动连接优先级（大者优先；几个都在范围内时优先连 禾伦_5G）
STA_PROFILES=(
    "禾伦_5G|15589040777|20"
    "Ahl6666|15589040777|10"
    "subei888|subei88888|0"
)
STA_SSID=""                             # --sta-ssid 显式指定时只建这一套（留空则跳过 STA）；默认空 = 用上面的预置表
STA_PSK="15589040777"                   # 预置表/--sta-ssid 的配套密码（--sta-psk 覆盖）
STA_SSID_SET=false                      # 是否显式传过 --sta-ssid（显式才覆盖预置表）
BAND="a"
CHANNEL="44"
# 是否显式指定 band/channel：默认（都没指定）时 AP 信道自动跟随上行 STA，见 follow_sta_channel
BAND_EXPLICIT=false
CHANNEL_EXPLICIT=false
AP_FOLLOW_DISPATCHER="sb-ap-follow-channel"   # NM dispatcher 名（上行变化时自动对齐 AP 信道）
DISPATCHER_DIR="/etc/NetworkManager/dispatcher.d"
AP_RECONFIGURE_LOCK="/run/sb-ap-reconfigure.lock"  # dispatcher 与补钉共用，禁止并发拆建 AP
AP_ADDR="192.168.90.1/24"
PSK="12345678"
DEVICE_NO=""
SSID=""
ACTION="apply"

RED='\033[0;31m'; GREEN='\033[0;32m'; YELLOW='\033[1;33m'; CYAN='\033[0;36m'; NC='\033[0m'
log_info()    { echo -e "[${CYAN}INFO${NC}]    $1"; }
log_success() { echo -e "[${GREEN}SUCCESS${NC}] $1"; }
log_warning() { echo -e "[${YELLOW}WARNING${NC}] $1"; }
log_error()   { echo -e "[${RED}ERROR${NC}]   $1"; }
log_step()    { echo; echo -e "${CYAN}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}"; echo -e "${CYAN}● $1${NC}"; echo -e "${CYAN}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}"; }

usage() {
    cat <<'EOF'
用法: sudo bash deploy/net_ap.sh [选项]
  (无参数)                建/更新热点并启用，SSID = hl_<硬件设备编号>
  --status                只打印当前状态，不做任何改动
  --off                   关闭热点并取消开机自启（连接保留）
  --no=<15位编号>         显式指定设备编号（默认自动取 device_no）
  --ssid=<完整SSID>       显式指定 SSID（优先级高于 --no）
  --psk=<密码>            热点密码，默认 12345678（8-63 位）
  --sta-ssid=<SSID>       只内置这一套现场 WiFi（默认内置三套：禾伦_5G / Ahl6666 / subei888）；留空则跳过
  --sta-psk=<密码>        配合 --sta-ssid 的密码，默认 15589040777
  --iface=wlan0           无线网卡名
  --addr=192.168.90.1/24  热点地址（勿与 eth0/雷达 eth1/4G 网段重叠）
  --band=a --channel=44   热点频段与信道。**作为「无现场 WiFi 时」的初始兜底信道**。
                          有现场 WiFi（如禾伦_5G）时，热点会**自动跟随其上行的实际信道**
                          （AP 与 STA 共用单射频，必须同信道，否则连 WiFi 时分不出热点）。
                          现场固定 5G 可顺手指定 --band=a --channel=44 兜底，其余情况可省略。
  --failover              立即探测一次并按连通性切换主上行（幂等，systemd timer 也回调它）
  --failover-status       只打印两条上行的连通性探测结果与当前默认路由
  --ap-watchdog-once      立即跑一次 AP 射频挂死巡检（幂等，systemd timer 也回调它）
  --ap-watchdog-recover   不判据、直接强制自愈一次（重载 AIC8800 驱动 + 重建 wlan1 + 拉热点）
  --ap-watchdog-status    只看 AP 看门狗状态（timer、dmesg 挂死签名、连续未激活计数）
  --install-4g            只安装 4G 自动拨号（EC800K，自动按 IMSI 选 APN，含 DNS 持久化）
  --4g-status             只看 4G 拨号状态（服务、进程、usb0 IP、默认路由、DNS）
EOF
}

while [ $# -gt 0 ]; do
    case "$1" in
        --no=*)      DEVICE_NO="${1#*=}" ;;
        --ssid=*)    SSID="${1#*=}" ;;
        --psk=*)     PSK="${1#*=}" ;;
        --sta-ssid=*) STA_SSID="${1#*=}"; STA_SSID_SET=true ;;
        --sta-psk=*)  STA_PSK="${1#*=}" ;;
        --iface=*)   IFACE="${1#*=}" ;;
        --addr=*)    AP_ADDR="${1#*=}" ;;
        --band=*)    BAND="${1#*=}"; BAND_EXPLICIT=true ;;
        --channel=*) CHANNEL="${1#*=}"; CHANNEL_EXPLICIT=true ;;
        --status)    ACTION="status" ;;
        --off)       ACTION="off" ;;
        --failover-once|--failover) ACTION="failover" ;;
        --uplink-pref)
            ACTION="uplink-pref"
            if [ $# -ge 2 ]; then shift; UPLINK_PREF="$1"; fi ;;
        --uplink-pref=*) ACTION="uplink-pref"; UPLINK_PREF="${1#*=}" ;;
        --failover-status)          ACTION="failover-status" ;;
        --ap-watchdog-once|--ap-watchdog) ACTION="ap-watchdog" ;;
        --ap-watchdog-recover)            ACTION="ap-watchdog-recover" ;;
        --ap-watchdog-status)             ACTION="ap-watchdog-status" ;;
        --install-4g)                      ACTION="install-4g" ;;
        --4g-status)                       ACTION="4g-status" ;;
        -h|--help)   usage; exit 0 ;;
        *)           log_error "未知参数: $1"; echo; usage; exit 1 ;;
    esac
    shift
done

# --sta-ssid 显式给了就只内置这一套（兼容老调用方/App 的手工切换）；显式留空 = 跳过 STA
if [ "$STA_SSID_SET" = true ]; then
    if [ -n "$STA_SSID" ]; then STA_PROFILES=("${STA_SSID}|${STA_PSK}|0"); else STA_PROFILES=(); fi
fi

if [ "$EUID" -ne 0 ]; then
    log_error "请以 root 运行: sudo bash $0"
    exit 1
fi

# ── 设备编号 → SSID ────────────────────────────────────────────
# 15 位编号（90 前缀）的唯一实现是 lkCommon/commonIot/device_no.py，它会把结果缓存在
# 运行时数据目录的 .device_no 里。本脚本**不重写那套哈希**（两处规则一漂移就会生出
# 两个编号），只按顺序取已存在的编号：
#   1) --no= 显式指定
#   2) 各候选数据目录下的 .device_no 缓存（按 config.yaml 的 dir_data 找，别猜路径；
#      再补一个 <安装根>/../data —— 老二进制包里缓存实际落在那里，见下面注释）
#   3) python 里直接问 device_no.py：源码树与二进制包都是
#      lkCommon/commonIot/device_no.（py|so），同一条子模块路径两种布局都成立 ——
#      新车首次装完缓存还不存在，全靠这条路径取号
# 都取不到就报错要人显式指定 —— 宁可让人填，也不要现场猜一个错的 SSID 出去。
resolve_device_no() {
    local root cfg dir v
    root="$(cd "$(dirname "$0")/.." && pwd)"
    if [ -n "$DEVICE_NO" ]; then printf '%s' "$DEVICE_NO"; return 0; fi

    local candidates=()
    if [ -n "${ROBOT_DATA_DIR:-}" ]; then candidates+=("$ROBOT_DATA_DIR/.device_no"); fi
    for cfg in "$root/config/config.yaml" "/opt/robot-controller/config/config.yaml"; do
        if [ -r "$cfg" ]; then
            dir="$(sed -nE 's/^[[:space:]]*dir_data[[:space:]]*:[[:space:]]*"?([^"#]*)"?.*/\1/p' "$cfg" \
                   | head -1 | tr -d ' \t\r\n')"
            if [ -n "$dir" ]; then
                case "$dir" in /*) ;; *) dir="$root/$dir" ;; esac
                candidates+=("$dir/.device_no")
            fi
        fi
    done
    # <安装根>/../data：老二进制包（子目录被合并进 _bundle_iot*.so 后整目录删除）下
    # device_no.py 拿 __file__ 向上 3 层会落到 $INSTALL_DIR 的**上一级**
    # （实测 90 号车: 缓存是 /opt/data/.device_no）。现在逐文件编译、路径与源码态一致，
    # 这条只是给老缓存留的兜底。
    candidates+=("$root/data/.device_no" "$(dirname "$root")/data/.device_no" "/opt/robot-controller/data/.device_no")

    for v in "${candidates[@]}"; do
        if [ -r "$v" ]; then
            v="$(tr -d ' \t\r\n' < "$v")"
            if printf '%s' "$v" | grep -qE '^[0-9]{15}$'; then printf '%s' "$v"; return 0; fi
        fi
    done

    if command -v python3 >/dev/null 2>&1; then
        # 子模块路径在源码树与二进制包里都成立（二进制包是同目录同名的 .so）
        v="$(cd "$root" && python3 -c 'from lkCommon.commonIot.device_no import get_device_no; print(get_device_no())' 2>/dev/null || true)"
        v="$(printf '%s' "$v" | tr -d ' \t\r\n')"
        if printf '%s' "$v" | grep -qE '^[0-9]{15}$'; then printf '%s' "$v"; return 0; fi
    fi
    return 1
}

# 设备是否已激活（100 = connected）。**别用 `-f STATE dev show`**：`device show` 没有
# STATE 这个字段，nmcli 会直接报「无效字段」且无输出 → 判据恒假、明明起了热点却误报
# "热点未激活"。改用 -g GENERAL.STATE，取到形如 `100 (connected)`，只匹配前导数字：
# 数字在中文 locale 下也不变，后半截译文变不变都不影响判定。
dev_is_activated() { nmcli -g GENERAL.STATE dev show "$1" 2>/dev/null | grep -q '^100'; }

# ── NAT 规则探测 / iptables 后端修复 ──────────────────────────
# 用 PATH 上的 iptables 判定：NM 就是调它装规则，它看到的表才代表实际生效的规则。
nat_rule_present() { iptables -t nat -S 2>/dev/null | grep -q 'MASQUERADE'; }

switch_iptables_to_legacy() {
    [ -x /usr/sbin/iptables-legacy ] || return 1
    /usr/sbin/iptables-legacy -t nat -S >/dev/null 2>&1 || return 1
    update-alternatives --set iptables /usr/sbin/iptables-legacy >/dev/null 2>&1 || return 1
    if [ -x /usr/sbin/ip6tables-legacy ]; then
        update-alternatives --set ip6tables /usr/sbin/ip6tables-legacy >/dev/null 2>&1 || true
    fi
    return 0
}

print_status() {
    log_step "热点状态 ($CON_NAME / $IFACE)"
    if nmcli -t -f NAME con show | grep -qx -- "$CON_NAME"; then
        nmcli -f GENERAL.STATE,GENERAL.CONNECTION,IP4.ADDRESS,GENERAL.HWADDR dev show "$IFACE" 2>&1 | sed 's/^/  /'
        local k
        for k in 802-11-wireless.ssid 802-11-wireless.mode 802-11-wireless.band \
                 802-11-wireless.channel 802-11-wireless-security.key-mgmt 802-11-wireless-security.psk \
                 ipv4.method ipv4.addresses connection.autoconnect connection.autoconnect-priority; do
            printf '  %s = %s\n' "$k" "$(nmcli --show-secrets -g "$k" con show "$CON_NAME" 2>/dev/null)"
        done
    else
        log_warning "连接 $CON_NAME 不存在（热点未配置）"
    fi
    echo
    log_step "无线侧"
    iw dev "$IFACE" info 2>/dev/null | sed -n '1,9p' | sed 's/^/  /' || true
    echo
    log_step "出网（热点客户端走车机默认路由）"
    if nat_rule_present; then
        iptables -t nat -S 2>/dev/null | grep 'MASQUERADE' | sed 's/^/  /'
        log_success "NAT 规则在，客户端可出网"
    else
        log_warning "无 MASQUERADE 规则 → 客户端只能访问车机，上不了外网"
    fi
    ip route show default | sed 's/^/  /'
    echo
    log_step "已连客户端（DHCP 租约）"
    local lease="/var/lib/NetworkManager/dnsmasq-$IFACE.leases"
    if [ -s "$lease" ]; then sed 's/^/  /' < "$lease"; else echo "  (暂无客户端)"; fi
    echo
    log_step "现场 WiFi 上行（$STA_IFACE）"
    if ip link show "$STA_IFACE" >/dev/null 2>&1; then
        nmcli -f GENERAL.STATE,GENERAL.CONNECTION,IP4.ADDRESS dev show "$STA_IFACE" 2>&1 | sed 's/^/  /'
        local entry cname auto prio bssid
        for entry in "${STA_PROFILES[@]}"; do
            cname="$(find_sta_con_for_ssid "${entry%%|*}" || true)"
            if [ -z "$cname" ]; then
                printf '  内置 %-10s 未安装\n' "${entry%%|*}"
                continue
            fi
            auto="$(nmcli -g connection.autoconnect con show "$cname" 2>/dev/null || true)"
            prio="$(nmcli -g connection.autoconnect-priority con show "$cname" 2>/dev/null || true)"
            bssid="$(nmcli -g 802-11-wireless.bssid con show "$cname" 2>/dev/null | tr -d '\\' || true)"
            printf '  内置 %-10s %-22s autoconnect=%-3s 优先级=%-3s bssid=%s\n' \
                "${entry%%|*}" "$cname" "$auto" "$prio" "${bssid:-未钉}"
        done
    else
        log_warning "$STA_IFACE 不存在 → 热点期间连不了现场 WiFi（客户端出网只能走 LAN/4G）"
    fi
}

# ── AP+STA 并发：STA_IFACE 的创建与开机自建 ────────────────────
# 为什么要 unit：`iw dev wlan0 interface add wlan1 ...` 是一次性的，重启就没了；
# 没了 wlan1，现场 WiFi 的 NM 连接无处可落 → 车机退化成"只有热点、没有上行"的孤岛
# （现场踩过：现场 WiFi 的地址与外网一起消失，平台 MQTT 断，且两个有线口都没插线）。
# 排序取 **After=NetworkManager**（不是 Before）：不阻塞 NM 起热点，NM 会在
# wlan1 出现后按 autoconnect 自动把绑定它的连接拉起来。
sta_unit_content() {
    cat <<EOF
[Unit]
Description=sb: create $STA_IFACE station vif on $IFACE (AP and STA concurrently)
Documentation=file://$(cd "$(dirname "$0")" && pwd)/$(basename "$0")
After=NetworkManager.service
Wants=NetworkManager.service

[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=/bin/sh -c 'for i in \$(seq 1 60); do [ -e /sys/class/net/$IFACE ] && break; sleep 1; done; /usr/sbin/iw dev $STA_IFACE info >/dev/null 2>&1 || /usr/sbin/iw dev $IFACE interface add $STA_IFACE type managed'
ExecStop=-/usr/sbin/iw dev $STA_IFACE del

[Install]
WantedBy=multi-user.target
EOF
}

write_sta_unit() {
    local want
    want="$(sta_unit_content)"
    if [ -r "$STA_UNIT_PATH" ] && [ "$(cat "$STA_UNIT_PATH" 2>/dev/null || true)" = "$want" ]; then
        return 0
    fi
    printf '%s\n' "$want" > "$STA_UNIT_PATH"
    chmod 644 "$STA_UNIT_PATH"
    systemctl daemon-reload
    log_success "已写入 $STA_UNIT_PATH"
}

ensure_sta_vif() {
    log_step "现场 WiFi 上行（AP+STA 并发，$STA_IFACE）"
    if ! command -v iw >/dev/null 2>&1; then
        log_warning "缺 iw 命令，跳过 $STA_IFACE → 热点期间连不了现场 WiFi"
        return 0
    fi
    write_sta_unit
    if systemctl enable "$STA_UNIT" >/dev/null 2>&1; then
        log_info "已设为开机自建：$STA_UNIT"
    else
        log_warning "enable $STA_UNIT 失败，重启后 $STA_IFACE 不会自建"
    fi
    if ip link show "$STA_IFACE" >/dev/null 2>&1; then
        log_info "$STA_IFACE 已存在"
    elif iw dev "$IFACE" interface add "$STA_IFACE" type managed 2>/dev/null; then
        sleep 2
        log_success "已建 station 虚拟接口 $STA_IFACE"
    else
        log_warning "建不出 $STA_IFACE：本机无线驱动可能不支持 AP+STA 并发"
        log_warning "  热点不受影响；但热点期间连不了现场 WiFi（客户端出网只能走 LAN/4G）"
        return 0
    fi
    # 连接本身由 ensure_sta_connection 建/拉起，这里只负责把接口备好
}

# 找一个「已绑 STA_IFACE 且 SSID 相同」的现成连接名 → 复用（现场手工建的 xxx-STA 就是
# 这个形态），与 app/routes/wifi.py 的 _sta_connection_for 同一约定；没有则返回非 0。
# 复用是为了避免在 wlan1 上攒出一堆同 SSID 的 profile 互相抢（wifi.py 头部写明的坑）。
find_sta_con_for_ssid() {
    local want="$1" line name iface ssid
    while IFS= read -r line; do
        case "$line" in *:802-11-wireless) ;; *) continue ;; esac
        name="${line%:802-11-wireless}"
        [ -n "$name" ] || continue
        iface="$(nmcli -g connection.interface-name con show "$name" 2>/dev/null || true)"
        [ "$iface" = "$STA_IFACE" ] || continue
        ssid="$(nmcli -g 802-11-wireless.ssid con show "$name" 2>/dev/null || true)"
        if [ "$ssid" = "$want" ]; then printf '%s' "$name"; return 0; fi
    done < <(nmcli -t -f NAME,TYPE con show 2>/dev/null || true)
    return 1
}

# 当前 wlan1 上的激活连接名 / SSID（未激活为空）
active_sta_con() {
    nmcli -g GENERAL.CONNECTION dev show "$STA_IFACE" 2>/dev/null | head -1 || true
}
active_sta_ssid() {
    local c; c="$(active_sta_con)"
    [ -n "$c" ] && nmcli -g 802-11-wireless.ssid con show "$c" 2>/dev/null || true
}

# ── 扫描缓存 + 选 BSS：单射频下 STA 必须与热点同信道 ─────────────
# 见头部「STA 钉 BSSID」：优先要热点当前信道上的那个 BSSID（不动 AP、客户端不掉），
# 找不到再退最强的（调用方会把热点挪到它的信道）。输出 "BSSID CH"，扫不到返回 1。
# 一个进程内只扫一遍 —— 三套内置凭据要复用同一份结果，别扫三次。
# **关键（2026-12 现场）**：单射频芯片上扫描=把热点从信道切走，客户端必掉线。故热点
# **已激活**时不主动扫描（--rescan no，只读 NM 已有缓存）；NM 对 autoconnect 连接自己会
# 低频后台扫（约 2min），结果进缓存。但热点**未激活**（首次部署/开机初）时扫描是安全的，
# 必须主动扫一次拿到现场 WiFi（禾伦_5G）的真实信道，否则永远预判不到、热点建在默认 ch44、
# STA 连禾伦_5G(ch36/48) 跨信道被驱动拒（先有鸡先有蛋死锁）。显式 --force-rescan 恒扫。
STA_SCAN_CACHE=""
refresh_sta_scan() {
    ip link show "$STA_IFACE" >/dev/null 2>&1 || return 1
    local rescan="no"
    [ "$STA_SCAN_FORCE" = true ] && rescan="yes"
    if ! dev_is_activated "$IFACE"; then rescan="yes"; fi
    # nmcli terse（--escape no）每行：BSSID:SSID:CHAN:FREQ:SIGNAL
    STA_SCAN_CACHE="$(nmcli -t --escape no -f BSSID,SSID,CHAN,FREQ,SIGNAL dev wifi list ifname "$STA_IFACE" --rescan "$rescan" 2>/dev/null || true)"
    [ -n "$STA_SCAN_CACHE" ]
}

pick_sta_bss() {
    local ssid="${1:-$STA_SSID}" ap_ch
    [ -n "$ssid" ] || return 1
    [ -n "$STA_SCAN_CACHE" ] || refresh_sta_scan || return 1
    ap_ch="$(nmcli -g 802-11-wireless.channel con show "$CON_NAME" 2>/dev/null || true)"
    # BSSID 自带 6 个冒号，故从行尾倒着取字段（倒数第 3 段 = 信道）；
    # SSID 里即便有冒号也不会错位。
    printf '%s\n' "$STA_SCAN_CACHE" | awk -F: -v ssid="$ssid" -v apch="$ap_ch" '
        {
            n = NF
            ch = $(n - 2)
            sig = $n + 0
            s = $7
            for (i = 8; i <= n - 3; i++) s = s ":" $i
            if (s != ssid) next
            mac = $1 ":" $2 ":" $3 ":" $4 ":" $5 ":" $6
            if (apch != "" && ch == apch) { print mac, ch; exit }
            if (sig > best) { best = sig; bmac = mac; bch = ch }
        }
        END { if (bmac != "") print bmac, bch }
    '
}

# 三套内置里「当前在范围内、优先级最高」的 SSID（都扫不到返回 1）
pick_sta_target() {
    local entry ssid prio best="" best_prio=-1
    [ ${#STA_PROFILES[@]} -gt 0 ] || return 1
    refresh_sta_scan || return 1
    for entry in "${STA_PROFILES[@]}"; do
        ssid="${entry%%|*}"; prio="${entry##*|}"
        pick_sta_bss "$ssid" >/dev/null 2>&1 || continue
        if [ "$prio" -gt "$best_prio" ]; then best="$ssid"; best_prio="$prio"; fi
    done
    [ -n "$best" ] || return 1
    printf '%s' "$best"
}

# 把某条 STA 连接钉到指定 BSSID（与热点同信道）；已钉对则不动。
# 注意 nmcli -g 会把 BSSID 里的冒号转义成 `\:`，比较前先去掉反斜杠。
pin_sta_bss() {
    local con="$1" bssid="$2" cur
    [ -n "$con" ] && [ -n "$bssid" ] || return 0
    cur="$(nmcli -g 802-11-wireless.bssid con show "$con" 2>/dev/null | tr -d '\\' || true)"
    [ "$cur" = "$bssid" ] && return 0
    nmcli con mod "$con" 802-11-wireless.bssid "$bssid" >/dev/null || return 1
    log_info "上行 BSSID 钉定 $bssid（$con）"
}

# ── 现场 WiFi 上行连接：一键安装包内置多套凭据（绑定 STA_IFACE）───
# 内置 禾伦_5G / Ahl6666 / subei888，各建一条 NM 连接（autoconnect + 优先级 + metric=50），
# 车机一开机、wlan1 起来后 NM 按「在范围内 + 优先级」自动选一条出网，wlan0 照常发热点。
# 手动跑本脚本时：三套都建/更新好；未连上则挑范围内优先级最高的一套，钉 BSSID 并拉起。
ensure_sta_profile() {
    local ssid="$1" psk="$2" prio="$3" con="$4" changed=false cur
    _sta_cmp() {   # 与 AP 的 _cmp 同思路：不一致才改，避免每次重连
        cur="$(nmcli --show-secrets -g "$1" con show "$con" 2>/dev/null || true)"
        [ "$cur" = "$2" ] && return 0
        if ! nmcli con mod "$con" "$1" "$2" >/dev/null; then
            log_error "设置 $con $1=$2 失败"; return 1
        fi
        changed=true
    }
    # enums 在 nmcli -g 里可能带 "(disable)" 后缀，只比较首个 token
    _sta_cmp_head() {
        cur="$(nmcli --show-secrets -g "$1" con show "$con" 2>/dev/null | awk 'NR == 1 {print $1}' || true)"
        [ "$cur" = "$2" ] && return 0
        if ! nmcli con mod "$con" "$1" "$2" >/dev/null; then
            log_error "设置 $con $1=$2 失败"; return 1
        fi
        changed=true
    }
    # bgscan（背景漫游扫描）是纯优化项：老版 NM 的 802-11-wireless 无此属性
    # （nmcli 报"无效的属性 bgscan"，2026-12 在 rk3588s-ubuntu 实测），设不上
    # 不影响现场 WiFi 主功能。故尽力而为：设失败仅警告、不中断连接建立。
    _try_set_bgscan() {
        local cur
        cur="$(nmcli -g 802-11-wireless.bgscan con show "$con" 2>/dev/null || true)"
        [ "$cur" = "$STA_BGSCAN" ] && return 0
        if nmcli con mod "$con" 802-11-wireless.bgscan "$STA_BGSCAN" >/dev/null 2>&1; then
            changed=true
        else
            log_warning "本机 NM 不支持 bgscan（背景漫游优化），跳过（$con）"
        fi
        return 0
    }
    if ! nmcli -t -f NAME con show | grep -qx -- "$con"; then
        nmcli con add type wifi ifname "$STA_IFACE" con-name "$con" ssid "$ssid" \
            wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$psk" wifi-sec.psk-flags 0 \
            connection.interface-name "$STA_IFACE" connection.autoconnect yes \
            connection.autoconnect-priority "$prio" \
            connection.autoconnect-retries 0 802-11-wireless.powersave 2 \
            ipv4.route-metric "$STA_METRIC" >/dev/null \
            || { log_error "新建现场 WiFi 连接失败：$con"; return 1; }
        _try_set_bgscan "$con"
        log_success "已内置现场 WiFi：$con（SSID=$ssid 优先级=$prio）"
        STA_PROFILE_CHANGED=true
        return 0
    fi
    _sta_cmp 802-11-wireless.ssid "$ssid"
    _sta_cmp 802-11-wireless-security.key-mgmt "wpa-psk"
    _sta_cmp 802-11-wireless-security.psk "$psk"
    _sta_cmp 802-11-wireless-security.psk-flags "0"
    _sta_cmp connection.interface-name "$STA_IFACE"
    _sta_cmp connection.autoconnect "yes"
    _sta_cmp connection.autoconnect-priority "$prio"
    _sta_cmp connection.autoconnect-retries "0"
    _sta_cmp_head 802-11-wireless.powersave "2"
    _try_set_bgscan "$con"
    _sta_cmp ipv4.route-metric "$STA_METRIC"
    if [ "$changed" = true ]; then
        STA_PROFILE_CHANGED=true
        log_info "现场 WiFi 参数已更新：$con（SSID=$ssid 优先级=$prio）"
    fi
    return 0
}

ensure_sta_connection() {
    local entry ssid psk prio con target pick act act_metric
    STA_PROFILE_CHANGED=false
    if [ ${#STA_PROFILES[@]} -eq 0 ]; then
        log_info "未指定现场 WiFi SSID（--sta-ssid 留空），跳过默认 STA 连接"
        return 0
    fi
    if ! ip link show "$STA_IFACE" >/dev/null 2>&1; then
        log_warning "$STA_IFACE 不存在，无法建现场 WiFi 连接（共 ${#STA_PROFILES[@]} 套凭据）"
        return 0
    fi

    # 1) 三套 profile 全部建/更新（都不主动激活，交给 NM 按可用性+优先级选）
    for entry in "${STA_PROFILES[@]}"; do
        ssid="${entry%%|*}"; psk="${entry#*|}"; psk="${psk%%|*}"; prio="${entry##*|}"
        con="$(find_sta_con_for_ssid "$ssid" || printf '%s%s' "$STA_CON_PREFIX" "$ssid")"
        ensure_sta_profile "$ssid" "$psk" "$prio" "$con" || true
    done

    # 2) 已连上就不踢（每次 OTA 跑本脚本都不掐现场 WiFi）；只在运行时 metric 不是 50 时补一次
    if dev_is_activated "$STA_IFACE"; then
        if [ "$STA_PROFILE_CHANGED" = true ]; then
            log_info "无感应用新的 STA 稳定性参数（关闭省电/无限自动重连），不打断当前连接"
            nmcli device reapply "$STA_IFACE" >/dev/null 2>&1 || \
                log_warning "reapply 失败，参数将在下次连接时生效"
        fi
        act="$(active_sta_con)"
        act_metric="$(nmcli -g ipv4.route-metric con show "$act" 2>/dev/null || true)"
        if [ -n "$act_metric" ] && [ "$act_metric" != "$STA_METRIC" ]; then
            log_info "上行 metric $act_metric → $STA_METRIC，重激活一次 $act"
            nmcli con up "$act" >/dev/null 2>&1 || true
            sleep 2
        fi
        if dev_is_activated "$STA_IFACE"; then
            log_success "现场 WiFi 已连：$(active_sta_ssid)  地址 $(nmcli -g IP4.ADDRESS dev show "$STA_IFACE" 2>/dev/null | tr '\n' ' ')"
            return 0
        fi
    fi

    # 3) 未连上：挑「在范围内 + 优先级最高」的一套，钉到同信道 BSSID 再拉起
    if ! target="$(pick_sta_target 2>/dev/null)"; then
        log_info "当前扫不到内置的现场 WiFi（$(printf '%s ' "${STA_PROFILES[@]%%|*}")），NM 会在范围内时自动连"
        return 0
    fi
    con="$(find_sta_con_for_ssid "$target" || printf '%s%s' "$STA_CON_PREFIX" "$target")"
    if pick="$(pick_sta_bss "$target" 2>/dev/null)"; then
        pin_sta_bss "$con" "${pick%% *}" || log_warning "钉 BSSID 失败（${pick%% *}）"
    fi
    log_info "连接现场 WiFi（$target）..."
    if ! nmcli con up "$con" >/dev/null 2>&1; then
        log_warning "现场 WiFi 上线失败（$target 不在范围内或密码不对）→ NM 会在范围内时自动重试"
        return 0
    fi
    sleep 3
    if dev_is_activated "$STA_IFACE"; then
        log_success "现场 WiFi 已连：$(active_sta_ssid)  地址 $(nmcli -g IP4.ADDRESS dev show "$STA_IFACE" 2>/dev/null | tr '\n' ' ')"
    else
        log_info "现场 WiFi 尚未连上（$target），NM 会在范围内时自动连"
    fi
}

# ── 4G/USB 上行降级为兜底 ──────────────────────────────────────
# NM 按设备类型给默认 metric：USB 以太网（4G dongle 的 cdc_ether）归"以太网类"=100，
# 会把 WiFi(600) 压在下面 → 现场 WiFi 连着也上不了网（见头部「出网优先级」）。
# 这里把所有绑 usb*/wwan*/enx*/ppp* 网卡的 NM 连接 metric 统一调到 USB_METRIC：
# 现场 WiFi 在时它不参与选路，现场 WiFi 掉了它的路由自然顶上来兜底。
# 幂等：已是 USB_METRIC 就跳过；改完仅当该连接处于激活态才需重激活。
demote_usb_uplink() {
    local name iface cur nd changed
    while IFS= read -r name; do
        [ -n "$name" ] || continue
        iface="$(nmcli -g connection.interface-name con show "$name" 2>/dev/null || true)"
        case "$iface" in
            usb*|wwan*|enx*|ppp*) ;;
            *) continue ;;
        esac
        changed=false
        cur="$(nmcli -g ipv4.route-metric con show "$name" 2>/dev/null || true)"
        # STA_METRIC 说明它已被 failover 提升为主上行，不能再降回去（否则每 20s 来回切）
        if [ "$cur" != "$USB_METRIC" ] && [ "$cur" != "$STA_METRIC" ]; then
            if nmcli con mod "$name" ipv4.route-metric "$USB_METRIC" >/dev/null 2>&1; then
                log_info "4G/USB 上行 $iface（连接 $name）默认路由降为 metric=$USB_METRIC（仅兜底）"
                changed=true
            else
                log_warning "设置 $name 的 route-metric 失败（不影响热点与现场 WiFi）"
            fi
        fi
        # never-default 必须为 no：现场/镜像可能留成 yes（2026-11-10 在 903828216087565 实测
        # usb0 就是 yes），那样 DHCP 即便下发了网关，NM 也不会装默认路由 —— metric 再小、
        # 探测再通都兜不了底，且重启无效（配置持久在 nmconnection 里）。
        nd="$(nmcli -g ipv4.never-default con show "$name" 2>/dev/null || true)"
        case "$nd" in
            yes|是|true|1)
                if nmcli con mod "$name" ipv4.never-default no >/dev/null 2>&1; then
                    log_info "4G/USB 上行 $iface（连接 $name）取消 never-default，恢复兜底默认路由"
                    changed=true
                else
                    log_warning "取消 $name 的 never-default 失败（4G 无法兜底）"
                fi ;;
        esac
        if [ "$changed" = true ] && dev_is_activated "$iface"; then
            # 必须 down+up：已激活连接直接 `con up` 会被 NM 拒，新 metric/默认路由落不到运行时
            nmcli con down "$name" >/dev/null 2>&1 || true
            nmcli con up "$name" >/dev/null 2>&1 || true
        fi
    done < <(nmcli -t -f NAME con show 2>/dev/null || true)
    return 0
}

# ── 4G 自动拨号（移远 EC800K RNDIS 模组，quectel-CM）────────────────
# 原版假设 4G 已自拨号、usb0 有 IP，但 EC800K 是 RNDIS 模式必须 quectel-CM 拨号；
# 且联通卡 APN 是 3gnet、移动卡是 cmnet、电信卡是 ctnet，模块预置常配错（cmnet）导致拨不上。
# 故：读 IMSI 识别运营商 → 选 APN → 跑 quectel-CM 常驻拨号 → 拨通后写公共 DNS。
# 与热点/上行解耦，只做"让 usb0 有 IP"这一件事，demote_usb_uplink/failover 照常兜底。

# 从 ttyUSB* 里找一个能回 OK 的 AT 口（不依赖 socat，纯 echo + 后台 cat）
find_at_port() {
    local p out
    for p in /dev/ttyUSB1 /dev/ttyUSB2 /dev/ttyUSB3 /dev/ttyUSB0; do
        [ -e "$p" ] || continue
        fuser -k "$p" 2>/dev/null
        out="$( ( echo -e "AT\r" > "$p"; sleep 1 ) ; timeout 2 cat "$p" 2>/dev/null || true )"
        case "$out" in *OK*) echo "$p"; return 0 ;; esac
    done
    return 1
}

# 发一条 AT 命令并读回显（返回模块应答原文）
at_query() {
    local cmd="$1" port="$2" wait="${3:-1}" out
    ( echo -e "$cmd\r" > "$port" ) 
    out="$( timeout "$wait" cat "$port" 2>/dev/null || true )"
    printf '%s' "$out"
}

# 按 IMSI 前 5 位选 APN：46000/02/07=移动→cmnet，46001/06=联通→3gnet，46003/05/11=电信→ctnet
apn_for_imsi() {
    case "$1" in
        46000*|46002*|46007*) echo "cmnet" ;;
        46001*|46006*)        echo "3gnet" ;;
        46003*|46005*|46011*) echo "ctnet" ;;
        *)                     echo "" ;;
    esac
}

# 读 IMSI（15 位数字），读不到返回空
read_imsi() {
    local port="$1" out
    out="$( at_query "AT+CIMI" "$port" 2 )"
    printf '%s' "$out" | grep -oE "[0-9]{15}" | head -1
}

# 生成拨号脚本（内容内联，写到 DIAL_SCRIPT，零依赖 socat）
write_dial_script() {
    mkdir -p "$(dirname "$DIAL_SCRIPT")"
    cat > "$DIAL_SCRIPT" <<'DIAL_EOF'
#!/bin/bash
# sb-quectel-dial.sh — 移远 EC800K 4G 自动拨号（systemd 常驻，见 sb-quectel-dial.service）
set -u
QUECTEL_CM="/usr/local/bin/quectel-CM"
AT_PORTS="/dev/ttyUSB1 /dev/ttyUSB2 /dev/ttyUSB3 /dev/ttyUSB0"

find_at_port() {
    local p out
    for p in $AT_PORTS; do
        [ -e "$p" ] || continue
        fuser -k "$p" 2>/dev/null
        out="$( ( echo -e "AT\r" > "$p"; sleep 1 ) ; timeout 2 cat "$p" 2>/dev/null || true )"
        case "$out" in *OK*) echo "$p"; return 0 ;; esac
    done
    return 1
}

at_query() {
    local cmd="$1" port="$2" wait="${3:-1}" out
    ( echo -e "$cmd\r" > "$port" )
    out="$( timeout "$wait" cat "$port" 2>/dev/null || true )"
    printf '%s' "$out"
}

apn_for_imsi() {
    case "$1" in
        46000*|46002*|46007*) echo "cmnet" ;;
        46001*|46006*)        echo "3gnet" ;;
        46003*|46005*|46011*) echo "ctnet" ;;
        *)                     echo "" ;;
    esac
}

port="$(find_at_port)" || { echo "[dial] 找不到可用 AT 口，稍后重试"; exit 1; }
imsi="$(at_query "AT+CIMI" "$port" 2 | grep -oE "[0-9]{15}" | head -1)"
apn="$(apn_for_imsi "$imsi")"
if [ -n "$apn" ]; then
    echo "[dial] IMSI=$imsi -> APN=$apn"
    exec "$QUECTEL_CM" -s "$apn"
else
    echo "[dial] 未识别标准 IMSI($imsi)，用模块内已存 profile"
    exec "$QUECTEL_CM"
fi
DIAL_EOF
    chmod +x "$DIAL_SCRIPT"
    log_success "已写拨号脚本 $DIAL_SCRIPT"
}

# 生成 systemd 服务（常驻拨号，挂了自动重拨）
write_dial_unit() {
    cat > "$DIAL_UNIT_PATH" <<EOF
[Unit]
Description=Quectel EC800K 4G auto-dial (sb)
After=network.target NetworkManager.service

[Service]
Type=simple
ExecStartPre=/bin/sh -c 'until [ -e /dev/ttyUSB1 ] || [ -e /dev/ttyUSB2 ] || [ -e /dev/ttyUSB3 ] || [ -e /dev/ttyUSB0 ]; do sleep 2; done'
ExecStart=$DIAL_SCRIPT
Restart=always
RestartSec=5

[Install]
WantedBy=multi-user.target
EOF
    log_success "已写拨号服务 $DIAL_UNIT_PATH"
}

# 持久化公共 DNS（resolvconf 优先，回退直接写 /etc/resolv.conf），并立即生效
ensure_dns() {
    local head="/etc/resolvconf/resolv.conf.d/head" dns_line=""
    if [ -d "$(dirname "$head")" ]; then
        # 去掉 head 里旧的 nameserver 行，再追加本脚本的公共 DNS
        if [ -f "$head" ]; then
            sed -i '/^nameserver /d' "$head"
        fi
        printf 'nameserver 223.5.5.5\nnameserver 119.29.29.29\n' >> "$head"
        log_success "已写公共 DNS 到 $head（重启不丢）"
        # 立即刷到运行时 resolv.conf
        if command -v resolvconf >/dev/null 2>&1; then
            resolvconf -u >/dev/null 2>&1 || true
        fi
    else
        # 无 resolvconf 时直接写 /etc/resolv.conf（可能被 NM/resolved 覆盖，但至少立即生效）
        sed -i '/^nameserver /d' /etc/resolv.conf 2>/dev/null || true
        printf 'nameserver 223.5.5.5\nnameserver 119.29.29.29\n' >> /etc/resolv.conf
        log_success "已写公共 DNS 到 /etc/resolv.conf"
    fi
    # 兜底：无论如何立即生效
    if ! grep -q '^nameserver 223.5.5.5' /etc/resolv.conf 2>/dev/null; then
        sed -i '/^nameserver /d' /etc/resolv.conf 2>/dev/null || true
        printf 'nameserver 223.5.5.5\nnameserver 119.29.29.29\n' >> /etc/resolv.conf
    fi
}

# 安装 4G 拨号（独立 action --install-4g，也在 apply 里附带调用）
install_4g() {
    log_step "配置 4G 自动拨号（移远 EC800K）"
    # 先杀残留的 quectel-CM，避免抢串口导致新服务起不来
    pkill -f 'quectel-CM' 2>/dev/null || true
    sleep 1
    write_dial_script
    write_dial_unit
    ensure_dns
    systemctl daemon-reload 2>/dev/null || true
    systemctl enable "$DIAL_UNIT" >/dev/null 2>&1 || true
    systemctl restart "$DIAL_UNIT" 2>/dev/null || systemctl start "$DIAL_UNIT" 2>/dev/null || true
    sleep 5
    local st ip4
    st="$(systemctl is-active "$DIAL_UNIT" 2>/dev/null || echo 未运行)"
    log_info "拨号服务: $st"
    ip4="$(ip -o -4 addr show dev "$DIAL_USB_IFACE" 2>/dev/null | awk '{print $4}' | head -1)"
    if [ -n "$ip4" ]; then
        log_success "4G 已拨号，$DIAL_USB_IFACE = $ip4"
    else
        log_warning "$DIAL_USB_IFACE 暂未拿到 IP（可能无信号/卡未识别/APN 待确认，拨号服务会持续重试）"
        log_warning "  手动排查: sudo journalctl -u $DIAL_UNIT -n 30"
    fi
}

# 查看 4G 拨号状态（独立 action --4g-status）
print_4g_status() {
    echo "── 4G 拨号状态 ──"
    echo "拨号服务: $(systemctl is-active "$DIAL_UNIT" 2>/dev/null || echo 未安装)"
    echo "自启:     $(systemctl is-enabled "$DIAL_UNIT" 2>/dev/null || echo 未安装)"
    echo "拨号进程: $(pgrep -f quectel-CM >/dev/null 2>&1 && echo '运行中' || echo '未运行')"
    echo "usb0 IP:  $(ip -o -4 addr show dev "$DIAL_USB_IFACE" 2>/dev/null | awk '{print $4}' | head -1 || echo 无)"
    echo "默认路由: $(ip route show default 2>/dev/null | head -1 || echo 无)"
    echo "DNS:      $(grep '^nameserver' /etc/resolv.conf 2>/dev/null | tr '\n' ' ' || echo 无)"
}

# ── 出网探测自动切换：谁真能上网谁当主上行 ──────────────────────
# demote_usb_uplink 只做**静态**定序（现场 WiFi 50 / USB 700），能解「USB 以太网默认
# metric 100 反压 WiFi 600」。但静态优先级有死角：**接口在、却没网**它不会换路 —— 最典型
# 是没插 SIM 的 4G 棒：usb0 有网关、metric 也够小，系统照样把默认路由给它，可它出不了网
# （2026-10-12 在 198 号车、2026-10-13 现场车都栽在这）。Linux 选路只看 metric、不探测
# 连通性，所以补一个周期探测：谁通谁当主（都通时现场 WiFi 优先，与静态定序一致），
# 只在「期望主上行 ≠ 当前默认路由」时才动，避免每 20s 抖断。
# **另一类死角（2026-10-13 现场车实证）**：wlan1 关联着、NM 也报"已连接"，却**没有 IPv4**
# （DHCP 租约到期续约无人应答 → IPv4 被撤）⟹ wlan1 自然没有默认路由，Linux 悄悄退回别的
# 接口的默认路由（最典型是本该只通雷达/内网的静态网口，如 eth0 192.168.3.x 带网关）
# ⟹ 表现成「WiFi 连着却上不了网、界面出网方式显示有线」。探测本身救不了（无 IP 直接判
# 不通、维持现状），故补 ensure_sta_ipv4 主动重取租约（见下）。

# 绑接口探公网：任一目标有回包即算通（返回 0）。-I 走 SO_BINDTODEVICE 强制从该网卡出，
# 不受当前默认路由影响 —— 否则两条上行探的是同一条，区分不出来。
probe_iface() {
    local iface="$1" host
    ip link show "$iface" >/dev/null 2>&1 || return 1
    for host in $FAILOVER_HOSTS; do
        if ping -c "$FAILOVER_PING_COUNT" -W "$FAILOVER_PING_WAIT" -I "$iface" "$host" >/dev/null 2>&1; then
            return 0
        fi
    done
    return 1
}

# 质量探测：输出 "<丢包%> <平均RTT ms>"，探不到输出 "100 9999"。
# LC_ALL=C 固定 ping 输出格式（中文 locale 输出“数据包损失”，正则解析不到）。
probe_quality() {
    local iface="$1" host out loss rtt
    local best_loss=100 best_rtt=9999
    ip link show "$iface" >/dev/null 2>&1 || { echo "100 9999"; return 0; }
    for host in $FAILOVER_HOSTS; do
        out="$(LC_ALL=C ping -c "$FAILOVER_PING_COUNT" -W "$FAILOVER_PING_WAIT" -I "$iface" "$host" 2>/dev/null || true)"
        loss="$(printf '%s\n' "$out" | sed -n 's/.*, \([0-9][0-9]*\)% packet loss.*/\1/p' | head -1)"
        rtt="$(printf '%s\n' "$out" | sed -n 's/.*rtt min\/avg\/max\/mdev = [0-9.]*\/\([0-9.]*\)\/.*/\1/p' | head -1)"
        [ -n "$loss" ] || loss=100
        [ -n "$rtt" ] || rtt=9999
        rtt="${rtt%%.*}"
        case "$rtt" in ''|*[!0-9]*) rtt=9999 ;; esac
        if [ "$loss" -lt "$best_loss" ] || { [ "$loss" -eq "$best_loss" ] && [ "$rtt" -lt "$best_rtt" ]; }; then
            best_loss="$loss"; best_rtt="$rtt"
        fi
    done
    echo "$best_loss $best_rtt"
}

# a 是否比 b 明显更好：b 不通 → 是；丢包更低 → 是；丢包相同则 RTT 低 30% 以上才算。
# 30% 滞回用于避免质量小幅波动就来回切（每次切换都要 down+up，断 3~5s）。
quality_better() {
    local a_loss="$1" a_rtt="$2" b_loss="$3" b_rtt="$4"
    [ "$a_loss" -ge 100 ] && return 1
    [ "$b_loss" -ge 100 ] && return 0
    [ "$a_loss" -lt "$b_loss" ] && return 0
    [ "$a_loss" -gt "$b_loss" ] && return 1
    [ $((a_rtt * 10)) -lt $((b_rtt * 7)) ]
}

# 当前在用的 USB/4G 上行接口名（usb*/wwan*/enx*/ppp*，取第一个带 IPv4 的），没有则非 0
usb_uplink_iface() {
    local iface
    for iface in $(ls /sys/class/net 2>/dev/null); do
        case "$iface" in
            usb*|wwan*|enx*|ppp*) ;;
            *) continue ;;
        esac
        if ip -o -4 addr show dev "$iface" 2>/dev/null | grep -q 'inet '; then
            printf '%s' "$iface"; return 0
        fi
    done
    return 1
}

# 当前 IPv4 默认路由的出接口名（没有则空）
default_route_dev() {
    ip route show default 2>/dev/null | sed -nE 's/.*dev ([^ ]+).*/\1/p' | head -1
}

# 把绑某接口的 NM 连接的默认路由 metric 设为指定值；变了才改并重激活（让运行时路由跟上）。
# 重激活必须 down+up：对已激活连接直接 `con up` 会被 NM 拒（already active），metric
# 落不到运行时路由。失败只告警、不返回非 0（探测脚本不该因一次 mod 失败整段中止）。
set_iface_metric() {
    local iface="$1" metric="$2" con cur name
    con="$(nmcli -g GENERAL.CONNECTION dev show "$iface" 2>/dev/null | head -1 || true)"
    if [ -z "$con" ]; then
        while IFS= read -r name; do
            [ -n "$name" ] || continue
            if [ "$(nmcli -g connection.interface-name con show "$name" 2>/dev/null || true)" = "$iface" ]; then
                con="$name"; break
            fi
        done < <(nmcli -t -f NAME con show 2>/dev/null || true)
    fi
    [ -n "$con" ] || return 0
    cur="$(nmcli -g ipv4.route-metric con show "$con" 2>/dev/null || true)"
    [ "$cur" = "$metric" ] && return 0
    if ! nmcli con mod "$con" ipv4.route-metric "$metric" >/dev/null 2>&1; then
        log_warning "设置 $iface（连接 $con）metric=$metric 失败，跳过"
        return 0
    fi
    if dev_is_activated "$iface"; then
        nmcli con down "$con" >/dev/null 2>&1 || true
        nmcli con up "$con" >/dev/null 2>&1 || true
    fi
    return 0
}

# 单射频换信道必须重建 AP；dispatcher 与 BSSID 补钉可能同时到达，串行化避免并发
# down+up 把 AIC8800 命令队列再次打崩。拿不到锁说明另一次换信道正在进行，直接跳过。
restart_ap_after_channel_change() {
    dev_is_activated "$IFACE" || return 0
    (
        if command -v flock >/dev/null 2>&1; then
            exec 9>"$AP_RECONFIGURE_LOCK"
            flock -n 9 || {
                log_warning "另一次 AP 换信道正在进行，跳过重复重建"
                exit 0
            }
        fi
        nmcli con down "$CON_NAME" >/dev/null 2>&1 || true
        nmcli con up "$CON_NAME" >/dev/null 2>&1 || true
    )
}

# 现场 WiFi 上行「假在线」自愈：wlan1 关联着、NM 也报"已连接(100)"，却没有 IPv4。
# 不能第一次探测不到就 down+up：DHCP 首租/续租本来就可能持续十几秒，贸然断开会把
# 「慢」放大成「一直连断」。连续 N 次无 IP 先 reapply（不断开无线），更久才重连并有冷却。
ensure_sta_ipv4() {
    local iface="$STA_IFACE" con st streak now last
    local streak_file="$STA_HEALTH_STATE/no_ipv4_streak"
    local reapply_stamp="$STA_HEALTH_STATE/last_reapply"
    local reconnect_stamp="$STA_HEALTH_STATE/last_reconnect"
    ip link show "$iface" >/dev/null 2>&1 || return 0
    if ip -o -4 addr show dev "$iface" 2>/dev/null | grep -q 'inet '; then
        rm -f "$streak_file"   # 已有 IPv4，清空假在线计数
        return 0
    fi
    st="$(nmcli -g GENERAL.STATE dev show "$iface" 2>/dev/null | head -1 || true)"
    case "$st" in 100*) ;; *) return 0 ;; esac
    con="$(nmcli -g GENERAL.CONNECTION dev show "$iface" 2>/dev/null | head -1 || true)"
    [ -n "$con" ] && [ "$con" != "--" ] || return 0

    mkdir -p "$STA_HEALTH_STATE"
    streak="$(cat "$streak_file" 2>/dev/null || echo 0)"
    [ -n "$streak" ] || streak=0
    streak=$((streak + 1))
    printf '%s\n' "$streak" >"$streak_file"

    if [ "$streak" -lt "$STA_IPV4_REAPPLY_AFTER" ]; then
        return 0
    fi
    now="$(date +%s)"
    if [ "$streak" -lt "$STA_IPV4_RECONNECT_AFTER" ]; then
        last="$(cat "$reapply_stamp" 2>/dev/null || echo 0)"
        [ -n "$last" ] || last=0
        if [ "$((now - last))" -ge "$STA_IPV4_REAPPLY_COOLDOWN" ]; then
            printf '%s\n' "$now" >"$reapply_stamp"
            log_warning "现场 WiFi 上行 $iface 连续 $streak 次无 IPv4，先 reapply（不打断无线关联）"
            nmcli device reapply "$iface" >/dev/null 2>&1 || true
        fi
        return 0
    fi

    last="$(cat "$reconnect_stamp" 2>/dev/null || echo 0)"
    [ -n "$last" ] || last=0
    if [ "$((now - last))" -lt "$STA_IPV4_RECONNECT_COOLDOWN" ]; then
        log_warning "现场 WiFi 上行 $iface 仍无 IPv4，重连冷却中（$((STA_IPV4_RECONNECT_COOLDOWN - now + last))s）"
        return 0
    fi

    printf '%s\n' "$now" >"$reconnect_stamp"
    printf '0\n' >"$streak_file"
    log_warning "现场 WiFi 上行 $iface 连续 $streak 次无 IPv4，重连 $con 以恢复默认路由"
    nmcli con down "$con" >/dev/null 2>&1 || true
    nmcli con up "$con" ifname "$iface" >/dev/null 2>&1 || true
    return 0
}

# 钉住的 BSSID 消失（现场路由器换信道/BSSID，或换了现场 WiFi）时，NM 会在「找不到该 BSS」
# 上一直失败且不再自动重连 —— 钉得越死越连不上。这里按扫描结果重钉一次（带冷却，
# 别让 20s 的探测每次都扫）；新 BSS 与热点不同信道时先把热点挪过去（单射频必须同信道，
# 否则钉了也连不上）。三套内置凭据逐条看：命中范围内那套就处理，不在范围内的跳过。
repin_sta_bss_if_stale() {
    [ ${#STA_PROFILES[@]} -gt 0 ] || return 0
    ip link show "$STA_IFACE" >/dev/null 2>&1 || return 0
    dev_is_activated "$STA_IFACE" && return 0
    local entry ssid con cur pick bssid ch apch band stamp last now
    for entry in "${STA_PROFILES[@]}"; do
        ssid="${entry%%|*}"
        con="$(find_sta_con_for_ssid "$ssid")" || continue
        now="$(date +%s)"
        stamp="$STA_BSS_STATE/${con//[^A-Za-z0-9_.-]/_}.ts"
        if [ -f "$stamp" ]; then
            last="$(cat "$stamp" 2>/dev/null || true)"
            [ -n "$last" ] || last=0
            [ "$((now - last))" -lt "$STA_BSS_COOLDOWN" ] && return 0
        fi
        pick="$(pick_sta_bss "$ssid" 2>/dev/null)" || {
            # 扫不到（现场 WiFi 不在范围）：也写冷却戳，否则每次 20s 巡检都白扫一次
            # 单射频下每次扫描都打断热点，必须限频。
            mkdir -p "$STA_BSS_STATE"; echo "$now" > "$stamp"
            continue
        }
        bssid="${pick%% *}"; ch="${pick##* }"
        cur="$(nmcli -g 802-11-wireless.bssid con show "$con" 2>/dev/null | tr -d '\\' || true)"
        apch="$(nmcli -g 802-11-wireless.channel con show "$CON_NAME" 2>/dev/null || true)"
        if [ "$cur" = "$bssid" ] && { [ -z "$apch" ] || [ "$apch" = "$ch" ]; }; then
            return 0   # 钉得对、信道也一致 → 剩下交给 NM 自己重试
        fi
        mkdir -p "$STA_BSS_STATE"; echo "$now" > "$stamp"
        if [ -n "$apch" ] && [ "$apch" != "$ch" ]; then
            if [ "$ch" -lt 15 ]; then band="bg"; else band="a"; fi
            log_warning "热点信道 $apch → ch$ch（跟随将连的上行 BSS，单射频必须同信道）"
            nmcli con mod "$CON_NAME" 802-11-wireless.channel "$ch" 802-11-wireless.band "$band" >/dev/null 2>&1 || true
            restart_ap_after_channel_change
            sleep 3
        fi
        log_warning "现场 WiFi 上行未连上，重钉 BSSID：${cur:-未钉} → $bssid（$ssid ch$ch）"
        nmcli con mod "$con" 802-11-wireless.bssid "$bssid" >/dev/null 2>&1 || return 0
        nmcli con up "$con" >/dev/null 2>&1 || true
        return 0
    done
    return 0
}

# 出网偏好：auto=按质量自动选；wifi=固定现场 WiFi；4g=固定 4G。App 的切换按钮写这个文件。
get_uplink_pref() {
    local pref
    pref="$(cat "$UPLINK_PREF_FILE" 2>/dev/null | tr -d '[:space:]')"
    case "$pref" in wifi|4g) echo "$pref" ;; *) echo auto ;; esac
}

set_uplink_pref() {
    local mode="${1:-auto}"
    case "$mode" in auto|wifi|4g) ;; *)
        log_error "出网偏好只支持 auto / wifi / 4g（收到: $mode）"; return 1 ;;
    esac
    mkdir -p "$(dirname "$UPLINK_PREF_FILE")" 2>/dev/null || true
    echo "$mode" > "$UPLINK_PREF_FILE" || { log_error "写入 $UPLINK_PREF_FILE 失败"; return 1; }
    rm -f "$FAILOVER_FAIL_STATE"
    log_info "出网偏好已设为 $mode，立即生效"
    failover_once
    return 0
}

# 4G 连接必须 never-default=no，否则切过去也没有默认路由可提（现场遗留配置，实测踩过）。
# 只在本函数里纠偏；开机时 demote_usb_uplink 已统一处理过，这里兜的是运行中被改回的场景。
ensure_usb_default_route() {
    local iface="$1" con nd
    [ -n "$iface" ] || return 0
    con="$(nmcli -g GENERAL.CONNECTION dev show "$iface" 2>/dev/null | head -1 || true)"
    if [ -z "$con" ]; then
        while IFS= read -r nd; do
            [ -n "$nd" ] || continue
            if [ "$(nmcli -g connection.interface-name con show "$nd" 2>/dev/null || true)" = "$iface" ]; then
                con="$nd"; break
            fi
        done < <(nmcli -t -f NAME con show 2>/dev/null || true)
    fi
    [ -n "$con" ] || return 0
    nd="$(nmcli -g ipv4.never-default con show "$con" 2>/dev/null || true)"
    case "$nd" in
        yes|是|true|1)
            if nmcli con mod "$con" ipv4.never-default no >/dev/null 2>&1; then
                log_warning "4G 上行（$iface）为 never-default，已放开以恢复兜底"
                if dev_is_activated "$iface"; then
                    nmcli con down "$con" >/dev/null 2>&1 || true
                    nmcli con up "$con" >/dev/null 2>&1 || true
                fi
            fi ;;
    esac
    return 0
}

# 探测一次并按质量重排：丢包优先、其次 RTT；已选中的那条不被小幅波动换掉（30% 滞回）。
failover_once() {
    local wifi_iface="$STA_IFACE" usb_iface desired cur_dev fails pref
    # 每周期先做一次（幂等）：新车机/装好后才插卡的场景，usb0 连接是 NM 现场新建的，
    # 默认 metric 100 + never-default 都可能不对，靠这一步在 20s 内自动完成定序。
    demote_usb_uplink
    ensure_sta_ipv4
    repin_sta_bss_if_stale
    usb_iface="$(usb_uplink_iface 2>/dev/null || true)"
    cur_dev="$(default_route_dev)"

    local w_loss=100 w_rtt=9999 u_loss=100 u_rtt=9999
    if [ -n "$wifi_iface" ]; then read -r w_loss w_rtt <<< "$(probe_quality "$wifi_iface")"; fi
    if [ -n "$usb_iface" ];  then read -r u_loss u_rtt <<< "$(probe_quality "$usb_iface")";  fi

    if [ "$w_loss" -ge 100 ] && [ "$u_loss" -ge 100 ]; then
        log_info "两条上行都探不到外网，维持现状"
        return 0
    fi

    if [ "$w_loss" -ge 100 ]; then
        # WiFi 完全不通：连续 N 次确认才切，避免单次 3 包全丢就换源
        fails="$(cat "$FAILOVER_FAIL_STATE" 2>/dev/null || echo 0)"
        case "$fails" in ''|*[!0-9]*) fails=0 ;; esac
        fails=$((fails + 1))
        echo "$fails" > "$FAILOVER_FAIL_STATE" 2>/dev/null || true
        if [ "$fails" -lt "$FAILOVER_FAIL_THRESHOLD" ]; then
            log_info "现场 WiFi 第 $fails/$FAILOVER_FAIL_THRESHOLD 次不通，暂不切 4G（避免抖动）"
            return 0
        fi
        desired="$usb_iface"
    else
        rm -f "$FAILOVER_FAIL_STATE"
        pref="$(get_uplink_pref)"
        if [ "$u_loss" -ge 100 ]; then
            desired="$wifi_iface"
        elif [ "$pref" = "wifi" ]; then
            # 用户固定 WiFi：4G 再快也不切
            desired="$wifi_iface"
        elif [ "$pref" = "4g" ]; then
            # 用户固定 4G：WiFi 再好也不切
            desired="$usb_iface"
        elif [ "$cur_dev" = "$usb_iface" ]; then
            # 已在 4G：只有 WiFi 明显更好才回切
            if quality_better "$w_loss" "$w_rtt" "$u_loss" "$u_rtt"; then desired="$wifi_iface"; else desired="$usb_iface"; fi
        elif [ "$cur_dev" = "$wifi_iface" ]; then
            if quality_better "$u_loss" "$u_rtt" "$w_loss" "$w_rtt"; then desired="$usb_iface"; else desired="$wifi_iface"; fi
        else
            if quality_better "$w_loss" "$w_rtt" "$u_loss" "$u_rtt"; then desired="$wifi_iface"; else desired="$usb_iface"; fi
        fi
    fi

    if [ "$cur_dev" = "$desired" ]; then
        return 0   # 已经在走期望的这条，不动（避免抖断）
    fi

    log_warning "出网切换：${cur_dev:-无} → $desired（wifi ${w_loss}%/${w_rtt}ms，usb ${u_loss}%/${u_rtt}ms）"
    # 先降败者、再升胜者：胜者最后被重激活、路由最新，稳拿默认路由
    if [ "$desired" = "$wifi_iface" ]; then
        [ -n "$usb_iface" ] && set_iface_metric "$usb_iface" "$USB_METRIC"
        set_iface_metric "$wifi_iface" "$STA_METRIC"
    else
        [ -n "$wifi_iface" ] && set_iface_metric "$wifi_iface" "$USB_METRIC"
        ensure_usb_default_route "$usb_iface"
        set_iface_metric "$usb_iface" "$STA_METRIC"
    fi
    return 0
}

# 探测切换的 systemd 单元：timer 周期拉起 oneshot，每次跑一遍 failover_once
failover_service_content() {
    cat <<EOF
[Unit]
Description=sb: probe uplinks and promote the one with real internet
Documentation=file://$SELF_PATH
After=NetworkManager.service
Wants=NetworkManager.service

[Service]
Type=oneshot
ExecStart=/bin/bash $SELF_PATH --failover-once
EOF
}

failover_timer_content() {
    cat <<EOF
[Unit]
Description=sb: uplink failover probe every ${FAILOVER_INTERVAL}s

[Timer]
OnBootSec=${FAILOVER_INTERVAL}s
OnUnitActiveSec=${FAILOVER_INTERVAL}s
AccuracySec=1s
Unit=$FAILOVER_UNIT

[Install]
WantedBy=timers.target
EOF
}

# 写并启用探测切换的 service+timer（幂等：内容一致不重写，避免每次无谓 daemon-reload）
write_failover_units() {
    log_step "出网探测自动切换（$FAILOVER_TIMER）"
    local want
    want="$(failover_service_content)"
    if [ ! -r "$FAILOVER_UNIT_PATH" ] || [ "$(cat "$FAILOVER_UNIT_PATH" 2>/dev/null || true)" != "$want" ]; then
        printf '%s\n' "$want" > "$FAILOVER_UNIT_PATH"
        chmod 644 "$FAILOVER_UNIT_PATH"
    fi
    want="$(failover_timer_content)"
    if [ ! -r "$FAILOVER_TIMER_PATH" ] || [ "$(cat "$FAILOVER_TIMER_PATH" 2>/dev/null || true)" != "$want" ]; then
        printf '%s\n' "$want" > "$FAILOVER_TIMER_PATH"
        chmod 644 "$FAILOVER_TIMER_PATH"
    fi
    systemctl daemon-reload
    if systemctl enable --now "$FAILOVER_TIMER" >/dev/null 2>&1; then
        log_success "已启用：每 ${FAILOVER_INTERVAL}s 探测一次，谁真能上网谁当主上行"
    else
        log_warning "启用 $FAILOVER_TIMER 失败（不影响热点与现场 WiFi）"
    fi
}

print_failover_status() {
    log_step "出网探测自动切换"
    local usb_iface wifi_state usb_state wifi_ip4
    usb_iface="$(usb_uplink_iface 2>/dev/null || true)"
    if [ -n "$STA_IFACE" ] && probe_iface "$STA_IFACE"; then wifi_state="通"; else wifi_state="不通"; fi
    if [ -n "$usb_iface" ] && probe_iface "$usb_iface"; then usb_state="通"; else usb_state="不通"; fi
    if ip -o -4 addr show dev "$STA_IFACE" 2>/dev/null | grep -q 'inet '; then wifi_ip4="有"; else wifi_ip4="无"; fi
    log_info "现场 WiFi 上行（$STA_IFACE）: $wifi_state（IPv4: $wifi_ip4）"
    log_info "USB/4G 上行（${usb_iface:-无}）: $usb_state"
    log_info "当前默认路由: $(default_route_dev)"
    log_info "timer: $(systemctl is-active "$FAILOVER_TIMER" 2>/dev/null || echo 未运行) / $(systemctl is-enabled "$FAILOVER_TIMER" 2>/dev/null || echo 未启用)"
}

# ── AP 信道自动跟随上行 STA ────────────────────────────────────
# wlan0(AP) 与 wlan1(STA) 是同一颗单射频芯片（wiphy 0），单 radio 下跨信道只能时分切换，
# 客户端关联后会迅速丢包/掉线（实测：AP ch6 / STA ch7 → 客户端 ping 20/20 全丢；
# 对齐 ch7 → 丢包 3%）。故未显式 --band/--channel 时让热点信道跟随上行；上行未连接
# 则保持当前 AP 配置不动（别用默认值把已对的信道改回去）。
follow_sta_channel() {
    # 单射频硬约束：AP 与 STA 必须同信道，否则客户端搜不到/连不稳。故只要 wlan1 已关联到
    # 某个信道（无论是否显式传过 --band/--channel），热点都必须跟随它 —— 否则热点带着旧信道，
    # STA 一连上就跨信道、热点被打断（「连禾伦_5G 时分不出热点」正是这个坑）。
    # 显式 --band/--channel 仅作为「wlan1 未关联 / 现场无 WiFi」时的初始兜底信道。
    local info freq ch cb cc
    info="$(iw dev "$STA_IFACE" info 2>/dev/null || true)"
    freq="$(printf '%s\n' "$info" | sed -nE 's/.*channel [0-9]+ \(([0-9]+) MHz.*/\1/p' | head -1)"
    ch="$(printf '%s\n' "$info" | sed -nE 's/.*channel ([0-9]+) \(.*/\1/p' | head -1)"
    if [ -n "$freq" ] && [ "$freq" != "0" ] && [ -n "$ch" ]; then
        if [ "$freq" -lt 2500 ]; then BAND="bg"; else BAND="a"; fi
        CHANNEL="$ch"
        log_info "热点信道跟随上行 $STA_IFACE：$BAND / ch$CHANNEL（${freq}MHz）"
        return 0
    fi
    # wlan1 未关联：优先按「将连的现场 WiFi（禾伦_5G 等）」预判信道，连上后热点即同信道，
    # 不必等 dispatcher 事后纠正（避免 STA 上线的瞬间把热点打掉）。
    local tssid pick
    if tssid="$(pick_sta_target 2>/dev/null)" && pick="$(pick_sta_bss "$tssid" 2>/dev/null)"; then
        CHANNEL="${pick##* }"
        if [ "$CHANNEL" -lt 15 ]; then BAND="bg"; else BAND="a"; fi
        log_info "上行 $STA_IFACE 未连接 → 热点按将连的 $tssid 取信道 $BAND / ch$CHANNEL"
        return 0
    fi
    # 无现场 WiFi：保持显式指定（或默认 a/44）；但若现连接里已有有效 band/channel（上次已
    # 对齐过），回填它。channel=0/空是坏值（不发 beacon、搜不到 SSID），绝不回填。
    cb="$(nmcli -g 802-11-wireless.band con show "$CON_NAME" 2>/dev/null || true)"
    cc="$(nmcli -g 802-11-wireless.channel con show "$CON_NAME" 2>/dev/null || true)"
    [ -n "$cb" ] && [ "$cb" != "0" ] && BAND="$cb"
    case "$cc" in ''|0) ;; *) CHANNEL="$cc" ;; esac
    log_info "上行 $STA_IFACE 未连接且无现场 WiFi → 热点保持 $BAND / ch$CHANNEL"
    return 0
}

# 把已存在的 sb-ap 连接的信道对齐到 follow_sta_channel 刚算出的 BAND/CHANNEL。
# 必须在 ensure_sta_connection（连禾伦_5G）之前调用：单射频下 STA 关联前热点必须已在其
# 目标信道，否则跨信道关联被驱动拒（CTRL-EVENT-ASSOC-REJECT 全零 BSSID，先有鸡先有蛋）。
# 热点未激活时只改配置（后面 apply 主体会激活）；已激活才 down+up 重建。
prealign_ap_channel() {
    nmcli -t -f NAME con show 2>/dev/null | grep -qx -- "$CON_NAME" || return 0
    local cb cc
    cb="$(nmcli -g 802-11-wireless.band con show "$CON_NAME" 2>/dev/null || true)"
    cc="$(nmcli -g 802-11-wireless.channel con show "$CON_NAME" 2>/dev/null || true)"
    [ "$cb" = "$BAND" ] && [ "$cc" = "$CHANNEL" ] && return 0
    if ! nmcli con mod "$CON_NAME" 802-11-wireless.channel "$CHANNEL" 802-11-wireless.band "$BAND" >/dev/null 2>&1; then
        log_warning "预对齐热点信道失败（$BAND / ch$CHANNEL），交给后面 apply 主体重试"
        return 0
    fi
    log_info "已把热点 $CON_NAME 信道预对齐到 $BAND / ch$CHANNEL（连 STA 前）"
    if dev_is_activated "$IFACE"; then
        restart_ap_after_channel_change
        sleep 3
    fi
    return 0
}

# ── 上行变化时自动对齐热点信道（NM dispatcher）────────────────
# follow_sta_channel 只在跑本脚本时对齐一次；而车机平时不跑脚本：开机 NM 自动拉起
# wlan1 与 sb-ap，App 里切换现场 WiFi 也仅走 nmcli → AP 信道会停在旧值，又跨信道掉线。
# 故装一个 NM dispatcher：wlan1 每次连上/换网，就按它的信道把 sb-ap 对齐（不一致才动；
# 热点已激活才重激活，且放后台，避免阻塞 NM 的事件循环）。
ap_follow_dispatcher_content() {
    cat <<'EOF'
#!/bin/bash
# sb: 上行 wlan1 变化时把热点 sb-ap 的信道对齐到上行（单射频 AP+STA 必须同信道）。
# 由 deploy/net_ap.sh 安装，勿手改。
IFACE="$1"; ACTION="$2"
[ "$IFACE" = "wlan1" ] || exit 0
case "$ACTION" in up|dhcp4-change|connectivity-change) ;; *) exit 0 ;; esac
command -v iw >/dev/null 2>&1 || exit 0
info="$(iw dev wlan1 info 2>/dev/null || true)"
freq="$(printf '%s\n' "$info" | sed -nE 's/.*channel [0-9]+ \(([0-9]+) MHz.*/\1/p' | head -1)"
ch="$(printf '%s\n' "$info" | sed -nE 's/.*channel ([0-9]+) \(.*/\1/p' | head -1)"
if [ -z "$freq" ] || [ -z "$ch" ] || [ "$freq" = "0" ]; then exit 0; fi
if [ "$freq" -lt 2500 ]; then band=bg; else band=a; fi
cur_band="$(nmcli -g 802-11-wireless.band con show sb-ap 2>/dev/null || true)"
cur_ch="$(nmcli -g 802-11-wireless.channel con show sb-ap 2>/dev/null || true)"
[ "$cur_band" = "$band" ] && [ "$cur_ch" = "$ch" ] && exit 0
nmcli con mod sb-ap 802-11-wireless.channel "$ch" 802-11-wireless.band "$band" >/dev/null 2>&1 || exit 0
logger -t sb-ap-follow "热点信道对齐到上行 wlan1：$band / ch$ch"
# 热点已激活才重激活（关着时不擅自打开）；后台执行，别阻塞 NM。
# up / dhcp4-change / connectivity-change 可能在短时间内连发，用 flock 合并重建；
# 拿到锁后再核对一次配置，避免用已经被下一条事件覆盖的旧信道拆 AP。
if nmcli -g GENERAL.STATE dev show wlan0 2>/dev/null | grep -q '^100'; then
    (
        if command -v flock >/dev/null 2>&1; then
            exec 9>/run/sb-ap-reconfigure.lock
            flock -n 9 || exit 0
        fi
        obs_band="$(nmcli -g 802-11-wireless.band con show sb-ap 2>/dev/null || true)"
        obs_ch="$(nmcli -g 802-11-wireless.channel con show sb-ap 2>/dev/null || true)"
        [ "$obs_band" = "$band" ] && [ "$obs_ch" = "$ch" ] || exit 0
        nmcli con down sb-ap >/dev/null 2>&1 || true
        nmcli con up sb-ap >/dev/null 2>&1 || logger -t sb-ap-follow "热点重建到 ch$ch 失败，交给看门狗"
    ) >/dev/null 2>&1 &
fi
exit 0
EOF
}

write_ap_follow_dispatcher() {
    [ -d "$DISPATCHER_DIR" ] || return 0
    local path="$DISPATCHER_DIR/90-$AP_FOLLOW_DISPATCHER" want
    want="$(ap_follow_dispatcher_content)"
    if [ -r "$path" ] && [ "$(cat "$path" 2>/dev/null || true)" = "$want" ]; then
        return 0
    fi
    printf '%s\n' "$want" > "$path"
    chmod 755 "$path"   # NM 要求 dispatcher 可执行、root 拥有、group/other 不可写
    log_success "已写入 $path（上行变化时自动对齐热点信道）"
}

# ── AP 射频挂死看门狗 ─────────────────────────────────────────
# 背景见头部「AP 射频挂死看门狗」：单射频下跟随信道要对 sb-ap 做 down+up，偶发触发
# AIC8800 固件命令队列崩溃，之后整颗射频废掉（热点搜不到、上行也断），只能整机复位。
# 本看门狗周期巡检，确诊后重载 AIC8800 驱动把芯片复位；仍无效则兜底整机复位。
#
# 确诊判据（都满足才算挂死，避免误伤「热点本就关着 / 正在上线」）：
#   * 热点本应在线：$CON_NAME 存在且 connection.autoconnect=yes；
#   * $IFACE 未激活，且「dmesg 出现固件挂死签名 `Failed to start AP`」或「连续
#     WATCHDOG_DOWN_STREAK 次巡检仍未激活」。
# 关键坑：只重载驱动不够 —— vif 由驱动创建，重载后 wlan1 不会自动回来（sb-wlan-sta.service
# 是 oneshot/RemainAfterExit，不会再跑），故自愈里必须显式重建 wlan1 再拉起热点。
ap_watchdog_probe_kernel_wedged() {
    # AIC8800 固件命令队列崩溃后，驱动每次重建 AP 都打这条；正常运行时不会出现
    dmesg 2>/dev/null | tail -n 80 | grep -q 'Failed to start AP'
}

# 卸载并重载 AIC8800 驱动栈（等价于把芯片复位一次），随后重建 wlan1。
# 顺序照 wifibt-init.sh：卸载 fdrv → btlpm → bsp（bsp 被前两者引用，必须最后卸），
# 重载 bsp → fdrv；本机 .ko 直接放在 /lib/modules（非 <release>/ 标准布局），故用 insmod 全路径。
reload_aic_driver() {
    local dir="$WATCHDOG_MODULE_DIR" m
    log_info "卸载 AIC8800 驱动（fdrv → btlpm → bsp）..."
    for m in aic8800_fdrv aic8800_btlpm aic8800_bsp; do
        lsmod | grep -qw "$m" || continue
        rmmod "$m" 2>/dev/null || log_warning "rmmod $m 失败（继续）"
    done
    sleep 2
    log_info "重载 AIC8800 驱动（bsp → fdrv）..."
    for m in aic8800_bsp aic8800_fdrv; do
        if [ -f "$dir/$m.ko" ]; then
            insmod "$dir/$m.ko" 2>/dev/null || log_warning "insmod $m.ko 失败"
        else
            log_warning "找不到 $dir/$m.ko，跳过 insmod $m"
        fi
        sleep 1
    done
    # 蓝牙 best-effort 恢复（不影响热点；失败只告警）
    if [ -x /usr/bin/wifibt-init.sh ]; then
        /usr/bin/wifibt-init.sh start_bt >/dev/null 2>&1 || true
    fi
    # 驱动重载会连带 wlan1 消失；等 wlan0 回来后显式重建 wlan1（否则现场 WiFi 上行回不来）
    local i
    for i in $(seq 1 30); do
        [ -e "/sys/class/net/$IFACE" ] && break
        sleep 1
    done
    if ! ip link show "$STA_IFACE" >/dev/null 2>&1; then
        command -v iw >/dev/null 2>&1 && iw dev "$IFACE" interface add "$STA_IFACE" type managed 2>/dev/null || true
        sleep 2
    fi
}

# 自愈一次：重载驱动 → 拉起热点 → 校验；仍失败则计入连续失败并按需升级为整机复位
ap_watchdog_recover() {
    log_warning "确诊 AP 射频挂死（$IFACE）→ 重载 AIC8800 驱动自愈"
    reload_aic_driver
    sleep 3
    if ! dev_is_activated "$IFACE"; then
        nmcli con up "$CON_NAME" >/dev/null 2>&1 || true
        sleep 3
    fi
    if dev_is_activated "$IFACE"; then
        log_success "自愈成功：热点已恢复（$IFACE 激活），wlan1/上行由 NM 自动拉起"
        rm -f "$WATCHDOG_STATE_DIR/down_streak" "$WATCHDOG_STATE_DIR/fail_streak"
        return 0
    fi
    log_error "重载驱动后热点仍未恢复"
    local n
    n="$(cat "$WATCHDOG_STATE_DIR/fail_streak" 2>/dev/null || echo 0)"
    n=$((n + 1))
    printf '%s\n' "$n" > "$WATCHDOG_STATE_DIR/fail_streak"
    ap_watchdog_maybe_reboot "$n"
}

# 自愈连续失败到阈值 → 整机复位兜底（带最小间隔，防重启循环；可被 WATCHDOG_REBOOT_ENABLED 关掉）
ap_watchdog_maybe_reboot() {
    local n="${1:-0}" now last min
    if [ "$WATCHDOG_REBOOT_ENABLED" != true ]; then
        log_error "已禁用自动复位（WATCHDOG_REBOOT_ENABLED=false），等待人工处理"
        return 0
    fi
    [ "$n" -ge "$WATCHDOG_RELOAD_MAX" ] || return 0
    now="$(date +%s)"
    last="$(cat "$WATCHDOG_REBOOT_STAMP" 2>/dev/null || echo 0)"
    min="$WATCHDOG_REBOOT_MIN_INTERVAL"
    if [ "$((now - last))" -lt "$min" ]; then
        log_error "距上次自动复位不足 $((min / 60))min，暂不重复复位（防重启循环）"
        return 0
    fi
    mkdir -p "$(dirname "$WATCHDOG_REBOOT_STAMP")"
    printf '%s\n' "$now" > "$WATCHDOG_REBOOT_STAMP"
    log_error "驱动重载连续 $n 次无效 → 整机复位以恢复无线（记录 $WATCHDOG_REBOOT_STAMP）"
    sync
    systemctl reboot 2>/dev/null || /sbin/reboot
}

# 巡检一次（幂等，供 systemd timer 每 WATCHDOG_INTERVAL 秒回调）
ap_watchdog_once() {
    mkdir -p "$WATCHDOG_STATE_DIR"
    local down_file="$WATCHDOG_STATE_DIR/down_streak" cool_file="$WATCHDOG_STATE_DIR/last_recover"

    # 只在「热点本应在」时兜底：连接存在且 autoconnect=yes（--off 会把 autoconnect 置 no）
    if ! nmcli -t -f NAME con show 2>/dev/null | grep -qx -- "$CON_NAME"; then
        rm -f "$down_file"; return 0
    fi
    if [ "$(nmcli -g connection.autoconnect con show "$CON_NAME" 2>/dev/null || true)" != "yes" ]; then
        rm -f "$down_file"; return 0
    fi
    if dev_is_activated "$IFACE"; then
        rm -f "$down_file"; return 0
    fi

    # 该在线却不在线：累计连续次数
    local streak
    streak="$(cat "$down_file" 2>/dev/null || echo 0)"
    streak=$((streak + 1))
    printf '%s\n' "$streak" > "$down_file"

    # 确诊：dmesg 有固件挂死签名，或长时间起不来
    local wedged=false
    if ap_watchdog_probe_kernel_wedged; then wedged=true; fi
    if [ "$wedged" = false ] && [ "$streak" -lt "$WATCHDOG_DOWN_STREAK" ]; then
        return 0
    fi

    # 冷却：同一次挂死不反复重载（重载会短暂断开，需时间观察结果）
    local now last
    now="$(date +%s)"
    last="$(cat "$cool_file" 2>/dev/null || echo 0)"
    if [ "$((now - last))" -lt "$WATCHDOG_COOLDOWN" ]; then
        return 0
    fi
    printf '%s\n' "$now" > "$cool_file"

    if [ "$wedged" = true ]; then
        log_warning "dmesg 出现固件挂死签名 'Failed to start AP'（连续未激活 $streak 次）"
    fi
    ap_watchdog_recover
}

ap_watchdog_service_content() {
    cat <<EOF
[Unit]
Description=sb: AP radio watchdog - self-heal AIC8800 firmware hang
Documentation=file://$SELF_PATH
After=NetworkManager.service
Wants=NetworkManager.service

[Service]
Type=oneshot
ExecStart=/bin/bash $SELF_PATH --ap-watchdog-once
EOF
}

ap_watchdog_timer_content() {
    cat <<EOF
[Unit]
Description=sb: AP radio watchdog every ${WATCHDOG_INTERVAL}s

[Timer]
OnBootSec=${WATCHDOG_INTERVAL}s
OnUnitActiveSec=${WATCHDOG_INTERVAL}s
AccuracySec=1s
Unit=$AP_WATCHDOG_UNIT

[Install]
WantedBy=timers.target
EOF
}

# 写并启用看门狗 service+timer（幂等：内容一致不重写）
write_ap_watchdog_units() {
    log_step "AP 射频挂死看门狗（$AP_WATCHDOG_TIMER）"
    local want
    want="$(ap_watchdog_service_content)"
    if [ ! -r "$AP_WATCHDOG_UNIT_PATH" ] || [ "$(cat "$AP_WATCHDOG_UNIT_PATH" 2>/dev/null || true)" != "$want" ]; then
        printf '%s\n' "$want" > "$AP_WATCHDOG_UNIT_PATH"
        chmod 644 "$AP_WATCHDOG_UNIT_PATH"
    fi
    want="$(ap_watchdog_timer_content)"
    if [ ! -r "$AP_WATCHDOG_TIMER_PATH" ] || [ "$(cat "$AP_WATCHDOG_TIMER_PATH" 2>/dev/null || true)" != "$want" ]; then
        printf '%s\n' "$want" > "$AP_WATCHDOG_TIMER_PATH"
        chmod 644 "$AP_WATCHDOG_TIMER_PATH"
    fi
    systemctl daemon-reload
    if systemctl enable --now "$AP_WATCHDOG_TIMER" >/dev/null 2>&1; then
        log_success "已启用：每 ${WATCHDOG_INTERVAL}s 巡检，射频挂死自动重载驱动自愈"
    else
        log_warning "启用 $AP_WATCHDOG_TIMER 失败（不影响热点与现场 WiFi）"
    fi
}

# --off 时停用看门狗（热点主动关掉不应触发自愈）
disable_ap_watchdog() {
    systemctl disable --now "$AP_WATCHDOG_TIMER" >/dev/null 2>&1 || true
    rm -rf "$WATCHDOG_STATE_DIR" 2>/dev/null || true
}

print_ap_watchdog_status() {
    log_step "AP 射频挂死看门狗"
    log_info "timer: $(systemctl is-active "$AP_WATCHDOG_TIMER" 2>/dev/null || echo 未运行) / $(systemctl is-enabled "$AP_WATCHDOG_TIMER" 2>/dev/null || echo 未启用)"
    log_info "热点 $IFACE 状态: $(nmcli -g GENERAL.STATE dev show "$IFACE" 2>/dev/null | head -1 || echo 未知)"
    if ap_watchdog_probe_kernel_wedged; then
        log_warning "dmesg 近端存在固件挂死签名 'Failed to start AP'"
    else
        log_success "dmesg 无固件挂死签名"
    fi
    log_info "连续未激活计数: $(cat "$WATCHDOG_STATE_DIR/down_streak" 2>/dev/null || echo 0)   自愈连续失败: $(cat "$WATCHDOG_STATE_DIR/fail_streak" 2>/dev/null || echo 0)"
    log_info "自动整机复位: $WATCHDOG_REBOOT_ENABLED（连续 $WATCHDOG_RELOAD_MAX 次自愈无效后，间隔 ≥ $((WATCHDOG_REBOOT_MIN_INTERVAL / 60))min）"
    log_info "驱动重载目录: $WATCHDOG_MODULE_DIR（aic8800_bsp.ko / aic8800_fdrv.ko）"
}

apply_ap() {
    if ! ip link show "$IFACE" >/dev/null 2>&1; then
        log_error "网卡不存在: $IFACE"
        exit 1
    fi
    if [ -z "$SSID" ]; then
        if ! DEVICE_NO="$(resolve_device_no)"; then
            log_error "取不到 15 位硬件设备编号（device_no）"
            log_error "  显式指定其一: --no=901234567890123  或  --ssid=hl_xxx"
            exit 1
        fi
        SSID="hl_${DEVICE_NO}"
    fi
    [ "${#SSID}" -le 32 ] || { log_error "SSID 超过 32 字符: $SSID"; exit 1; }
    [ "${#PSK}" -ge 8 ] && [ "${#PSK}" -le 63 ] || { log_error "密码需 8-63 位: $PSK"; exit 1; }

    # 单射频同信道的正确时序：先定热点信道（热点未激活时主动扫预判禾伦_5G），把已存在的
    # 热点对齐到该信道，最后再连 STA —— 顺序不能反。否则 STA 连之前热点还停在旧信道（如
    # 默认 ch44）、禾伦_5G 在 ch36/48，跨信道关联被驱动拒（先有鸡先有蛋死锁）。
    ensure_sta_vif
    follow_sta_channel
    prealign_ap_channel
    ensure_sta_connection
    demote_usb_uplink
    # 装好探测器并立刻探一次：静态 metric 解决不了「接口在、却没网」，靠它把主上行拉回真能上网的那条
    write_failover_units
    failover_once
    write_ap_follow_dispatcher
    # 装 AP 射频挂死看门狗：单射频 down+up 换信道偶发崩固件，靠它自动复位射频（见 ap_watchdog_once）
    write_ap_watchdog_units
    # 附带装 4G 自动拨号（独立职责，见 install_4g）：让 EC800K 的 usb0 有 IP，兜底上行才真正可用
    install_4g

    log_step "配置热点"
    log_info "SSID = $SSID   密码 = $PSK   网段 = $AP_ADDR   信道 = $BAND/$CHANNEL"

    local changed=false cur
    _cmp() {   # $1=字段 $2=期望值；不一致才改，避免每次执行都把热点断开重连
        cur="$(nmcli --show-secrets -g "$1" con show "$CON_NAME" 2>/dev/null || true)"
        [ "$cur" = "$2" ] && return 0
        # mod 失败必须冒出来：写成 `|| { ...; changed=true; }` 会把 nmcli 的报错吞成成功，
        # 结果"改配置失败"却被后文判成 SUCCESS（现场踩过，改前先想清楚）。
        if ! nmcli con mod "$CON_NAME" "$1" "$2" >/dev/null; then
            log_error "设置 $1=$2 失败"; return 1
        fi
        changed=true
    }
    # band 与 channel 必须**同一条 nmcli 调用**改：nmcli 每次调用是原子校验的，拆成两次
    # 时中间态不合法 —— 先把 band 改成 a、channel 还停在 6，直接报 "channel: 6 不是有效的信道"。
    # 一条调用里写全，NM 看到的是最终态(a/44)，校验通过。
    _cmp_band_channel() {
        local cb cc
        cb="$(nmcli -g 802-11-wireless.band con show "$CON_NAME" 2>/dev/null || true)"
        cc="$(nmcli -g 802-11-wireless.channel con show "$CON_NAME" 2>/dev/null || true)"
        [ "$cb" = "$BAND" ] && [ "$cc" = "$CHANNEL" ] && return 0
        if ! nmcli con mod "$CON_NAME" 802-11-wireless.channel "$CHANNEL" 802-11-wireless.band "$BAND" >/dev/null; then
            log_error "设置 band=$BAND channel=$CHANNEL 失败"; return 1
        fi
        changed=true
    }
    _cmp_head() {   # enum 字段可能输出 "2 (disable)"，只比较数值/布尔前导
        cur="$(nmcli --show-secrets -g "$1" con show "$CON_NAME" 2>/dev/null | awk 'NR == 1 {print $1}' || true)"
        [ "$cur" = "$2" ] && return 0
        if ! nmcli con mod "$CON_NAME" "$1" "$2" >/dev/null; then
            log_error "设置 $1=$2 失败"; return 1
        fi
        changed=true
    }

    if ! nmcli -t -f NAME con show | grep -qx -- "$CON_NAME"; then
        nmcli con add type wifi ifname "$IFACE" con-name "$CON_NAME" ssid "$SSID" \
            wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$PSK" wifi-sec.psk-flags 0 \
            802-11-wireless.mode ap 802-11-wireless.band "$BAND" 802-11-wireless.channel "$CHANNEL" \
            802-11-wireless.powersave 2 \
            ipv4.method shared ipv4.addresses "$AP_ADDR" ipv4.never-default yes \
            connection.autoconnect yes connection.autoconnect-priority 100 \
            connection.autoconnect-retries 0 >/dev/null
        log_success "已新建连接 $CON_NAME"
        changed=true
    else
        _cmp 802-11-wireless.ssid "$SSID"
        _cmp 802-11-wireless.mode "ap"
        _cmp_band_channel
        _cmp_head 802-11-wireless.powersave "2"
        _cmp 802-11-wireless-security.key-mgmt "wpa-psk"
        _cmp 802-11-wireless-security.psk "$PSK"
        _cmp 802-11-wireless-security.psk-flags "0"
        _cmp ipv4.method "shared"
        _cmp ipv4.addresses "$AP_ADDR"
        _cmp ipv4.never-default "yes"
        _cmp connection.autoconnect "yes"
        _cmp connection.autoconnect-priority "100"
        _cmp connection.autoconnect-retries "0"
        _cmp connection.interface-name "$IFACE"
        if [ "$changed" = true ]; then log_info "连接参数有变更，已更新 $CON_NAME"; else log_info "连接参数已是最新"; fi
    fi

    if [ "$changed" = true ] && dev_is_activated "$IFACE"; then
        restart_ap_after_channel_change
        sleep 3
    fi
    if ! dev_is_activated "$IFACE"; then
        log_info "激活热点..."
        nmcli con up "$CON_NAME" >/dev/null
        sleep 3
    fi

    # 校验 MASQUERADE：缺了就切 legacy 重激活（本内核无 nf_tables 的老坑）
    if ! nat_rule_present; then
        log_warning "未发现 MASQUERADE 规则 → 尝试切 iptables-legacy 后端"
        if switch_iptables_to_legacy; then
            nmcli con down "$CON_NAME" >/dev/null 2>&1 || true
            nmcli con up "$CON_NAME" >/dev/null
            sleep 3
        fi
    fi

    echo
    print_status

    echo
    log_step "结果"
    if dev_is_activated "$IFACE"; then
        log_success "热点已启用：SSID=$SSID  密码=$PSK"
        log_info   "客户端(平板)连接后，App 地址填: http://${AP_ADDR%%/*}:8000"
        if nat_rule_present; then
            log_success "客户端可经车机出网（现场 WiFi 主上行，4G 兜底）"
        else
            log_warning "客户端暂时上不了外网：无 MASQUERADE 规则"
            log_warning "  排查: journalctl -u NetworkManager -n 50 | grep -i iptables"
        fi
        log_info "现场 WiFi 上行走 $STA_IFACE（与热点并存，见上「现场 WiFi 上行」段）"
    else
        log_error "热点未激活，请看上方 nmcli 报错"
        exit 1
    fi
}

case "$ACTION" in
    status) print_status ;;
    off)
        log_step "关闭热点"
        nmcli con down "$CON_NAME" >/dev/null 2>&1 || true
        if nmcli -t -f NAME con show | grep -qx -- "$CON_NAME"; then
            nmcli con mod "$CON_NAME" connection.autoconnect no >/dev/null
        fi
        disable_ap_watchdog
        log_success "热点已关闭，并取消开机自启（连接保留，可再用本脚本启用）"
        ;;
    failover) failover_once ;;
    uplink-pref) set_uplink_pref "$UPLINK_PREF" ;;
    failover-status) print_failover_status ;;
    ap-watchdog) ap_watchdog_once ;;
    ap-watchdog-recover) mkdir -p "$WATCHDOG_STATE_DIR"; ap_watchdog_recover ;;
    ap-watchdog-status) print_ap_watchdog_status ;;
    install-4g) install_4g ;;
    4g-status) print_4g_status ;;
    apply) apply_ap ;;
esac
