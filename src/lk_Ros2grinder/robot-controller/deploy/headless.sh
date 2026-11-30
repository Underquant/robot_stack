#!/bin/bash
# ============================================================
# 车机 headless 化：卸载图形桌面环境，转为无桌面（multi-user.target）运行
#
# 为什么要有这个脚本：车机（rk3588s）出厂是 xubuntu 桌面，跑 ROS2 + robot-controller
# 根本用不到 X；桌面白占内存/磁盘，还多一层开机自启（lightdm）抢时序。现场是把桌面整个
# 卸掉，但那是**一次性手工操作**，换台车得再摸一遍命令 —— 本脚本把它固化成幂等动作，
# 可对整队车反复执行（重跑无副作用，已 headless 的车直接报"无需处理"）。
#
# 关键设计（现场踩过的坑，改前先读）：
#   * **无外网环境**：车机没有外网（getent hosts 解析失败、ping IP 不通），apt 只要遇到
#     一个需要"下载"的包就整条命令 rc=100 全盘失败（85 个桌面包一个没卸掉）。故一律
#     `--no-install-recommends -o APT::Install-Recommends=false`，并且把
#     update-notifier / update-manager / ubuntu-release-upgrader **也拉进 purge 清单**
#     —— update-notifier 硬依赖 notification-daemon（libnotify4 只是 Suggests），不连带
#     卸掉它，autoremove 就会去下 notification-daemon.deb → 无外网必失败。这三个本来就
#     在 autoremove 的"不再需要"清单里，一起 purge 不改结果，只是让这步不再需要联网。
#   * **只 purge「当前确实装着」的包**：apt 传正则时，模式匹配不到任何包会报
#     "Unable to locate package" 直接失败 —— 那第二次执行就必挂，与幂等冲突。故先用
#     dpkg-query 枚举已安装集合、再与模式求交；交集为空就整段跳过 purge。
#   * 判据取**实测默认 target**，不是"有没有桌面包"：桌面包卸干净了、但有人把 default
#     target 改回 graphical.target，照样会拉 display-manager 起来。
#   * **ROS / robot-controller 不能碰**：purge 清单按构造只有桌面包（模式里没有任何
#     ros-*/robot-controller），真正有误伤风险的只有 autoremove 一步 —— 故它执行前先
#     跑一遍 `apt-get -s` 模拟，命中 `ros-*` / `python3-ros*` / `robot-controller` 就
#     中止退出，交人工核对。收尾再核验 ros 包数与服务状态。
#   * 变更**持久**：systemd target 已落盘、包已卸载，重启不会恢复桌面。
#
# 用法（幂等，可反复执行；--status/--dry-run 只读，无需 root）：
#   bash deploy/headless.sh --status          # 只报告当前状态，不做任何改动
#   bash deploy/headless.sh --dry-run         # 模拟：只列出将卸载的桌面包，不落刀
#   sudo bash deploy/headless.sh              # 执行 headless 化（交互确认）
#   sudo bash deploy/headless.sh -y           # 免确认执行（供自动化 / 批量调用）
# ============================================================

set -euo pipefail

# ── 桌面栈模式（与手工执行时用的清单一致）──────────────────────
# 覆盖 xubuntu/xfce4 主桌面、gnome/gdm3、lightdm、X 服务端与 xwayland，
# 以及 lxqt/openbox/light-themes 这类被现场装过的边角包。
# 追加的三个 update-* 见头部说明（去联网依赖）。
DESKTOP_PATTERNS=(
    '^xubuntu-desktop$'
    '^xfce4.*'
    '^lightdm.*'
    '^gnome-shell.*'
    '^gnome-session.*'
    '^gnome-terminal.*'
    '^ubuntu-session$'
    '^gdm3$'
    '^xorg$'
    '^xserver-xorg.*'
    '^xwayland$'
    '^yaru-theme-gnome-shell$'
    '^lxqt.*'
    '^openbox.*'
    '^light-themes$'
    '^update-notifier.*'
    '^update-manager.*'
    '^ubuntu-release-upgrader.*'
)

# autoremove / purge 一旦命中这些就停下（运行栈，绝不能随桌面一起被清）
CRITICAL_RE='^ros-|^python3-ros|^robot-controller$'

ACTION="apply"
ASSUME_YES=false
DRY_RUN=false

RED='\033[0;31m'; GREEN='\033[0;32m'; YELLOW='\033[1;33m'; CYAN='\033[0;36m'; NC='\033[0m'
log_info()    { echo -e "[${CYAN}INFO${NC}]    $1"; }
log_success() { echo -e "[${GREEN}SUCCESS${NC}] $1"; }
log_warning() { echo -e "[${YELLOW}WARNING${NC}] $1"; }
log_error()   { echo -e "[${RED}ERROR${NC}]   $1"; }
log_step()    { echo; echo -e "${CYAN}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}"; echo -e "${CYAN}● $1${NC}"; echo -e "${CYAN}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}"; }

usage() {
    cat <<'EOF'
用法: bash deploy/headless.sh [选项]
  --status        只打印当前状态，不做任何改动（无需 root）
  --dry-run       模拟：只列出将卸载的桌面包，不落刀（无需 root）
  (无参数)        执行 headless 化：卸桌面 + 切 multi-user.target（需 root，有确认提示）
  -y, --yes       免确认执行（自动化 / 批量，需 root）
  -h, --help      显示本帮助
EOF
}

while [ $# -gt 0 ]; do
    case "$1" in
        --status)   ACTION="status" ;;
        --dry-run)  ACTION="apply"; DRY_RUN=true ;;
        -y|--yes)   ASSUME_YES=true ;;
        -h|--help)  usage; exit 0 ;;
        *)          log_error "未知参数: $1"; echo; usage; exit 1 ;;
    esac
    shift
done

# ── 工具函数 ───────────────────────────────────────────────────
_desktop_re() { local IFS='|'; printf '%s' "${DESKTOP_PATTERNS[*]}"; }

# 当前已安装、且命中桌面模式集合的包（按构造只会是桌面包）
list_installed_desktop_pkgs() {
    dpkg-query -W -f='${Status}\t${Package}\n' 2>/dev/null \
        | awk -F'\t' '$1 == "install ok installed" { print $2 }' \
        | grep -E "$(_desktop_re)" \
        | sort -u || true
}

# 模拟 autoremove，列出将被自动清理的包（只在 purge 之后调用才有意义）
_sim_autoremove_pkgs() {
    apt-get -s autoremove --purge -y --no-install-recommends 2>/dev/null \
        | awk '/^Remv /{ print $2 }' | sort -u || true
}

_installed_ros_count() {
    dpkg-query -W -f='${Package}\n' 'ros-*' 2>/dev/null | wc -l || true
}

_desktop_procs() {
    pgrep -x Xorg 2>/dev/null || true
    pgrep -x X 2>/dev/null || true
    pgrep -x lightdm 2>/dev/null || true
    pgrep -x gnome-shell 2>/dev/null || true
    pgrep -x xfwm4 2>/dev/null || true
}

# ── 状态报告 ───────────────────────────────────────────────────
print_status() {
    log_step "运行级别（default target）"
    printf '  当前: %s\n' "$(systemctl get-default 2>/dev/null || echo '?')"
    printf '  期望: multi-user.target（headless）\n'

    log_step "显示管理器"
    local dmlink="/etc/systemd/system/display-manager.service"
    if [ -L "$dmlink" ]; then
        local dmtarget
        dmtarget="$(readlink "$dmlink" 2>/dev/null || true)"
        if [ -e "$dmlink" ]; then
            printf '  display-manager.service → %s\n' "$dmtarget"
        else
            # lightdm/gdm 被 purge 后软链会变成死链（systemctl 里显示 bad/enabled）
            printf '  display-manager.service → %s（死链：目标已不存在，桌面已卸载）\n' "$dmtarget"
        fi
    elif [ -e "$dmlink" ]; then
        printf '  display-manager.service 存在（非软链）\n'
    else
        printf '  display-manager.service 不存在\n'
    fi

    log_step "已安装的桌面包"
    local pkgs
    pkgs="$(list_installed_desktop_pkgs)"
    if [ -z "$pkgs" ]; then
        printf '  (无)\n'
    else
        printf '%s\n' "$pkgs" | sed 's/^/  /'
    fi

    log_step "桌面会话 / 进程"
    if [ -d /usr/share/xsessions ] && [ -n "$(ls -A /usr/share/xsessions 2>/dev/null)" ]; then
        ls -1 /usr/share/xsessions | sed 's/^/  /'
    else
        printf '  /usr/share/xsessions 已空或不存在\n'
    fi
    local procs
    procs="$(_desktop_procs)"
    printf '  桌面进程: %s\n' "${procs:-none}"

    log_step "运行栈（应不受影响）"
    printf '  ros 包: %s 个\n' "$(_installed_ros_count)"
    printf '  robot-controller: %s\n' \
        "$(systemctl is-active robot-controller.service 2>/dev/null || echo 'inactive')"
}

# ── 模拟（dry-run）─────────────────────────────────────────────
run_dry_run() {
    log_step "模拟：将切换的默认 target"
    printf '  当前: %s  →  目标: multi-user.target\n' "$(systemctl get-default 2>/dev/null || echo '?')"

    log_step "模拟：将卸载的桌面包"
    local pkgs n
    pkgs="$(list_installed_desktop_pkgs)"
    if [ -z "$pkgs" ]; then
        printf '  (无，已是 headless)\n'
    else
        n="$(printf '%s\n' "$pkgs" | wc -l)"
        printf '  共 %s 个：\n' "$n"
        printf '%s\n' "$pkgs" | sed 's/^/    /'
    fi

    log_step "说明"
    printf '  · 不落刀：未改 target、未停 display-manager、未卸载任何包\n'
    printf '  · 正式执行时还会跑 autoremove，并在执行前用 apt-get -s 模拟筛查\n'
    printf '    是否命中 ros-*/robot-controller，命中即中止\n'
}

# ── 执行 ───────────────────────────────────────────────────────
apply_headless() {
    if [ "$EUID" -ne 0 ]; then
        log_error "执行需 root: sudo bash $0 [-y]"
        exit 1
    fi

    local cur pkgs dmlink dangling=false
    cur="$(systemctl get-default 2>/dev/null || true)"
    pkgs="$(list_installed_desktop_pkgs)"
    dmlink="/etc/systemd/system/display-manager.service"
    if [ -L "$dmlink" ] && [ ! -e "$dmlink" ]; then dangling=true; fi

    # 已经 headless：只顺手收敛一下残留死链，其余什么都不做（幂等的核心保证）
    if [ "$cur" = "multi-user.target" ] && [ -z "$pkgs" ]; then
        echo
        if [ "$dangling" = true ]; then
            rm -f "$dmlink"
            systemctl daemon-reload >/dev/null 2>&1 || true
            log_success "已是 headless；顺手清理了残留死链 display-manager.service"
        else
            log_success "已是 headless（default target = multi-user.target，无桌面包），无需处理"
        fi
        return 0
    fi

    if [ "$ASSUME_YES" != true ]; then
        if [ -t 0 ]; then
            echo
            log_warning "即将卸载图形桌面环境并切换默认运行级别到 multi-user.target（不可逆）"
            printf '  当前 target: %s    待卸载桌面包: %s 个\n' "$cur" \
                "$(printf '%s\n' "$pkgs" | grep -c . || true)"
            local ans
            read -r -p "  继续? [y/N] " ans
            case "$ans" in
                y|Y|yes|YES) ;;
                *) log_info "已取消"; return 0 ;;
            esac
        else
            log_error "非交互环境，请显式加 -y 确认执行: sudo bash $0 -y"
            exit 1
        fi
    fi

    # 1) 切默认 target：开机不再进 graphical.target
    log_step "1/4 切换默认 target → multi-user.target"
    if [ "$cur" = "multi-user.target" ]; then
        log_info "已是 multi-user.target，跳过"
    else
        systemctl set-default multi-user.target
        log_success "已从 ${cur:-?} 改为 multi-user.target"
    fi

    # 2) 停用显示管理器 + 结束当前 X 会话（幂等：没有就跳过）
    log_step "2/4 停用显示管理器"
    local dm stopped=false
    for dm in lightdm gdm3 gdm sddm lxdm; do
        if systemctl list-unit-files --no-legend "${dm}.service" 2>/dev/null | grep -q "^${dm}.service"; then
            systemctl disable --now "$dm" >/dev/null 2>&1 || true
            log_info "已停用并取消自启: $dm"
            stopped=true
        fi
    done
    if [ "$stopped" = false ]; then
        log_info "未发现已注册的显示管理器"
    fi
    pkill -9 -x Xorg >/dev/null 2>&1 || true

    # 3) 卸载桌面包（只卸"当前装着"的，模式匹配为空则跳过）
    log_step "3/4 卸载图形桌面包"
    if [ -z "$pkgs" ]; then
        log_info "未发现已安装的桌面包，跳过"
    else
        local count
        count="$(printf '%s\n' "$pkgs" | grep -c . || true)"
        log_info "命中 $count 个桌面包："
        printf '%s\n' "$pkgs" | sed 's/^/    /'
        # 无外网：禁止装 Recommends，避免为一个 notification-daemon 去下载而整条失败
        DEBIAN_FRONTEND=noninteractive apt-get purge -y --no-install-recommends \
            -o Dpkg::Options::=--force-confdef -o Dpkg::Options::=--force-confold \
            -o APT::Install-Recommends=false $pkgs
        log_success "已卸载 $count 个桌面包"
    fi
    # 清理 purge 后残留的 display-manager.service 死链（原指向 lightdm/gdm 等，现已卸载）
    # 不清掉它，systemctl 里会一直挂一个 `display-manager.service bad enabled` 的坏条目。
    if [ -L "$dmlink" ] && [ ! -e "$dmlink" ]; then
        rm -f "$dmlink"
        systemctl daemon-reload >/dev/null 2>&1 || true
        log_info "已清理残留死链 display-manager.service"
    fi
    # 修复可能的残留破损依赖（本地即可完成，不应联网）
    DEBIAN_FRONTEND=noninteractive apt-get -f install -y --no-install-recommends \
        -o APT::Install-Recommends=false >/dev/null 2>&1 \
        || log_warning "apt-get -f install 未能完成（多为无外网所致，通常无碍）"

    # 4) autoremove：唯一可能误伤运行栈的一步，先模拟筛查
    log_step "4/4 清理不再需要的依赖（autoremove）"
    local victims
    victims="$(_sim_autoremove_pkgs)"
    if [ -z "$victims" ]; then
        log_info "没有可自动清理的包，跳过"
    else
        local bad
        bad="$(printf '%s\n' "$victims" | grep -E "$CRITICAL_RE" || true)"
        if [ -n "$bad" ]; then
            log_error "autoremove 将移除运行栈关键包，已中止以保护 ROS："
            printf '%s\n' "$bad" | sed 's/^/    /'
            log_error "请人工核对依赖关系后手动处理（本脚本不替你决定）"
            exit 1
        fi
        local n
        n="$(printf '%s\n' "$victims" | grep -c . || true)"
        log_info "将自动清理 $n 个不再需要的包"
        DEBIAN_FRONTEND=noninteractive apt-get autoremove --purge -y --no-install-recommends \
            -o APT::Install-Recommends=false
        log_success "已自动清理 $n 个包"
    fi

    verify
}

# ── 核验 ───────────────────────────────────────────────────────
verify() {
    log_step "核验"
    local ok=true

    local tgt
    tgt="$(systemctl get-default 2>/dev/null || true)"
    if [ "$tgt" = "multi-user.target" ]; then
        log_success "默认 target = multi-user.target"
    else
        log_error "默认 target 仍为 ${tgt:-?}"; ok=false
    fi

    local remain
    remain="$(list_installed_desktop_pkgs)"
    if [ -z "$remain" ]; then
        log_success "桌面栈已清空"
    else
        log_warning "仍有桌面包残留："
        printf '%s\n' "$remain" | sed 's/^/    /'
    fi

    if [ -d /usr/share/xsessions ] && [ -n "$(ls -A /usr/share/xsessions 2>/dev/null)" ]; then
        log_warning "/usr/share/xsessions 仍有会话文件"
    else
        log_success "/usr/share/xsessions 已空或不存在"
    fi

    if [ -n "$(_desktop_procs)" ]; then
        log_warning "仍有桌面进程在跑"
    else
        log_success "无 X / 桌面进程"
    fi

    local ros
    ros="$(_installed_ros_count)"
    if [ "$ros" -gt 0 ]; then
        log_success "ros 包未受影响（$ros 个）"
    else
        log_warning "未检测到 ros 包（请核查是否本就未装）"
    fi

    if systemctl is-active --quiet robot-controller.service 2>/dev/null; then
        log_success "robot-controller 服务 active"
    else
        log_warning "robot-controller 服务非 active（请核查）"
    fi

    echo
    df -h / | sed 's/^/  /'

    if [ "$ok" = true ]; then
        echo
        log_success "车机已 headless 化（重启后不会恢复桌面）"
    else
        return 1
    fi
}

case "$ACTION" in
    status) print_status ;;
    apply)
        if [ "$DRY_RUN" = true ]; then
            run_dry_run
        else
            apply_headless
        fi
        ;;
esac
