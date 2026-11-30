#!/bin/bash
# ============================================================
# robot-controller 离线一键安装包（自解压引导头）
#
# ⚠ 本文件是模板：deploy/build.py 会在末尾追加真正的载荷（tar.gz），
#    生成 dist/robot-controller-installer-v<版本>.run。请勿直接执行本模板。
#
# 用法（在车机上）:
#   sudo bash robot-controller-installer-v<版本>.run
#   sudo bash robot-controller-installer-v<版本>.run --robot-type robot_grinder_2h
#   sudo bash robot-controller-installer-v<版本>.run --check-only   # 只校验包完整性 + 前置体检，不安装
#   sudo bash robot-controller-installer-v<版本>.run --help
#
# --robot-type <机型>  设定本台出厂机型（单头 robot_grinder_1h / 双头 robot_grinder_2h /
#    三头 robot_grinder_3h）。只对**首次安装**生效 —— 包内 config/config.yaml 那一行
#    被改写成该机型后落地。本机已有安装时**不改**（升级一律保留现场机型，见 update.sh
#    的 config/ 保留逻辑），只打告警让你改用 App 机型选择器 / MQTT configWrite（需设备
#    idle）。合法性按包内 config/models/<机型>.yaml 是否存在判，不在此写死机型清单。
#
# 流程: 自解压 → sha256 自校验 → 前置体检(preflight --strict) → 复用 update.sh --local
#       （首次安装走 first-install 分支：铺文件 → 离线装依赖 → colcon build ROS2 侧
#        → 注册并启动 systemd 服务 → 健康检查；失败自动回滚）
#
# 车机无需外网、无需开发机 —— 依赖 wheel 已随包携带（deploy/installer/wheels/）。
# ============================================================
set -euo pipefail

MARKER='__PAYLOAD_BELOW__'
SELF="$0"

RED='\033[0;31m'; GREEN='\033[0;32m'; YELLOW='\033[1;33m'; CYAN='\033[0;36m'; NC='\033[0m'
log_info()    { echo -e "[${CYAN}INFO${NC}]    $1"; }
log_success() { echo -e "[${GREEN}SUCCESS${NC}] $1"; }
log_warning() { echo -e "[${YELLOW}WARNING${NC}] $1"; }
log_error()   { echo -e "[${RED}ERROR${NC}]   $1"; }

usage() {
    sed -n '2,25p' "$SELF" | sed 's/^# \{0,1\}//'
}

# ── 参数：本脚本只消费这三个，其余一律不认（不做透传，避免误传参数悄悄丢掉）──
ROBOT_TYPE=""
CHECK_ONLY=false

while [ $# -gt 0 ]; do
    case "$1" in
        --robot-type)
            [ $# -ge 2 ] && [ -n "$2" ] || { log_error "--robot-type 缺机型名（如 robot_grinder_2h）"; exit 2; }
            ROBOT_TYPE="$2"; shift 2 ;;
        --robot-type=*)
            ROBOT_TYPE="${1#*=}"; shift
            [ -n "$ROBOT_TYPE" ] || { log_error "--robot-type 缺机型名（如 robot_grinder_2h）"; exit 2; } ;;
        --check-only) CHECK_ONLY=true; shift ;;
        -h|--help)    usage; exit 0 ;;
        *) log_error "未知参数: $1（可用: --robot-type <机型> / --check-only / --help）"; exit 2 ;;
    esac
done

# ── root：安装要写 /opt 与 /etc/systemd/system ──
# 非 root 且能免密 sudo 时自动提权重跑（真正的"一键"）；否则提示。
if [ "$(id -u)" != "0" ]; then
    if command -v sudo >/dev/null 2>&1 && sudo -n true 2>/dev/null; then
        log_info "需要 root，自动以 sudo 重新执行..."
        exec sudo -E bash "$SELF" "$@"
    fi
    log_error "需要 root 权限，请用: sudo bash $SELF"
    exit 1
fi

TMP_DIR=$(mktemp -d /tmp/robot-controller-installer.XXXXXX)
cleanup() { rm -rf "$TMP_DIR"; }
trap cleanup EXIT

# ── 自解压：载荷从 MARKER 行之后开始 ──
# LC_ALL=C：载荷是二进制，避免 locale 影响 awk 对非 UTF-8 字节的处理。
_payload_line=$(LC_ALL=C awk "/^${MARKER}\$/{print NR + 1; exit 0}" "$SELF")
if [ -z "${_payload_line:-}" ]; then
    log_error "包损坏：未找到载荷标记（${MARKER}）"
    exit 1
fi
log_info "解出自解压载荷（约 $(du -h "$SELF" | cut -f1)）..."
tail -n "+${_payload_line}" "$SELF" > "$TMP_DIR/payload.tar.gz"
tar -xzf "$TMP_DIR/payload.tar.gz" -C "$TMP_DIR" || {
    log_error "载荷解压失败：包可能被截断"
    exit 1
}

# 载荷内保留带版本号的文件名：用 glob 取，不写死版本（改版本不用改本模板）。
PKG="$(ls -1 "$TMP_DIR"/robot-controller-v*.tar.gz 2>/dev/null | head -n 1 || true)"
[ -n "$PKG" ] && [ -f "$PKG" ] || { log_error "载荷缺少 robot-controller-v*.tar.gz"; exit 1; }
PKG_NAME="$(basename "$PKG")"

# ── 外部 ROS 工作区载荷不看外层：它在 OTA 包**内部** ──
# build.py 把 hl_ws/install 与 ws_livox/install 成品打在 robot-controller-v*.tar.gz 的根级
# ros-ws-payload.tar.gz，由 update.sh 解包后自行识别并落位（旧目录先备份、失败随主包回滚）。
# 外层不再重复携带，同一份载荷只存一次（几百 MB，重复打会让 .run 体积翻倍）。

# ── 完整性自校验（sha256）──
# 首次安装时 /opt 下还没有公钥，update.sh 的 RSA 校验会跳过，故这里先做哈希自校验兜底。
# .sha256 里记的是带版本的 basename，故必须在 $TMP_DIR 里按名校验。
if [ -f "$TMP_DIR/${PKG_NAME}.sha256" ]; then
    log_info "校验包完整性 (sha256)..."
    ( cd "$TMP_DIR" && sha256sum -c "${PKG_NAME}.sha256" >/dev/null ) || {
        log_error "sha256 校验失败：包已损坏或被篡改"
        exit 1
    }
    log_success "sha256 校验通过 ✓"
else
    log_warning "载荷无 .sha256，跳过完整性校验"
fi

# ── 解出新包源码树，取其中的 preflight.sh / update.sh（首次安装时 /opt 下还没有它们）──
mkdir -p "$TMP_DIR/src"
tar -xzf "$PKG" -C "$TMP_DIR/src" || { log_error "解包失败"; exit 1; }
SRC="$TMP_DIR/src/robot-controller"
[ -d "$SRC" ] || SRC=$(find "$TMP_DIR/src" -maxdepth 2 -name deploy -type d | head -1 | xargs -r dirname)
[ -d "$SRC/deploy" ] || { log_error "包结构异常：找不到 deploy/ 目录"; exit 1; }

# ── 出厂机型：--robot-type 改写**包内** config.yaml 的 robot_type 后再落地 ──
# 可用机型不在这里写死：白名单就是包内 config/models/*.yaml 的文件名（与设备侧
# sbRos/config/models.py 的 list_models 同源）—— 新增机型不用改本脚本。
# 为什么只改包内那份：本机已有安装时，update.sh 会用现场 config/ 覆盖回来（升级一律
# 保留现场机型），此时本参数不生效，故显式告警，不让用户以为改成功了。
_read_robot_type() {   # $1=config.yaml 路径
    sed -nE "s/^[[:space:]]*robot_type[[:space:]]*:[[:space:]]*[\"']?([^\"'[:space:]#]+).*/\1/p" "$1" | head -1
}

if [ -n "$ROBOT_TYPE" ]; then
    if [ ! -f "$SRC/config/models/${ROBOT_TYPE}.yaml" ]; then
        log_error "未知机型: ${ROBOT_TYPE}（包内没有 config/models/${ROBOT_TYPE}.yaml）"
        log_error "  可选机型: $(ls -1 "$SRC/config/models" 2>/dev/null | grep -v '^lidars\.yaml$' | sed -n 's/\.yaml$//p' | tr '\n' ' ')"
        exit 2
    fi
    _cfg="$SRC/config/config.yaml"
    _install_dir="${ROBOT_INSTALL_DIR:-/opt/robot-controller}"
    if [ -f "$_install_dir/config/config.yaml" ]; then
        log_warning "本机已有安装（当前 robot_type=$(_read_robot_type "$_install_dir/config/config.yaml")），本次按升级处理"
        log_warning "  升级不改现场机型 → --robot-type ${ROBOT_TYPE} 本次不生效"
        log_warning "  要切换机型请用 App「机型」选择器或 MQTT configWrite（需设备 idle）"
    elif [ ! -f "$_cfg" ]; then
        log_error "包内缺少 config/config.yaml，无法设定机型"
        exit 1
    else
        sed -i -E "s|^([[:space:]]*robot_type[[:space:]]*:[[:space:]]*)[\"']?[^\"'[:space:]#]+[\"']?|\1\"${ROBOT_TYPE}\"|" "$_cfg"
        _now="$(_read_robot_type "$_cfg")"
        if [ "$_now" != "$ROBOT_TYPE" ]; then
            log_error "设定机型失败：包内 config/config.yaml 的 robot_type 行没改写成功（现为 ${_now:-空}）"
            exit 1
        fi
        log_success "本台机型: ${ROBOT_TYPE}（已写入随包落地的 config/config.yaml）"
    fi
fi

# ── 前置体检：我们不自带、必须由镜像预置的东西 ──
# 放在安装前，避免"走到 colcon build 才失败"这种难懂的报错。
if [ -f "$SRC/deploy/installer/preflight.sh" ]; then
    if ! bash "$SRC/deploy/installer/preflight.sh" --strict; then
        log_error "前置条件不满足，已中止安装（未改动车上任何文件）"
        exit 1
    fi
else
    log_warning "包内无 deploy/installer/preflight.sh，跳过前置体检"
fi

if $CHECK_ONLY; then
    log_success "仅校验模式：包完整、前置条件满足（未安装）"
    exit 0
fi

# ── 交给 update.sh --local 完成真正的安装 ──
# 复用既有流程（校验 → 备份/首次安装 → 铺文件 → 依赖 → 外部工作区落位 →
# colcon build ROS2 侧 → 注册并启动服务 → 健康检查 → 失败自动回滚），不在这里重写一遍。
# --settle-headless：本包是现场有人值守的一键安装包，装完把车机定形为 headless
#   （卸图形桌面）。首装本来就会做，这里让"覆盖升级存量车"也一并做，免去事后补跑。
echo ""
log_info "开始安装（首次安装会自动注册并启动 robot-controller 服务）..."
echo ""
bash "$SRC/deploy/update.sh" --local "$PKG" --settle-headless

echo ""
log_success "安装完成。"
log_info "查看服务: sudo systemctl status robot-controller"
log_info "查看日志: sudo journalctl -u robot-controller -f"
exit 0
