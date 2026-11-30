#!/bin/bash
# ============================================================
# robot-controller 在线一键安装 —— 引导脚本（跑在**车机**上）
#
# 用法:
#   curl -fsSL <基址>/bootstrap.sh | sudo bash
#   sudo bash bootstrap.sh --version 2.0.201     # 装指定版本（默认取 latest.txt）
#   sudo bash bootstrap.sh --check-only          # 只做前置体检，不安装
#   sudo bash bootstrap.sh --robot-type robot_grinder_2h   # 设定本台出厂机型（仅首次安装生效）
#   RC_BASE_URL=<其它基址> sudo -E bash bootstrap.sh
#
# 本脚本只做三件事，安装本身仍交给安装器（不在这里重写安装逻辑）:
#   1. 取版本号：latest.txt，或 --version
#   2. 下载 robot-controller-installer-v<版本>.bin 与 .bin.sha256.txt，校验 sha256
#   3. bash <安装器>，其余参数原样透传
#
# 为什么服务端扩展名是 .bin 而不是 .run：目标服务器（IIS + ASP.NET Core 静态文件）
# 不认 .run，直接 404；.bin 返回 application/octet-stream，可正常下载。本地/离线包
# 仍叫 .run（见 build.py），发布时只改名，内容一模一样。
#
# 为什么不能 `curl <url> | bash` 直接跑安装器：它是自解压包，靠读取**自身文件**
# 定位 __PAYLOAD_BELOW__ 之后的载荷；管道进来的是 stdin 不是文件，必然失败。
# 所以必须落盘再执行 —— 这正是本引导脚本存在的理由。
#
# 发布时会把这个占位符替换成真实基址（见 deploy/installer/publish.sh），
# 于是现场一次拿到固定 URL，发版不用改命令。
# ============================================================
set -euo pipefail

BASE_URL="${RC_BASE_URL:-__BASE_URL__}"

log_info()    { echo "[INFO]    $1"; }
log_success() { echo "[SUCCESS] $1"; }
log_warning() { echo "[WARNING] $1"; }
log_error()   { echo "[ERROR]   $1" >&2; }

# 基址必须是 http(s) URL：未烘焙时占位符仍在，天然落到这里报错。
# （不用「等于占位符」判断——发布时 sed 会把占位符全量替换，那样判断会恒真而误报）
case "$BASE_URL" in
    http://*|https://*) ;;
    *)
        log_error "引导脚本里的基址未设置。请用 RC_BASE_URL=<基址> 指定，或先在发布时烘焙地址。"
        exit 1 ;;
esac

# ── root：.run 需要 root（装 systemd 单元、写 /opt）──
if [ "$(id -u)" -ne 0 ]; then
    if [ -f "${BASH_SOURCE[0]}" ]; then
        log_info "需要 root，用 sudo 重新执行..."
        exec sudo -E bash "${BASH_SOURCE[0]}" "$@"
    fi
    log_error "需要 root。请用: curl -fsSL ${BASE_URL}/bootstrap.sh | sudo bash"
    exit 1
fi

# ── 参数：--version 本脚本消费，其余原样透传给 .run ──
VERSION=""
PASSTHRU=()
while [ $# -gt 0 ]; do
    case "$1" in
        --version) VERSION="${2:-}"; shift 2 ;;
        --version=*) VERSION="${1#*=}"; shift ;;
        -h|--help)
            sed -n '2,27p' "${BASH_SOURCE[0]}" 2>/dev/null || true
            exit 0 ;;
        *) PASSTHRU+=("$1"); shift ;;
    esac
done

# ── 下载器：curl 优先，退到 wget ──
# --http1.1：目标站（IIS）在部分车机网络路径上 HTTP/2 传大文件会被中途重置
# （curl: (56) OpenSSL SSL_read: 连接被对方重置），强制 1.1 可稳定下完整包。
_fetch() {   # $1=url  $2=输出文件
    if command -v curl >/dev/null 2>&1; then
        curl -fL --http1.1 --connect-timeout 15 --retry 2 -o "$2" "$1"
    elif command -v wget >/dev/null 2>&1; then
        wget -q -T 15 -t 3 -O "$2" "$1"
    else
        log_error "车机上既没有 curl 也没有 wget，无法在线安装"
        exit 1
    fi
}

_fetch_text() {   # $1=url
    if command -v curl >/dev/null 2>&1; then
        curl -fsSL --http1.1 --connect-timeout 15 --retry 2 "$1"
    elif command -v wget >/dev/null 2>&1; then
        wget -q -T 15 -t 3 -O - "$1"
    else
        log_error "车机上既没有 curl 也没有 wget，无法在线安装"
        exit 1
    fi
}

# ── 取版本 ──
if [ -z "$VERSION" ]; then
    log_info "查询最新版本: ${BASE_URL}/latest.txt"
    VERSION="$(_fetch_text "${BASE_URL}/latest.txt" | tr -d '\r\n' || true)"
    if [ -z "$VERSION" ]; then
        log_error "取不到 latest.txt（或用 --version <版本> 指定）"
        exit 1
    fi
fi
VERSION="${VERSION#v}"   # 容忍写成 v2.0.201

RUN="robot-controller-installer-v${VERSION}.bin"
log_info "目标版本: ${VERSION}（${RUN}）"

TMP_DIR="$(mktemp -d)"
trap 'rm -rf "$TMP_DIR"' EXIT

# ── 下载 + sha256 校验 ──
log_info "下载 ${RUN} ..."
_fetch "${BASE_URL}/${RUN}" "${TMP_DIR}/${RUN}" || { log_error "下载失败: ${BASE_URL}/${RUN}"; exit 1; }
# 校验文件带 .txt 后缀：服务器同样不认 .sha256（404），.txt 才拿得到
_fetch "${BASE_URL}/${RUN}.sha256.txt" "${TMP_DIR}/${RUN}.sha256.txt" || { log_error "下载失败: ${BASE_URL}/${RUN}.sha256.txt"; exit 1; }

log_info "校验 sha256 ..."
if ! ( cd "$TMP_DIR" && sha256sum -c "${RUN}.sha256.txt" >/dev/null ); then
    log_error "sha256 校验失败：下载不完整或被篡改"
    exit 1
fi
log_success "sha256 校验通过 ✓"

# ── 交给安装器（它自己还会再校验一次载荷完整性）──
log_info "执行安装器..."
bash "${TMP_DIR}/${RUN}" ${PASSTHRU[@]+"${PASSTHRU[@]}"}
