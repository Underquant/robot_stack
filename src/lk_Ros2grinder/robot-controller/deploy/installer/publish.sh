#!/bin/bash
# ============================================================
# robot-controller 一键安装包 —— 发布到静态 HTTP 目录
#
# 生成的 dist/installer/publish/ 内容:
#   bootstrap.sh                        引导脚本（__BASE_URL__ 已烘焙成真实基址）
#   latest.txt                          当前版本号（bootstrap 靠它取"最新版"）
#   robot-controller-installer-v<版本>.bin + .bin.sha256.txt   （本地 .run 的改名副本）
#   robot-controller-v<版本>.tar.gz + .sha256.txt + .sig.txt   （OTA 载荷三件）
#
# 一个载荷两个外壳：.bin 是「引导头 + 同一个 tar.gz」，OTA 侧直接取 tar.gz。
# 两份同源（.bin 内嵌的就是这个 tar.gz，publish 时会做字节比对），发版只打一次、
# 一次上传两套，避免安装包与 OTA 包口径跑偏。
# .sig 发布成 .sig.txt：目标服务器只认已映射的扩展名（.run / .sha256 都会 404）。
#
# 用法（在打包机上跑）:
#   bash deploy/installer/publish.sh --base-url https://host/rc --dry-run
#   bash deploy/installer/publish.sh --base-url https://host/rc \
#        --host 1.2.3.4 --user root --path /var/www/rc
#
#   --base-url  车机上访问该目录的 HTTP 基址（决定 bootstrap 里的固定 URL）
#   --host/--user/--port/--path   有则用 scp 上传；不给就只生成 publish/ 目录
#   --dry-run   只生成，不上传
#
# 幂等：目录每次重建（旧的同名 .run 会被覆盖；历史版本不同名，自然保留，
# 便于回滚 —— 现场用 bootstrap.sh --version <旧版本> 重装）。
# ============================================================
set -euo pipefail

_SELF_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "$_SELF_DIR/../.." && pwd)"
DIST_DIR="$PROJECT_ROOT/dist/installer"
VERSION_FILE="$PROJECT_ROOT/VERSION"

BASE_URL=""
HOST=""; USER=""; PORT="22"; REMOTE_PATH=""
DRY_RUN=0

log_info()    { echo "[INFO]    $1"; }
log_success() { echo "[SUCCESS] $1"; }
log_error()   { echo "[ERROR]   $1" >&2; }

while [ $# -gt 0 ]; do
    case "$1" in
        --base-url)  BASE_URL="${2:-}"; shift 2 ;;
        --host)      HOST="${2:-}"; shift 2 ;;
        --user)      USER="${2:-}"; shift 2 ;;
        --port)      PORT="${2:-}"; shift 2 ;;
        --path)      REMOTE_PATH="${2:-}"; shift 2 ;;
        --dry-run)   DRY_RUN=1; shift ;;
        -h|--help)   sed -n '2,20p' "${BASH_SOURCE[0]}"; exit 0 ;;
        *) log_error "未知参数: $1"; exit 1 ;;
    esac
done

if [ -z "$BASE_URL" ]; then
    log_error "必须给 --base-url（例: https://example.com/rc）"
    exit 1
fi
BASE_URL="${BASE_URL%/}"   # 去掉尾部斜杠
case "$BASE_URL" in
    *'&'*) log_error "--base-url 不能含 '&'（sed 替换会出问题）"; exit 1 ;;
esac

[ -f "$VERSION_FILE" ] || { log_error "找不到 $VERSION_FILE"; exit 1; }
VERSION="$(tr -d '\r\n' < "$VERSION_FILE")"

RUN_LOCAL="robot-controller-installer-v${VERSION}.run"   # build.py 产出的本地名（离线包）
RUN_PUB="robot-controller-installer-v${VERSION}.bin"     # 服务器上的发布名，见下

[ -f "$DIST_DIR/$RUN_LOCAL" ] || { log_error "找不到 $DIST_DIR/$RUN_LOCAL，先跑: python build.py --offline"; exit 1; }

# OTA 载荷三件（与 .bin 同源：.bin 里内嵌的就是这个 tar.gz）—— 两套一起发
OTA_NAME="robot-controller-v${VERSION}.tar.gz"
for _suffix in "" ".sha256" ".sig"; do
    [ -f "$PROJECT_ROOT/dist/$OTA_NAME$_suffix" ] \
        || { log_error "找不到 dist/$OTA_NAME$_suffix，先跑: python build.py"; exit 1; }
done

# ── 组装 publish/ ──
PUB_DIR="$DIST_DIR/publish"
rm -rf "$PUB_DIR"
mkdir -p "$PUB_DIR"

# 发布名用 .bin：目标服务器是 IIS + ASP.NET Core 静态文件，不认 .run（直接 404），
# .bin 走 application/octet-stream 可正常下载。内容与本地 .run 完全一致，只是改名，
# 所以这里按新名重算 sha256（bootstrap.sh 用 `sha256sum -c` 按文件名核对）。
cp "$DIST_DIR/$RUN_LOCAL" "$PUB_DIR/$RUN_PUB"
# 校验文件带 .txt 后缀：服务器同样不认 .sha256（404），.txt 才拿得到
sha256sum "$PUB_DIR/$RUN_PUB" | awk -v n="$RUN_PUB" '{print $1"  "n}' > "$PUB_DIR/$RUN_PUB.sha256.txt"

# OTA 载荷：包体原名照发，校验/签名带 .txt（.sha256 / .sig 在服务器上会被 404）
cp "$PROJECT_ROOT/dist/$OTA_NAME" "$PUB_DIR/$OTA_NAME"
sha256sum "$PUB_DIR/$OTA_NAME" | awk -v n="$OTA_NAME" '{print $1"  "n}' > "$PUB_DIR/$OTA_NAME.sha256.txt"
cp "$PROJECT_ROOT/dist/$OTA_NAME.sig" "$PUB_DIR/$OTA_NAME.sig.txt"

# 烘焙基址：现场拿到的是一个固定 URL，发版不用改安装命令
sed "s|__BASE_URL__|${BASE_URL}|g" "$_SELF_DIR/bootstrap.sh" > "$PUB_DIR/bootstrap.sh"
chmod +x "$PUB_DIR/bootstrap.sh"

printf '%s\n' "$VERSION" > "$PUB_DIR/latest.txt"

log_success "已生成 $PUB_DIR"
ls -l "$PUB_DIR"

# ── 发布物自检：发错包比打不出包贵得多，把「发出去的这几件到底对不对」当场核完 ──
# 现场拉包只认 latest.txt 指的名字，任何一件写错/缺失都要等车机上才暴露，故在这里卡住。
_fail() { log_error "发布物自检失败: $1"; exit 1; }

# 1) 文件清单恰为预期七件：多出 = 旧版本残留会被一并发布，少了 = bootstrap 取不到
_expect="$(printf '%s\n' "$RUN_PUB" "$RUN_PUB.sha256.txt" "$OTA_NAME" \
    "$OTA_NAME.sha256.txt" "$OTA_NAME.sig.txt" bootstrap.sh latest.txt | sort | tr '\n' ' ')"
_expect="${_expect% }"
_got="$(cd "$PUB_DIR" && ls -1 | sort | tr '\n' ' ')"
_got="${_got% }"
[ "$_got" = "$_expect" ] || _fail "publish/ 文件清单不符（期望: ${_expect}｜实际: ${_got}）"

# 2) latest.txt 必须等于本次版本号：写错 = 车机取到不存在的版本，bootstrap 直接 404
[ "$(tr -d '\r\n' < "$PUB_DIR/latest.txt")" = "$VERSION" ] \
    || _fail "latest.txt 内容与 VERSION(${VERSION}) 不一致"

# 3) sha256 校验文件必须与包体实算一致（按名核对，与 bootstrap.sh 的 sha256sum -c 同口径）
( cd "$PUB_DIR" && sha256sum -c "$RUN_PUB.sha256.txt" >/dev/null ) \
    || _fail "${RUN_PUB}.sha256.txt 与包体实算 sha256 不一致"

# 4) 发布名 .bin 必须与本地 .run 逐字节一致（只改名不改内容）
cmp -s "$DIST_DIR/$RUN_LOCAL" "$PUB_DIR/$RUN_PUB" \
    || _fail "$RUN_PUB 与本地 $RUN_LOCAL 内容不一致"

# 5) bootstrap.sh 的基址必须已烘焙：残留 __BASE_URL__ 会让车机侧直接报「基址未设置」
if grep -q '__BASE_URL__' "$PUB_DIR/bootstrap.sh"; then
    _fail "bootstrap.sh 仍有 __BASE_URL__ 占位符残留（sed 未生效？）"
fi
grep -qF "$BASE_URL" "$PUB_DIR/bootstrap.sh" || _fail "bootstrap.sh 内未找到基址 ${BASE_URL}"

# 6) OTA 包 sha256 必须与 build 时那份清单同值：防止把上一版 tar.gz 拷进本次发布
_ota_sha_pub="$(cd "$PUB_DIR" && sha256sum "$OTA_NAME" | awk '{print $1}')"
_ota_sha_build="$(awk '{print $1}' "$PROJECT_ROOT/dist/$OTA_NAME.sha256")"
[ "$_ota_sha_pub" = "$_ota_sha_build" ] \
    || _fail "$OTA_NAME 实算 sha256(${_ota_sha_pub:0:16}…) 与 build 清单(${_ota_sha_build:0:16}…) 不一致"

# 7) OTA 签名不能是空文件：空签名发出去，OTA 侧验签会静默失败
[ -s "$PUB_DIR/$OTA_NAME.sig.txt" ] || _fail "$OTA_NAME.sig.txt 为空（build 未签名？）"

log_success "发布物自检通过：latest.txt=${VERSION}、安装包+OTA 两套 sha256 一致、基址已烘焙、七件齐全"

# ── 上传 ──
if [ "$DRY_RUN" = "1" ] || [ -z "$HOST" ]; then
    if [ -z "$HOST" ] && [ "$DRY_RUN" = "0" ]; then
        log_info "未给 --host，跳过上传。手动上传后即可用下面这条命令安装:"
    else
        log_info "dry-run，跳过上传。上传后即可用下面这条命令安装:"
    fi
    echo
    echo "    curl -fsSL ${BASE_URL}/bootstrap.sh | sudo bash"
    echo
    exit 0
fi

[ -n "$USER" ] || { log_error "给了 --host 就必须给 --user"; exit 1; }
SSH_TARGET="${USER}@${HOST}"

log_info "上传到 ${SSH_TARGET}:${REMOTE_PATH}"
ssh -p "$PORT" "$SSH_TARGET" "mkdir -p '${REMOTE_PATH}'"
# latest.txt 单独最后传：它是版本指针，先落地会在 .bin 未传完的窗口里指向半个包
# （同 publish_sftp.py 的顺序约束）。
scp -P "$PORT" "$PUB_DIR/$RUN_PUB" "$PUB_DIR/$RUN_PUB.sha256.txt" \
    "$PUB_DIR/$OTA_NAME" "$PUB_DIR/$OTA_NAME.sha256.txt" "$PUB_DIR/$OTA_NAME.sig.txt" \
    "$PUB_DIR/bootstrap.sh" "$SSH_TARGET:${REMOTE_PATH}/"
scp -P "$PORT" "$PUB_DIR/latest.txt" "$SSH_TARGET:${REMOTE_PATH}/"
log_success "上传完成"

log_info "校验远端可访问性: ${BASE_URL}/latest.txt"
if command -v curl >/dev/null 2>&1; then
    curl -fsSL --connect-timeout 15 "${BASE_URL}/latest.txt" | tr -d '\r\n' | { read -r _v; log_success "远端 latest.txt = ${_v}"; }
fi

echo
log_success "现场安装命令:"
echo "    curl -fsSL ${BASE_URL}/bootstrap.sh | sudo bash"
