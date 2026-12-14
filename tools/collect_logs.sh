#!/usr/bin/env bash
set -Eeuo pipefail

REMOTE_USER="${REMOTE_USER:-linaro}"
REMOTE_HOST="${REMOTE_HOST:-192.168.90.1}"
REMOTE_BASE="${REMOTE_BASE:-/home/linaro/robot_stack}"
REMOTE_LOG_DIR="${REMOTE_BASE}/robot_logs/current"

LOCAL_OUTPUT_DIR="${LOCAL_OUTPUT_DIR:-./collected_logs}"

REMOTE="${REMOTE_USER}@${REMOTE_HOST}"

TIMESTAMP="$(date '+%Y%m%d_%H%M%S')"
ARCHIVE_NAME="robot_logs_${TIMESTAMP}.zip"
REMOTE_ARCHIVE="/tmp/${ARCHIVE_NAME}"
LOCAL_ARCHIVE="${LOCAL_OUTPUT_DIR}/${ARCHIVE_NAME}"

SSH_OPTIONS=(
    -o ConnectTimeout=10
    -o ServerAliveInterval=15
    -o ServerAliveCountMax=3
)

REMOTE_ARCHIVE_CREATED=0


log() {
    printf '[%s] %s\n' "$(date '+%H:%M:%S')" "$*"
}


die() {
    printf '[错误] %s\n' "$*" >&2
    exit 1
}


cleanup() {
    if [[ "${REMOTE_ARCHIVE_CREATED}" == "1" ]]; then
        ssh "${SSH_OPTIONS[@]}" "${REMOTE}" \
            "rm -f '$REMOTE_ARCHIVE'" \
            >/dev/null 2>&1 || true
    fi
}

trap cleanup EXIT


# ============================================================
# 本地检查
# ============================================================

command -v ssh >/dev/null 2>&1 || die "找不到 ssh"
command -v scp >/dev/null 2>&1 || die "找不到 scp"

mkdir -p "${LOCAL_OUTPUT_DIR}"

log "连接 ${REMOTE}..."
log "远端日志目录: ${REMOTE_LOG_DIR}"


# ============================================================
# 远端打包
# ============================================================

ssh "${SSH_OPTIONS[@]}" "${REMOTE}" \
    "REMOTE_BASE='$REMOTE_BASE' REMOTE_LOG_DIR='$REMOTE_LOG_DIR' REMOTE_ARCHIVE='$REMOTE_ARCHIVE' bash -s" \
    <<'REMOTE_SCRIPT'

set -Eeuo pipefail


die() {
    printf '[远端错误] %s\n' "$*" >&2
    exit 1
}


# ============================================================
# 检查
# ============================================================

command -v zip >/dev/null 2>&1 || die "远端没有 zip"
command -v unzip >/dev/null 2>&1 || die "远端没有 unzip"
command -v find >/dev/null 2>&1 || die "远端没有 find"

[[ -d "${REMOTE_BASE}" ]] ||
    die "目录不存在: ${REMOTE_BASE}"

[[ -d "${REMOTE_LOG_DIR}" ]] ||
    die "日志目录不存在: ${REMOTE_LOG_DIR}"


# ============================================================
# 查找最新 motion_* 目录
#
# 只找目录，因为 bag 本身就是一个目录。
# 不使用 shell glob，因此不会触发 zsh 的：
#   no matches found: motion_*
# ============================================================

LATEST_BAG="$(
    find "${REMOTE_BASE}" \
        -path "${REMOTE_LOG_DIR}" -prune \
        -o -type d -name 'motion_*' -printf '%T@\t%p\n' \
        2>/dev/null |
        sort -nr |
        head -n 1 |
        cut -f2-
)"


[[ -n "${LATEST_BAG}" ]] ||
    die "没有找到 motion_* bag 目录"

[[ -d "${LATEST_BAG}" ]] ||
    die "bag 目录不存在: ${LATEST_BAG}"


BAG_NAME="$(basename "${LATEST_BAG}")"

printf '加入最新 bag: %s\n' "${BAG_NAME}"
printf 'bag 源目录: %s\n' "${LATEST_BAG}"


# ============================================================
# Staging
#
# 目标：
#
#   staging/
#     xxx.log
#     yyy.log
#     motion_xxx/
#
# 然后把 staging 内部的内容直接打包。
# ============================================================

STAGE_DIR="$(mktemp -d /tmp/collect_logs.XXXXXX)"


cleanup_stage() {
    rm -rf "${STAGE_DIR}"
}

trap cleanup_stage EXIT


# ============================================================
# 1. current/ 的内容直接复制到根目录
#
# 注意这里是：
#
#   current/.
#
# 而不是：
#
#   current
#
# 所以 ZIP 中不会出现 current/ 这一层。
# ============================================================

cp -a "${REMOTE_LOG_DIR}/." "${STAGE_DIR}/"


# ============================================================
# 2. bag 目录直接复制到根目录
#
# 假设源目录：
#
#   /xxx/bags/motion_20261209_114028
#
# ZIP 中只会有：
#
#   motion_20261209_114028/
#
# 不会有 bags/
# ============================================================

cp -a "${LATEST_BAG}" "${STAGE_DIR}/${BAG_NAME}"


# ============================================================
# 创建 ZIP
# ============================================================

rm -f "${REMOTE_ARCHIVE}"

cd "${STAGE_DIR}"

# 使用 . 打包 staging 内部内容，而不是 staging 目录本身
zip -rq "${REMOTE_ARCHIVE}" .


[[ -s "${REMOTE_ARCHIVE}" ]] ||
    die "ZIP 创建失败"


# ============================================================
# 校验
# ============================================================

printf '校验压缩包...\n'

unzip -tq "${REMOTE_ARCHIVE}" ||
    die "ZIP 校验失败"


printf '\n压缩包内容预览:\n'

unzip -Z1 "${REMOTE_ARCHIVE}" |
head -n 20 |
sed 's/^/  /'


printf '\n远端打包完成: %s\n' "${REMOTE_ARCHIVE}"

du -h "${REMOTE_ARCHIVE}" |
awk '{print "压缩包大小: " $1}'

REMOTE_SCRIPT


REMOTE_ARCHIVE_CREATED=1


# ============================================================
# 下载
# ============================================================

log "下载压缩包..."

scp "${SSH_OPTIONS[@]}" \
    "${REMOTE}:${REMOTE_ARCHIVE}" \
    "${LOCAL_ARCHIVE}"


[[ -s "${LOCAL_ARCHIVE}" ]] ||
    die "下载失败或文件为空"


# ============================================================
# 本地校验
# ============================================================

if command -v unzip >/dev/null 2>&1; then
    log "校验本地压缩包..."

    unzip -tq "${LOCAL_ARCHIVE}" ||
        die "本地 ZIP 校验失败"
fi


log "完成"

printf '文件: %s\n' "${LOCAL_ARCHIVE}"

du -h "${LOCAL_ARCHIVE}" |
awk '{print "大小: " $1}'