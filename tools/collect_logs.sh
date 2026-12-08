#!/usr/bin/env bash
# 保险：极少数精简系统没有 bash，只有 sh/dash。上面的 #!/usr/bin/env bash 在那种系统上
# 直接找不到解释器会报 "No such file or directory"，不会自动退回 sh。这里加一层探测：
# 如果脚本不是用 bash 启动的（$BASH_VERSION 为空），尝试重新用找到的 bash 执行一次；
# 实在没有 bash 才报错退出并提示（本脚本用到的数组/[[ ]] 等语法不兼容纯 POSIX sh，
# 不能直接用 sh 跑，只能提示去装 bash）。
if [ -z "${BASH_VERSION:-}" ]; then
  if command -v bash >/dev/null 2>&1; then
    exec bash "$0" "$@"
  fi
  echo "本脚本需要 bash（用到数组/[[ ]] 语法，和 /bin/sh 不兼容）。请安装 bash：apt install bash" >&2
  exit 1
fi
# 把机器人端(RK3588)的日志打包成一个 zip，拉到当前这台机器上。
# 用法：tools/collect_logs.sh [输出文件名]
#   默认从 linaro@192.168.1.4 的 /home/linaro/robot_logs/current 打包
#   （已配置 SSH key 免密登录；如果主机/路径/用户不同，用环境变量覆盖，见下）
set -e
HOST="${ROBOT_HOST:-192.168.1.4}"
USER_="${ROBOT_USER:-linaro}"
REMOTE_DIR="${ROBOT_LOG_DIR:-/home/linaro/robot_stack/robot_logs/current}"
# 2026-11-29：tools/record_motion.sh 录的 rosbag 存在 robot_logs/bags/ 下（和 current/
# 平级，同一个 robot_logs 根目录），默认一起打包拉回来，排查问题时日志和运动数据对得上。
# 不想带 bag（可能比较大）时： NO_BAGS=1 tools/collect_logs.sh
REMOTE_LOG_ROOT="$(dirname "$REMOTE_DIR")"
REMOTE_BAGS_DIR="$REMOTE_LOG_ROOT/bags"
OUT="${1:-current_$(date +%Y%m%d_%H%M%S).zip}"

echo "连接 $USER_@$HOST ，打包 $REMOTE_DIR$([ "${NO_BAGS:-0}" = 1 ] || echo " 和 $REMOTE_BAGS_DIR") ..."
# 远端先打包成 zip（保留目录结构，文件名里的时间戳/模块名不丢），再整个传回本地。
# 不在本地逐个 scp 文件：日志/bag 文件可能有很多个，一次 zip 传输比多次小文件传输更快更可靠。
REMOTE_ZIP="/tmp/robot_logs_$(date +%Y%m%d_%H%M%S).zip"
if [ "${NO_BAGS:-0}" = 1 ]; then
  ssh "${USER_}@${HOST}" "cd \"$REMOTE_LOG_ROOT\" && zip -rq \"$REMOTE_ZIP\" \"$(basename "$REMOTE_DIR")\""
else
  # bags/ 不一定存在（还没录过）：先判断存在再加进 zip，只有"确实没有 bags"这一种情况会
  # 跳过它；日志目录本身打包失败仍然会让 set -e 中止脚本，不会悄悄给你一个残缺的 zip。
  ssh "${USER_}@${HOST}" "cd \"$REMOTE_LOG_ROOT\" && if [ -d bags ]; then zip -rq \"$REMOTE_ZIP\" \"$(basename "$REMOTE_DIR")\" bags; else echo '提示: $REMOTE_LOG_ROOT/bags 不存在（还没用 record_motion.sh 录过），只打包日志' >&2; zip -rq \"$REMOTE_ZIP\" \"$(basename "$REMOTE_DIR")\"; fi"
fi
scp "${USER_}@${HOST}:${REMOTE_ZIP}" "$OUT"
ssh "${USER_}@${HOST}" "rm -f \"$REMOTE_ZIP\""   # 清理远端临时文件，不占机器人磁盘

echo "已保存到 $OUT"
unzip -l "$OUT" | tail -n +4 | head -n -2
