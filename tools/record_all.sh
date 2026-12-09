#!/usr/bin/env bash
if [ -z "${BASH_VERSION:-}" ]; then
  if command -v bash >/dev/null 2>&1; then exec bash "$0" "$@"; fi
  echo "本脚本需要 bash（用到数组/[[ ]] 语法，和 /bin/sh 不兼容）。请安装 bash：apt install bash" >&2
  exit 1
fi
# 录制「除点云和代价地图以外」的所有话题（覆盖任务、定位、导航、底盘、速度链路、系统诊断等），
# 用于复现故障。话题清单在运行时从 ROS 图动态获取（ros2 topic list -t），按消息类型/名字
# 剔除点云和 costmap 话题，因此不用手工维护长清单，将来新增的话题也会被自动收录。
# 点云和 costmap 体积大、价值低，默认都不录（costmap 含 local/global 及其 raw/updates/footprint）。
# 用法示例
#   tools/record_motion.sh turn_test
#   RECORD_POINT_CLOUDS=1 tools/record_motion.sh lio_delay   # 连点云一起录（排查 LIO 延迟）
#   RECORD_COSTMAPS=1 tools/record_motion.sh costmap_test    # 连 costmap 一起录
#   EXCLUDE_TOPICS="/rosout /parameter_events" tools/record_motion.sh quiet
#   Ctrl+C 停止录制（ros2 bag record 会自动写完当前文件再退出，不用等）。
# 存放位置：~/robot_logs/bags/<标签_时间戳>/   —— 和日志同在 robot_logs 下，
#   方便 tools/collect_logs.sh 统一打包拉回去（它现在也会带上 bags/ 子目录）。
set -e
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
set +u; source /opt/ros/humble/setup.bash 2>/dev/null
[ -f "$HERE/install/setup.bash" ] && source "$HERE/install/setup.bash"
set -u

LABEL="${1:-motion}"
BAG_ROOT="${LOG_ROOT:-$HOME/robot_stack}/bags"
OUT="$BAG_ROOT/${LABEL}_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$BAG_ROOT"

# 点云消息类型：按类型名子串匹配，覆盖 sensor_msgs/PointCloud2 以及新旧 livox 驱动的 CustomMsg。
is_cloud_type() {
  [[ "$1" == *PointCloud2* || "$1" == *CustomMsg* ]]
}

# 兜底：即使某个话题的类型没解析出来，这些已知点云话题也按点云排除。
is_cloud_name() {
  case "$1" in
    /Laser_map|/cloud_effected|/cloud_registered|/cloud_registered_body|/global_map_cloud|/livox/lidar|/registered_scan)
      return 0 ;;
    *) return 1 ;;
  esac
}

# 代价地图：名字里含 costmap 的话题一律排除（覆盖 local/global 及其 raw/updates/footprint/
# published_footprint/clearing_endpoints/transition_event 等所有子话题）。
is_costmap_name() {
  [[ "$1" == *costmap* ]]
}

# 额外排除项（空格分隔的话题名），默认空；is_extra_excluded 在空数组下也能安全工作。
EXTRA_EXCLUDES=()
if [[ -n "${EXCLUDE_TOPICS:-}" ]]; then
  read -r -a EXTRA_EXCLUDES <<< "$EXCLUDE_TOPICS"
fi
is_extra_excluded() {
  local t="$1" x
  (( ${#EXTRA_EXCLUDES[@]} )) || return 1
  for x in "${EXTRA_EXCLUDES[@]}"; do
    [[ "$t" == "$x" ]] && return 0
  done
  return 1
}

# 从 ROS 图读取全部话题及其类型，逐条过滤。
TOPICS=()
while IFS= read -r line; do
  [[ -z "$line" ]] && continue
  name="${line%%[[:space:]]*}"          # "名称 [类型]" 里取名称
  [[ -z "$name" ]] && continue
  type=""
  if [[ "$line" == *" ["* ]]; then
    type="${line#* \[}"
    type="${type%%]*}"
  fi
  is_extra_excluded "$name" && continue
  if [[ "${RECORD_POINT_CLOUDS:-0}" != 1 ]]; then
    is_cloud_type "$type" && continue
    is_cloud_name "$name" && continue
  fi
  if [[ "${RECORD_COSTMAPS:-0}" != 1 ]]; then
    is_costmap_name "$name" && continue
  fi
  TOPICS+=("$name")
done < <(ros2 topic list -t 2>/dev/null)

if (( ${#TOPICS[@]} == 0 )); then
  echo "没有发现可录制的话题（ROS 图为空？先确认 'ros2 topic list -t' 有输出）。" >&2
  exit 1
fi

echo "录制到 $OUT"
echo "共 ${#TOPICS[@]} 个话题（RECORD_POINT_CLOUDS=${RECORD_POINT_CLOUDS:-0}, RECORD_COSTMAPS=${RECORD_COSTMAPS:-0}）:"
printf '  %s\n' "${TOPICS[@]}"
ros2 bag record -o "$OUT" -s mcap "${TOPICS[@]}"
echo "录制结束: $OUT"
