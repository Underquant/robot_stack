# 定位结果评价脚本

`collected_logs/eval_localization.py`：对录制的全局定位数据做离线评价，输出 **map→odom 变换时序**
和**全局定位状态进度条时间线**。

脚本只读已有数据，不改 ROS 图、不依赖真值（有真值则额外算绝对精度）。
**不使用轮速里程计**（`/wheel/odom` 不可靠），也**不输出派生的"定位可信度"图**（信息量低）。
已接入 `collected_logs/run_all.sh`：每份日志解析后自动执行，图与报告写入该日志的 `plots/`。

## 用法

在 `collected_logs/` 下运行（用 `/usr/bin/python3`，numpy/matplotlib 已就绪）：

```bash
/usr/bin/python3 eval_localization.py <日志目录>                 # 读 <日志目录>/parsed，图写 <日志目录>/plots
/usr/bin/python3 eval_localization.py                            # 自动选最新日志
/usr/bin/python3 eval_localization.py --bag <bag目录>            # 直接读 mcap/db3
/usr/bin/python3 eval_localization.py --parsed <parsed目录> --out <目录>
/usr/bin/python3 eval_localization.py <日志目录> --gt gt.csv     # 带真值算绝对 ATE/RPE
/usr/bin/python3 eval_localization.py <日志目录> --lang en
```

run_all 一键执行（本脚本作为补充分析自动纳入）：

```bash
cd collected_logs && ./run_all.sh            # 处理未完成的新日志
cd collected_logs && ./run_all.sh --force    # 强制重跑全部已解析日志

# 改了分析脚本后，只重跑指定日志文件夹（忽略完成标记、不动 zip、不跑跨日志对比）
cd collected_logs && ./run_all.sh robot_logs_20261213_163603
cd collected_logs && ./run_all.sh robot_logs_20261213_163603 robot_logs_20261211_155653
```

`--bag` 需 `rosbag2_py`，脚本会自动挂载 `/opt/ros/humble` 环境；若默认 python 没有该模块，
会自动用 `/usr/bin/python3` 重新执行。`--parsed` 只需 numpy + matplotlib。
读取 bag 时用 `StorageFilter` 只取位姿/状态话题，大 bag（含点云）也能快速处理。

`--gt` 真值 CSV 表头需含 `t,x,y`（`yaw` 可选）：

```csv
t,x,y,yaw
1700000000.1,0.0,0.0,0.0
```

## 数据与指标

数据来源：`/global_pose`（map 系位姿）、`/odom`（LIO base 系位姿）、`/Odometry`（FAST-LIO 原始）、
`/localization/state`、`/localization/status`、`/localization/ready`。

- **轨迹基础统计**：点数、时长、路径长度、平均速度。
- **绝对精度**（`--gt` 时）：`global_pose` 和 `/odom` 对真值做 SE(2) 对齐后的 ATE（平移/旋转）与 RPE。
- **全局定位质量**：状态占比、ready 占比（`state`/`ready` 是 latched 话题，按时间前向填充到
  `global_pose` 时间轴后再统计）、confidence 来源、overlap 均值（有 status 话题时）。
- **map→odom**：
  `T_map_odom = T_map_base(global_pose) ⊕ inverse(T_odom_base(/odom))`。
  输出平移 x/y、航向 yaw 的时序，以及相邻采样的跳变量 `Δtrans`/`Δyaw`。
  跳变超过 0.15 m 记为一次修正，报告给出修正次数、最大值和 global_pose 物理上不可能的突变数。

## 输出

默认写到 `<日志目录>/plots/`（与 `analyze.py` 的出图同目录；可用位置参数或 `--out` 覆盖）：

| 文件 | 内容 |
|---|---|
| `map2odom.png` | 三行时序：map→odom 平移 x/y、航向角、相邻修正量（超阈值点标红） |
| `localization_status_timeline.png` | 顶部彩色进度条按时间显示全局定位状态，下方每个状态一行显示区间；图例带状态占比 |
| `per_point_scores.csv` | 逐点 `t,x,y,yaw,state,m2o_x,m2o_y,m2o_yaw_deg,m2o_jump_m,speed` |
| `metrics_report.txt` | 上述指标的文本报告 |

## 解读提示

- 要绝对精度请提供 `--gt`；无真值时本脚本不输出里程计精度指标。
- `map→odom` 出现大跳变说明发生过重定位纠正，结合状态时间线上的
  `DEAD_RECKONING / LOST` 区间一起看，能定位何时丢了全局定位。
