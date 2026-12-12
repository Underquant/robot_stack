# 偏航（蟹行）标定 / 检查 —— 独立工具，不改动 tools/calib 原有脚本

## 测什么
| 量 | 含义 | 来源 |
|---|---|---|
| **蟹行角 crab** | 车体 x 轴（mount.yaml 定义的 base_footprint）与实际直行方向的夹角 | 前进、后退两向一致 → 外参偏航错误 |
| 前进/后退 crab 差 | 一致性 | 差大 → 打滑 / 地面不平，结论不可信 |
| 直行曲率 deg/m | 开环 w=0 时航向变化率 | 左右轮径/驱动器增益不一致（与外参无关） |
| /global_pose crab（可选） | 地图位姿下同样的量 | 与控制器 psi 直接对应，可对照 coverage 的 heading_offset |

区分方法：外参偏航 → 前进、后退 crab **同号同值**、曲率≈0；轮径不一致 → crab≈0、曲率大（前进后退曲率反号）。

## 用法
1. 场地：平整地面，直线 ≥ 3 m 空地，周围有结构；人别跟车。
2. 启动：`scripts/robot.sh start tf chassis lidar lio safety`（要对照 /global_pose 再加 `loc`）
3. 录包 + 自动往返（默认 3 个来回，每段 2 m，0.10 m/s，w=0 开环）：
   ```
   tools/calib/yaw_check/yaw_record.sh
   tools/calib/yaw_check/yaw_record.sh ~/calib_bags/yaw_run2 --ros-args -p repeats:=4 -p distance:=2.5
   ```
   随时 Ctrl-C 急停。
4. 求解：`python3 tools/calib/yaw_check/yaw_solve.py ~/calib_bags/yaw_xxx`
   - 加 `--apply` 写入 mount.yaml 的 yaw（自动备份 mount.yaml.yawbak），然后 `scripts/robot.sh restart tf lio loc`
   - **改了 mount 就把 coverage.yaml 的 heading_offset 置 0**，二者只能用一个

## 判据
| 指标 | 合格 |
|---|---|
| \|crab 均值\| | < 0.3° |
| crab 标准差（各段） | < 0.3°，否则重录 |
| 前进/后退 crab 差 | < 0.5° |
| \|曲率\| | < 0.5°/m |
