# 激光雷达 → 驱动轴心（base_footprint）外参标定

## 原理
| 量 | 怎么得到 | 为什么可行 |
|---|---|---|
| 车体 z 轴 | 原地旋转时陀螺仪平均角速度方向 | 差速车原地旋转只绕竖直轴 |
| 轴心 x、y | 原地旋转时世界中静止的车体点：`R_k·c + t_k = p` 最小二乘 | 原地旋转的瞬时中心 = 两驱动轮中点 |
| 轴心高度 | 静止点云拟合地面，把轴心投到地面 | base_footprint 在地面上 |
| 车体 x 轴（偏航） | 前进/后退时轴心在车体系里的运动方向 | **原地旋转测不出偏航**，必须直行 |

只做原地旋转只能得到 x、y 平移和 roll、pitch；**偏航角（雷达装歪的角度）必须靠直线前进/后退**。走弧线最常见的原因就是偏航外参错误或者左右轮不一致，所以这一步不能省。

## 步骤
1. 场地：平整地面，前方 ≥ 3 m 空地，周围有墙/柱；人不要跟车走。
2. 启动（不需要定位/导航）：`scripts/robot.sh start tf chassis lidar lio safety`
3. 录包 + 自动运动（约 2 分钟，可随时 Ctrl-C 急停）：
   ```
   tools/calib/calib_record.sh                       # 默认 ω=0.25 rad/s，正反各 2 圈，直行 2 m
   tools/calib/calib_record.sh ~/calib_bags/run2 --ros-args -p w:=0.2 -p distance:=3.0
   ```
4. 求解：`python3 tools/calib/calib_solve.py ~/calib_bags/extrinsic_xxx`
5. 检查报告后写入：加 `--apply`（自动备份 mount.yaml），然后 `scripts/robot.sh restart tf lio`
6. 建议录 2~3 次，结果差 < 1 cm / 0.3° 才算稳定。

## 判据
| 指标 | 合格 |
|---|---|
| 正反转中心差 | < 3 cm（大 → 打滑或万向轮拖拽，降低 w） |
| 旋转轴与重力夹角 | < 1° |
| 前进/后退方向差 | < 0.5° |
| 直行航向变化 | 外参无关；> 1°/2 m → 左右轮不一致，见轮速诊断 |
