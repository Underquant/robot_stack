# 长时间运行与低占用率定位（RK3588 8G）

## 任务 1：FAST-LIO 长时间运行（`src/third_party/FAST_LIO`，补丁见 ROBOT_STACK_PATCHES.md 第 5–10 条）
| 问题 | 处理 |
|---|---|
| 室内往返时 z / roll / pitch 慢漂 → ikd-tree 局部地图分层、匹配变差 | **平地先验**：每次 IEKF 更新加 3 行伪观测（高度 + 两个倾角），软约束 σ=2 cm / 0.6° |
| 处理跟不上时输入队列无限增长 | 激光 / IMU 队列上限，丢最旧帧并告警 |
| 固定容量数组越界（res_last 等 100000） | 降采样后点数上限 90000 |
| 运行日志数组写满越界 | 写满 MAXN 后停止 |
| 长走廊退化无提示 | 有效点 < 10 % 告警 |
| RK3588 上 OpenMP 未开启（原 CMake 只认 x86） | aarch64 开启 3 线程 |

## 任务 2：降低重定位占用率 —— 三个方案评估
| | 方案 1：只初始化时全局定位 | 方案 2：平地 4 自由度匹配 | 方案 3：定时/定距 + LIO 初值 + 局部子图 |
|---|---|---|---|
| 是否合理 | **单独使用不合理**：LIO 漂移不受约束 | **合理**，前提是任务 1 的平地先验 | **合理，推荐作为主方案** |
| 主要收益 | CPU 最低 | 结果不受 z/倾角误差影响；CPU 节省很小 | 配准次数约 1/6，扫描转换约 1/6 |
| 风险 | 漂移只能靠人工校正；路线越长偏差越大 | odom 系若相对重力倾斜，4 自由度无法吸收 → xy 误差（离线测试：倾斜 1° → 约 2 cm） | 两次配准之间是纯 LIO，靠 `max_unverified_time` 兜底 |
| 结论 | 作为 `mode: init_only` 保留（短任务 / 调试） | 默认开启 `planar_registration: true` | 默认 `mode: scheduled` |

最终组合：**方案 3 + 方案 2 + 任务 1**。方案 1 只作为可选模式。

### 离线验证（厂房地图，Python 复现点到面 GICP）
- 4 自由度 vs 6 自由度：迭代次数相同（7 次），精度相同（xy < 1 mm）。4 自由度结果 z、倾角恒为 0。**节省的 CPU 可忽略**，价值在于不让 z/倾角误差进入 map→odom。
- 4 自由度对 odom 倾斜敏感：0.5° → 1.2 cm，1.0° → 2.1 cm。所以必须配合平地先验让 odom 系保持与重力对齐。
- 调度（10 min 弓字形清扫，0.35 m/s）：连续模式 2000 次配准（3.3 Hz）→ 调度模式 332 次（0.55 Hz），**减少约 6 倍**。
- 局部子图：KD 树只在移动 3 m 后重建；厂房地图较小（子图约为全图 82 %），大场景下收益更明显。

## 新参数（`rs_bringup/config/localization.yaml`）
```yaml
mode: scheduled              # continuous | scheduled | init_only
planar_registration: true
gicp_threads: 2
scan_voxel_size: 0.2
schedule: {min_interval: 0.5, max_interval: 3.0, distance: 0.8, angle: 0.35, retry: 0.5,
           max_unverified_time: 30.0, tf_smoothing: 0.7}
submap: {enabled: true, radius: 15.0, refresh: 3.0}
```
FAST-LIO：`ground.enable / height_sigma / tilt_sigma / init_delay`，`buffer.max_lidar / max_imu`。

手动校正（init_only 模式下也可用）：`ros2 service call /relocalization/correct std_srvs/srv/Trigger`

## RK3588 启动
```zsh
ros2 launch rs_bringup system.launch.py platform:=rk3588 pcd_path:=...
```
`platform:=rk3588` → FAST-LIO 用 `mid360_rk3588.yaml`（体素 0.4、局部立方体 200 m、探测 40 m、平地先验开）。

## 上车验证清单
1. `top -H`：fastlio_mapping 与 relocalization 的 CPU 占用（对比 `mode: continuous`）
2. 往返 30 min：`ros2 topic echo /Odometry --field pose.pose.position.z` 应稳定在 ±3 cm
3. `/localization/state` 长时间保持 TRACKING；日志中 `LIO falling behind` 不应出现
4. `ros2 topic hz /global_pose` 仍随 /odom（约 10 Hz），只是 map→odom 修正频率降低
