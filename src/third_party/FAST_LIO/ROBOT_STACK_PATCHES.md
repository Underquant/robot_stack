# 对原版 FAST_LIO (hku-mars/FAST_LIO, ROS2 分支) 的改动

源码来自 `https://github.com/hku-mars/FAST_LIO` 的 ROS2 分支，`include/ikd-Tree` 子模块来自 `hku-mars/ikd-Tree` 的 fast_lio 分支（已内置，无需 `git submodule`）。

改动（算法本身没动）：
1. 新增参数 `publish.tf_en`（默认 true，与原版行为一致）。robot_stack 设为 false，`camera_init→body` 不再进 TF 树。
2. `s_plot11[scan_count]` 加越界保护（原版连续运行约 20 h 后会越界写）。
3. 析构时 `if (fp) fclose(fp)`。

新增 `config/mid360_real.yaml`：在 mid360.yaml 基础上固定外参（extrinsic_est_en: false）、关闭 path/map/body 扫描发布与原生 PCD 保存、tf_en: false。
`doc/` 目录（约 130 MB 图片/PDF）未打包。
4. `src/preprocess.cpp` 的 `default_handler()` 跳过 NaN/Inf 点（Gazebo gpu_lidar 无回波点为 inf）。

新增 `config/mid360_sim.yaml`：`lidar_type: 5`（枚举里 MID360=4，5 落到 `default_handler()`，按 `PointXYZI` 读取 PointCloud2，帧内时间偏移全为 0），`point_filter_num: 1`。
仿真与实车订阅同名话题 `/livox/lidar`：仿真是 PointCloud2，实车是 CustomMsg（`lidar_type: 1`）。

### 长时间运行加固（laserMapping.cpp）
5. **平地先验**（`ground.enable`）：启动静止 `init_delay` 秒后，记录重力方向上的 IMU 高度和倾角；之后每次 IEKF 更新追加 3 行伪观测（高度 1 行、倾角 2 行），权重 = 1/sigma²。软约束，不改状态维数。作用：室内重复往返时抑制 z / roll / pitch 慢漂移，进而减少 ikd-tree 局部地图的分层重影。
6. **输入队列上限**（`buffer.max_lidar / max_imu`）：处理跟不上时丢最旧帧，日志 `LIO falling behind`，防止内存无限增长。
7. **降采样点数上限** 90000：`res_last / laserCloudOri / normvec` 是 100000 固定容量，超出会越界。
8. **运行日志数组越界保护**：`runtime_pos_log` 写满 `MAXN` 后不再写。
9. **退化提示**：有效点 < 10% 时 `LIO weak constraint` 警告（长走廊 / 空旷）。
10. **aarch64 并行**：RK3588 上开启 `MP_EN`，3 线程。

新增 `config/mid360_rk3588.yaml`：体素 0.4、局部立方体 200 m、探测 40 m、平地先验开。
