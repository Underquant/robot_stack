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
