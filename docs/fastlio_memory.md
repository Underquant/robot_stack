# FAST-LIO 集成与内存管理

本工作区的主要内存优化发生在 `slam_bringup`。默认启动关闭 FAST-LIO 的累计地图和原生轨迹发布，建图时按体素累积点云，导航时只缓存近期扫描。FAST-LIO 仍负责 LiDAR–IMU 同步、运动去畸变、扫描到局部地图匹配和迭代卡尔曼滤波。

本文逐文件比较基线中的 44 个 FAST-LIO 跟踪文件，其中 43 个内容相同，`laserMapping.cpp` 有两项行为改动，当前工作区另增了实机配置 `mid360_real.yaml`。下文的内存影响来自源码和现有构建产物的核对，尚无实机或 rosbag 的 RSS 对比数据。 [项目来源](../../../README-en.md) · [基线源码](https://github.com/Ikunio/Lidar_nav2_ws/tree/a383f3667513eecad42defb5947233f1d0649ac3/src/localization/FAST_LIO)

## 1. FAST-LIO 本体与实机配置

- 新增 `publish.tf_en`，节点独立运行时默认发布原生 TF。`slam_bringup` 将它设为 `false`，只消费 FAST-LIO 的 `/Odometry` 和 `/cloud_registered`，由桥接节点发布 `odom → base_footprint`，再由建图或重定位流程提供 `map → odom`。析构时新增 `if (fp)`，避免日志文件打开失败后调用 `fclose(nullptr)`。 [FAST-LIO 节点](../../localization/FAST_LIO/src/laserMapping.cpp) · [公共启动参数](../launch/bringup_common.py) · [TF 说明](tf_tree.md)
- 默认实机配置通过 `preprocess.lidar_type: 1` 接收 Livox `CustomMsg`，预处理将逐点 `offset_time` 从纳秒换算为毫秒供去畸变使用。关闭特征提取，对通过线号和标签检查的点每 3 个取 1 个，并剔除近于或等于 0.5 m 的点。滤波迭代上限为 3，使用固定的 LiDAR–IMU 外参。 [实机配置](../../localization/FAST_LIO/config/mid360_real.yaml) · [预处理](../../localization/FAST_LIO/src/preprocess.cpp)
- 匹配前以 `filter_size_surf: 0.25 m` 对去畸变点云做体素降采样，以 `filter_size_map: 0.35 m` 控制局部地图的增量插点密度。基线默认 `mid360.yaml` 的两项均为 `0.5 m`，实机配置采用更细的体素，可能增加匹配点数、树节点和计算量。实机配置同时启用 `dense_publish_en`，所发布的是**预处理并去畸变后的扫描**，仍带有前端抽点，但保留比 `0.25 m` 降采样扫描更多的细节。逐帧发布仍需做坐标变换和消息转换。 [基线所用配置](../../localization/FAST_LIO/config/mid360.yaml) · [实机配置](../../localization/FAST_LIO/config/mid360_real.yaml) · [扫描处理与发布](../../localization/FAST_LIO/src/laserMapping.cpp)

## 2. 默认启动减少的内存占用

| 处理 | 默认行为及内存影响 |
| --- | --- |
| 关闭累计地图发布 | `publish.map_en=false`。原生 `/Laser_map` 路径每秒把当时的扫描追加到 `pcl_wait_pub`，并把整个累计点云转换成 ROS 消息。关闭后停止这份长期累积及其重复转换。 |
| 关闭原生存图 | `pcd_save.pcd_save_en=false`，FAST-LIO 的 `/map_save` 因此停用。当前代码的逐帧 `pcl_wait_save` 追加和分批写出本来就处在注释块中，基线同样如此。实际仍可增长的原生全量缓存是上面的 `pcl_wait_pub`，原生 `/map_save` 也从它取数据。 |
| 关闭原生轨迹及机体系扫描 | 默认实机 YAML 设置 `publish.path_en=false` 和 `publish.scan_bodyframe_pub_en=false`。原生 `/path` 每 10 次调用追加一次位姿，没有长度上限。关闭机体系扫描还省去一份每帧的点云变换和消息转换。 |
| 保留当前注册扫描 | 公共启动参数保持 `publish.scan_publish_en=true`。桥接节点接收单帧 `PointCloud2` 的 `UniquePtr`，将 frame 从 `camera_init` 改为同原点的 `odom`，再移动发布此消息。桥接代码由此避免手工复制点云数据字段，FAST-LIO 与桥接作为独立 ROS 节点运行。 |

[公共启动参数](../launch/bringup_common.py) · [实机发布配置](../../localization/FAST_LIO/config/mid360_real.yaml) · [FAST-LIO 发布与保存逻辑](../../localization/FAST_LIO/src/laserMapping.cpp) · [桥接节点](../src/lio_bridge.cpp)

### 建图模式

FAST-LIO 内部的 ikd-Tree 为配准提供局部地图。`lio_bridge` 另用 PCL 的 `OctreePointCloudVoxelCentroid` 生成会话级全局地图，默认体素边长 `0.10 m`。每帧转换为 `PointXYZ` 后插入八叉树，叶节点累计坐标和及点数，快照时每个占用体素输出一个质心。八叉树的输入云引用随新帧替换，同时保留的历史数据主要是节点和体素统计。重复经过相同体素主要更新已有数据，覆盖新区域会继续增加内存。`map_voxel_size` 独立于 FAST-LIO 的 `filter_size_map`，仅影响桥接地图。 [建图入口](../launch/mapping.launch.py) · [八叉树累积实现](../src/lio_bridge.cpp)

预览默认每 `5 s` 检查一次，收到新扫描后才生成快照，设为 `0` 可停用定时预览。`/global_map_cloud` 和 `/map` 使用深度为 `1` 的 `transient_local` QoS，保留最新消息供后加入的订阅者接收。`/save_map` 从同一份体素质心快照生成 PCD、PGM 和 YAML。预览或保存期间会出现全图点云、投影筛选结果、栅格或 ROS 消息等临时分配。投影在分配栅格前检查 `5,000 万` 格上限，仅 `OccupancyGrid.data` 在上限处就约为 `47.7 MiB`。 [地图导出配置](../config/map_export.yaml) · [快照与发布](../src/lio_bridge.cpp) · [栅格投影](../../pcd2pgm-master/include/pcd2pgm/projection.hpp)

### 导航模式

导航以 `mapping=false` 启动桥接节点，跳过全局八叉树的构造和每帧 PCL 转换。重定位节点启动时读取先验 PCD，常驻保存降采样后的 small_gicp 目标点云与 KD-tree，以及 KISS-Matcher 的目标点集。用于显示的先验点云发布一次，QoS 保留最近一条全图消息。KISS-Matcher 用于初始化或失定位恢复，small_gicp 复用目标索引做后续跟踪。 [导航入口](../launch/navigation.launch.py) · [先验地图加载](../src/relocalization.cpp)

重定位默认缓存最近 `8` 帧，已定位时取最近 `3` 帧跟踪，并定期淘汰接收时间超过 `2 s` 的扫描。取窗口时只复制共享指针和帧元数据，实际配准时仍临时拼接扫描并降采样。最近一次匹配成功的 `accepted_scan_` 也会保留一帧引用，这些设置约束帧数和处理窗口，单帧点数仍影响内存。 [重定位配置](../config/localization.yaml) · [扫描缓存及配准](../src/relocalization.cpp)

### 建图和导航共用的轨迹

`/robot_path` 按消息时间戳每 `200 ms` 最多采一个位姿，预留并保留最近 `3000` 个位姿。达到上限后淘汰最旧位姿，导航失去定位时清空。预留容量继续供后续采样复用，发布 QoS 历史深度为 `1`。 [轨迹缓存](../src/robot_path.hpp) · [定位状态处理](../src/relocalization.cpp)

## 3. 沿用的核心内存机制与剩余开销

- **ikd-Tree 滑动局部地图**。默认局部立方体边长为 `1000 m`。雷达距边界约 `150 m` 时移动窗口，并通过 `Delete_Point_Boxes` 标记移出区域。树在失衡或无效节点比例超过阈值时重建并释放旧节点。后台重建时，新旧子树和展开的点数组可能短时并存。代码还对部分点跳过体素降采样插入，因此局部窗口与体素参数都只间接约束树大小。 [局部地图裁剪与增量更新](../../localization/FAST_LIO/src/laserMapping.cpp) · [树重建实现](../../localization/FAST_LIO/include/ikd-Tree/ikd_Tree.cpp)
- **跨帧复用与逐帧分配并存**。去畸变云、降采样云和部分匹配缓冲跨帧复用，`clear()` 通常保留 `vector` 的容量。Livox 预处理仍按输入帧点数给多份缓冲预留空间，包括关闭特征提取时的各线缓冲。输入回调每帧新建输出点云并从 `pl_surf` 复制，去畸变再复制到输出缓冲，IMU 回调也构造消息副本。抽点会减少后续处理量，预处理容量仍受输入峰值影响。 [预处理分配](../../localization/FAST_LIO/src/preprocess.cpp) · [去畸变逻辑](../../localization/FAST_LIO/src/IMU_Processing.hpp) · [回调与工作缓冲](../../localization/FAST_LIO/src/laserMapping.cpp)
- **同步队列缺少显式上限**。FAST-LIO 用 `deque` 暂存 LiDAR、时间戳和 IMU，配对成功后从队首移出。采集速率高于处理速率或两个传感器时间对不上时，应用队列可能积压。DDS 的历史深度约束的是中间件缓存，应用队列还要单独观察。 [输入队列和同步逻辑](../../localization/FAST_LIO/src/laserMapping.cpp)
- **固定数组与容器边界**。12 个 `720000` 元素的 `double` 统计数组合计约 `65.9 MiB` 静态空间。现有构建产物的 `ikdtree` 全局对象约 `76.3 MiB`，其中包含一个百万条目的定长重建日志队列。实际驻留内存取决于页面访问情况。LiDAR 回调每帧写 `s_plot11[scan_count]`，缺少越界保护，即使关闭运行日志也会写入。在连续收满 `10 Hz` 的情况下，约 `20 h` 会达到数组边界。匹配阶段另有两个 `100000` 元素的固定数组，并在清空 `laserCloudOri`、`corr_normvect` 后直接按下标写入，同样存在容器越界问题。 [固定数组及其访问](../../localization/FAST_LIO/src/laserMapping.cpp) · [重建日志定义](../../localization/FAST_LIO/include/ikd-Tree/ikd_Tree.h)

评估内存时应分进程观察 `fastlio_mapping`、`lio_bridge` 和 `relocalization`。建图的长期增长主要随局部树和全局占用体素数变化，预览与保存会带来额外峰值。导航的常驻开销主要随先验地图与索引大小变化，配准时还需计入拼接窗口和降采样的临时内存。
