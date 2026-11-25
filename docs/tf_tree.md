# `rs_bringup/rs_localization` TF tree 技术文档

本文说明 `src/rs_bringup/rs_localization` 在 ROS 2 Humble 中建立的 TF tree、每条变换的发布者和时间属性，并给出建图、导航和故障排查方法。内容以当前代码为准，适用于默认 frame 名称和自定义 `base_frame`、`imu_frame`、`mount_config` 的运行方式。

## 1. 阅读约定

本文使用 `parent → child` 表示 TF 的父坐标系到子坐标系。ROS TF 保存的是子坐标系原点和轴在父坐标系中的位姿。矩阵记为 `^parentT_child`，点坐标满足：

```text
p_parent = ^parentT_child · p_child
```

因此，`base_footprint → livox_frame` 表示 LiDAR 的位姿由底盘坐标系描述。它不表示点云一定以 `base_footprint` 为 frame 发布。

## 2. Frame 清单

| Frame | 作用 | 来源或约束 |
| --- | --- | --- |
| `map` | 全局地图坐标系，Nav2 的全局 frame。先验点云、导航加载的占据栅格和 `/global_pose` 约定使用此 frame。 | 建图时由 `lio_bridge` 与 `odom` 重合。导航时由 `relocalization` 通过配准建立到 `odom` 的修正。 |
| `odom` | FAST-LIO 会话内的局部里程计坐标系。点云从 `camera_init` 改写为 `odom` 时，代码假定两者原点和轴一致。 | `lio_bridge` 的动态发布。 |
| `base_footprint` | 机器人底盘参考坐标系，也是 Nav2 默认的 `robot_base_frame`。 | `base_frame` 启动参数，默认值为 `base_footprint`。 |
| `livox_frame` | MID-360 的 LiDAR 坐标系。 | `mount.yaml` 的 `lidar_frame`，默认值为 `livox_frame`。 |
| `imu_link` | FAST-LIO 使用的 IMU 坐标系。 | `imu_frame` 启动参数，默认值为 `imu_link`。 |
| `camera_init` | FAST-LIO `/Odometry` 和 `cloud_registered` 输入消息中的固定原点。 | 只作为消息 `header.frame_id` 使用，`lio_bridge` 不广播 `camera_init` 的 TF。 |
| `body` | FAST-LIO `/Odometry` 输入消息中的子 frame。 | 只用于输入校验。`lio_bridge` 要求其值为 `body`，但不会广播 `camera_init → body`。 |

默认情况下，`map`、`odom`、`base_footprint`、`livox_frame` 和 `imu_link` 构成 TF tree。`camera_init` 和 `body` 不应被当作可查询的 TF frame。

## 3. 建图模式

启动命令：

```bash
ros2 launch rs_bringup/rs_localization mapping.launch.py
```

建图模式的预期 TF tree 如下：

```mermaid
flowchart TD
    MAP[map] -->|/tf 动态发布<br/>单位变换| ODOM[odom]
    ODOM -->|/tf 动态发布<br/>FAST-LIO 位姿| BASE[base_footprint]
    BASE -->|/tf_static<br/>mount.yaml| LIDAR[livox_frame]
    LIDAR -->|/tf_static<br/>FAST-LIO extrinsic_R/T| IMU[imu_link]
```

### 3.1 `base_footprint → livox_frame`

`mid360_mount.launch.py` 读取 `mount.yaml`。配置中的：

- `base_in_lidar` 是底盘原点在 LiDAR 坐标系中的位置，单位为米。
- `base_rpy_in_lidar` 是底盘轴在 LiDAR 坐标系中的姿态，单位为弧度。

代码先构造 `^livox_frameT_base_footprint`，再求逆后以 `base_footprint` 为父 frame 发布 `base_footprint → livox_frame`。这条变换由 `tf2_ros/static_transform_publisher` 发布到 `/tf_static`。

当 `mount.yaml` 中 `enabled: false`，启动文件不会发布这两条安装变换。此时必须由 URDF、robot_state_publisher 或其他节点提供同名变换。若 `imu_frame == base_frame`，启动文件也不会创建安装 TF，`lio_bridge` 会直接使用同一个 frame。若 `lidar_frame` 与 `base_frame` 或 `imu_frame` 重名，启动会直接报错。

### 3.2 `livox_frame → imu_link`

FAST-LIO 配置中的外参满足：

```text
p_imu = extrinsic_R · p_lidar + extrinsic_T
```

这表示代码中的 `extrinsic_R`、`extrinsic_T` 将 LiDAR 点变换到 IMU。TF 需要保存子 frame 在父 frame 中的位姿，因此启动文件发布的是该关系的逆变换 `livox_frame → imu_link`，同样位于 `/tf_static`。

使用 `mid360_mount.launch.py` 时，`mapping.extrinsic_est_en` 必须为 `false`。这保证 TF 中的 LiDAR-IMU 外参与 FAST-LIO 使用的固定外参一致，并防止估计外参和静态 TF 同时存在。

### 3.3 `odom → base_footprint`

`lio_bridge` 订阅 FAST-LIO 的 `Odometry`。它只接受：

```text
message.header.frame_id == "camera_init"
message.child_frame_id == "body"
```

代码将消息位姿解释为 `^odomT_imu`。这是因为 `odom` 使用与 FAST-LIO `camera_init` 相同的固定原点。随后通过 TF 查询 `^imuT_base`，并计算：

```text
^odomT_base = ^odomT_imu · ^imuT_base
```

查询使用 `lookupTransform(imu_frame, base_frame, TimePointZero)`，因此必须先能在 TF buffer 中找到 `base_frame → imu_frame` 的刚性变换。计算结果由 `lio_bridge` 以当前 FAST-LIO 时间戳动态发布到 `/tf`，同时写入 `/odom`：

```text
/odom.header.frame_id   = "odom"
/odom.child_frame_id     = base_frame
```

### 3.4 `map → odom`

建图时，`lio_bridge` 发布单位变换：

```text
^mapT_odom = I
```

这条消息仍然是动态 TF，发布到 `/tf`，不是 `/tf_static`。建图期间 `map` 和 `odom` 使用同一个 FAST-LIO 原点，里程计漂移会累积在地图中。

## 4. 导航模式

启动命令示例：

```bash
ros2 launch rs_bringup/rs_localization navigation.launch.py \
  pcd_path:=/absolute/path/to/map_TIMESTAMP.pcd
```

### 4.1 尚未定位成功

按默认安装配置启动导航时，`lio_bridge` 仍然发布 `odom → base_frame`，`mid360_mount` 仍然发布两条静态安装变换。`lio_bridge` 在导航模式下不会发布 `map → odom`。因此定位尚未成功时，树是断开的：

```mermaid
flowchart TD
    ODOM[odom] -->|/tf| BASE[base_footprint]
    BASE -->|/tf_static| LIDAR[livox_frame]
    LIDAR -->|/tf_static| IMU[imu_link]
    MAP[map]
```

`relocalization` 会发布先验地图点云，但不会在没有有效配准结果时发布 `map → odom`。`/localization/ready` 此时为 `false`，导航启动流程会等待该状态。

### 4.2 定位成功后

KISS-Matcher 给出初值，small_gicp 验证通过后，`relocalization` 保存 `^mapT_odom`，并在每次接收到有效 `/odom` 时发布：

```text
map → odom  on /tf
```

导航期间的完整树为：

```mermaid
flowchart TD
    MAP[map] -->|/tf 动态发布<br/>KISS-Matcher + small_gicp 修正| ODOM[odom]
    ODOM -->|/tf 动态发布<br/>FAST-LIO 位姿| BASE[base_footprint]
    BASE -->|/tf_static<br/>mount.yaml| LIDAR[livox_frame]
    LIDAR -->|/tf_static<br/>FAST-LIO extrinsic_R/T| IMU[imu_link]
```

`relocalization` 不重新发布 `odom → base_frame`，只发布 `map → odom`。机器人在地图中的位姿由两条动态变换组合得到：

```text
^mapT_base = ^mapT_odom · ^odomT_base
```

代码将相同结果写入 `/global_pose`，其 `header.frame_id` 为 `map`，姿态代表 `base_frame` 在 `map` 中的位置。

当 GICP 连续失败达到阈值，或最近一次有效配准超过 `tracking_timeout`，定位节点会停止继续发布 `map → odom`，将 `/localization/ready` 设为 `false`，并重新执行全局配准。此时应用应重新等待有效定位后再使用 `map` 下的导航数据。

## 5. TF 发布者与话题

| 变换 | 发布者 | 话题 | 时间属性 | 关键代码或配置 |
| --- | --- | --- | --- | --- |
| `base_frame → lidar_frame` | `base_to_mid360` | `/tf_static` | 静态 | [`mid360_mount.launch.py`](../launch/mid360_mount.launch.py)、[`mount.yaml`](../config/mount.yaml) |
| `lidar_frame → imu_frame` | `mid360_to_imu` | `/tf_static` | 静态 | [`mid360_mount.launch.py`](../launch/mid360_mount.launch.py)、FAST-LIO `mapping.extrinsic_R/T` |
| `odom → base_frame` | `lio_bridge` | `/tf` | FAST-LIO `/Odometry` 的消息时间戳 | [`lio_bridge.cpp`](../src/lio_bridge.cpp) |
| `map → odom`，建图 | `lio_bridge` | `/tf` | FAST-LIO `/Odometry` 的消息时间戳 | `mapping: true` 时发布单位变换 |
| `map → odom`，导航 | `relocalization` | `/tf` | 当前 `/odom` 的消息时间戳 | 仅在配准有效且未超时后发布 |

FAST-LIO 启动参数由 [`bringup_common.py`](../launch/bringup_common.py) 强制设置 `publish.tf_en: false`。因此不要把 FAST-LIO 视为本包核心 TF 的第二个发布者。FAST-LIO 仍然发布 `/Odometry` 和 `cloud_registered`，但这两个消息中的 frame ID 不会自动生成同名 TF。

## 6. 与点云、Nav2 的关系

`lio_bridge` 收到 `cloud_registered` 后，只在满足 `header.frame_id == "camera_init"` 时接受，并将消息 frame 改为 `odom`。代码没有对点坐标再次做几何变换，原因是本包把 `camera_init` 和 `odom` 定义为同一固定原点。

导航中的 `pointcloud_to_laserscan` 使用：

```text
cloud_in:    /registered_scan
target_frame: base_frame
```

所以 `/registered_scan` 从 `odom` 转到 `base_frame` 时，必须存在有效的 `odom → base_frame`。局部代价地图使用 `odom`，全局代价地图使用 `map`，两者都要求完整树已经可查询。

默认 [`nav2_params.yaml`](../config/nav2_params.yaml) 使用：

```yaml
global_frame: map
robot_base_frame: base_footprint
```

如果通过 `base_frame:=robot_base` 修改底盘 frame，也必须在 Nav2 参数中同步修改 `robot_base_frame`，否则 Nav2 会继续查询 `base_footprint`。

## 7. 检查命令

### 7.1 查看整棵树

```bash
ros2 run tf2_tools view_frames
```

该命令会生成当前 ROS graph 的 TF 报告。建图或定位成功后，报告中应能看到：

```text
map → odom → base_footprint → livox_frame → imu_link
```

### 7.2 查询静态安装关系

```bash
ros2 run tf2_ros tf2_echo base_footprint livox_frame
ros2 run tf2_ros tf2_echo livox_frame imu_link
```

如果查询失败，先检查 `mount_config`、`base_frame`、`imu_frame` 和 `fastlio_config`。当 `mount.yaml` 禁用时，确认另一个节点确实发布了这些静态关系。

### 7.3 查询动态关系

```bash
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 run tf2_ros tf2_echo map odom
ros2 topic echo /localization/ready --qos-durability transient_local
```

导航刚启动时 `map odom` 查询失败是预期现象，直到 `/localization/ready` 变为 `true` 并完成第一次有效配准。建图模式下，`map odom` 应为单位变换。

### 7.4 检查底层消息 frame

```bash
ros2 topic echo /Odometry --once
ros2 topic echo /cloud_registered --once
ros2 topic echo /odom --once
ros2 topic echo /registered_scan --once
```

预期值如下：

| 消息 | 预期 frame |
| --- | --- |
| FAST-LIO `/Odometry` | `header.frame_id: camera_init`，`child_frame_id: body` |
| FAST-LIO `/cloud_registered` | `header.frame_id: camera_init` |
| `lio_bridge` `/odom` | `header.frame_id: odom`，`child_frame_id: base_frame` |
| `lio_bridge` `/registered_scan` | `header.frame_id: odom` |

## 8. 常见故障

| 现象 | 原因和处理 |
| --- | --- |
| `lio_bridge` 持续提示等待 base 与 IMU 的刚性变换 | `/tf_static` 中缺少 `base_frame → imu_frame` 的可查询链路。检查 `base → lidar → imu` 两条静态变换，或确认 `mount.yaml` 是否被禁用。 |
| `map → odom` 在导航中始终不存在 | 尚未通过全局配准、PCD 路径错误、实时扫描与先验地图重叠不足，或定位超时后正在恢复。先检查 `/localization/ready` 和 `/registered_scan`。 |
| 出现两条不同的 `base → livox_frame` 或 `livox_frame → imu_link` | `mount.yaml` 启用时又由 URDF 或其他节点发布了同名关系。只保留一个静态 TF 权威来源。 |
| Nav2 报告找不到 `map → base_footprint` | 该组合依赖 `map → odom` 和 `odom → base_footprint` 两条边。确认定位已经 ready，并检查 `odom → base_frame` 是否持续更新。 |
| RViz 中点云能在 `odom` 显示，但切到 `map` 后消失 | 定位尚未建立 `map → odom`，或 RViz 使用的 Fixed Frame 与消息 frame 不一致。先用 `odom` 检查传感器链路，定位成功后再切换到 `map`。 |
| 静态外参存在但 FAST-LIO 数据拒绝 | `lio_bridge` 严格检查输入是否为 `camera_init → body`，并检查时间戳是否非零。修正 FAST-LIO 输出配置，不要通过增加无关 TF 来绕过消息校验。 |

## 9. 相关实现

- [`bringup_common.py`](../launch/bringup_common.py) 组合 FAST-LIO、安装 TF 和 `lio_bridge`。
- [`mid360_mount.launch.py`](../launch/mid360_mount.launch.py) 读取安装参数并发布两条静态变换。
- [`lio_bridge.cpp`](../src/lio_bridge.cpp) 将 FAST-LIO 位姿转换为 `odom → base_frame`，并在建图模式发布单位 `map → odom`。
- [`relocalization.cpp`](../src/relocalization.cpp) 计算并发布导航模式的 `map → odom`。
- [`frames.hpp`](../src/frames.hpp) 统一填写 TF 的父 frame、子 frame 和时间戳。
- [`nav2_params.yaml`](../config/nav2_params.yaml) 定义 Nav2 使用的 `map`、`odom` 和机器人底盘 frame。



---

## 10. robot_ws 重构后的变化（以此为准）

### 10.1 odom 原点
旧版把 `camera_init`（首帧 IMU 位姿）直接当 `odom`。现在：

```text
^odomT_camera_init = ^baseT_imu                       （首帧时 base 与 odom 重合）
^odomT_base        = ^odomT_camera_init · ^camera_initT_imu · (^baseT_imu)^-1
p_odom             = ^odomT_camera_init · p_camera_init   （/registered_scan 逐点变换）
```

效果：机器人静止启动时 `odom→base_footprint` 为单位阵、z≈0；局部 costmap、pointcloud_to_laserscan 的高度阈值以地面为基准。
`odom_at_imu:=true` 时 `^odomT_camera_init = I`，与旧版完全一致。

> 旧版导出的地图（PCD/PGM 原点在 IMU 处）仍可用于重定位，配准会自动吸收原点差；
> 但重新建图时 `map_export.yaml` 的 `projection.min_z` 应以地面为基准（默认改为 0.15）。

### 10.2 失定位时的 map→odom

| 状态 | map→odom TF | /global_pose | /localization/ready |
|---|---|---|---|
| 从未定位 | 不发布 | 不发布 | false |
| 跟踪中 | 每帧 /odom 以最新配准结果发布 | 发布 | true |
| 失定位（重新全局配准中） | `hold_tf_when_lost=true`：以最后有效值继续发布；false：停止（旧行为） | 停止 | false |
| 时间回跳 | 清空，不发布 | 停止 | false |

全局配准成功后直接切换为新的 `map→odom`。速度门控 (`cmd_vel_localized → cmd_vel`) 仍只在 ready=true 时放行，所以保持 TF 不会让机器人在失定位时继续自主运动。

### 10.3 发布者汇总

| 变换 | 发布者 | 备注 |
|---|---|---|
| `base_footprint → livox_frame`、`livox_frame → imu_link` | `mid360_mount.launch.py`（static） | 不再依赖 `tf_transformations` |
| `odom → base_footprint` | `rs_localization/lio_bridge` | FAST-LIO `/Odometry` 时间戳 |
| `map → odom`（建图） | `lio_bridge` | 单位阵 |
| `map → odom`（导航） | `rs_localization/relocalization` | 见 10.2 |
| `camera_init → body` | 无 | FAST-LIO `publish.tf_en:=false` |
