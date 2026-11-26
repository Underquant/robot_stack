# 洗地全覆盖（rs_navigation）

`rs_coverage` 已并入 `rs_navigation`。导航配置、覆盖规划、运动控制在同一个包里，按职责分模块：

```
src/rs_navigation/
├── config/
│   ├── nav2_lowspeed.yaml        Nav2（全局规划、代价地图、collision_monitor …）
│   ├── controller_mppi.yaml
│   └── coverage.yaml             覆盖规划 + 运动控制参数（plan.* / motion.*）
├── behavior_trees/  launch/
├── rs_navigation/
│   ├── control/                  ── 纯 Python，无 ROS 依赖，可离线单测
│   │   ├── profile.py            S 型 / 梯形速度插值（静止 → 静止）
│   │   ├── pid.py                PI，积分限幅 + 条件积分防饱和
│   │   ├── friction.py           摩擦前馈（库仑·tanh + 粘滞）
│   │   └── segment_controller.py 双闭环段控制器
│   ├── coverage/
│   │   ├── boustrophedon.py      弓字形规划
│   │   ├── runner.py             任务状态机（步骤 → 动作、绕障、重试、跳过）
│   │   └── preview.py            离线预览
│   ├── geometry.py               代价地图视线检查、路径拉直、回归点
│   ├── fusion.py                 控制位姿 = 全局位姿 ⊕ 轮速增量
│   └── ros/                      ── 只做 ROS 接线
│       ├── coverage_node.py      订阅/发布/服务 + 50 Hz 控制循环
│       ├── region_box.py         RViz 可拖拽矩形框
│       └── viz.py                RViz 显示
└── test/                         test_control.py、test_boustrophedon.py
```

## 运动控制
每段（直线或原地转）都是“静止 → 静止”：

**上层：轨迹**
- `MotionProfile`：S 型（限加加速度 `j_max`）或梯形（`j_max <= 0`）速度插值，给出参考位置 s_ref(t)、速度 v_ff(t)、加速度 a_ff(t)
- 前馈：`v_ff + actuator_tau·a_ff + 摩擦前馈(v_ff)`

**下层：双闭环**
- 位置环
  - 纵向 P：`kp_s·(s_ref − s)`，限幅 `v_corr_max`
  - 横向过阻尼：`w = −k1·ψ − (k1/2ζ)²·e / v`，`zeta > 1` 不振荡
  - 旋转 P：`kp_yaw·(θ_ref − θ)`
- 速度环 PI（`/wheel/odom` 实测速度反馈），积分限幅 `i_v / i_w` + 输出饱和时停止积分

**辅助**
- 时延补偿：位姿按实测速度外推 `pose_latency`
- 时间缩放：落后参考 > `track_err_max`（被挡、collision_monitor 减速）→ 冻结曲线时间；累计 > `stall_time` → BLOCKED → 绕障
- 完成：曲线走完 + 到位 + 实测静止持续 `settle_time`

转移（去起点、区域之间）：Nav2 全局规划器只出路径，拉直成若干直线，由同一个段控制器“原地对正 + 直线”执行。不再交给 Nav2 控制器或行为树，起步方向就是规划路径的方向，不会先绕一圈。

## 离线测试结果（机器人模型：执行滞后 τ=0.12 s，位姿延迟 0.1 s，0.8 m/s）
| 项 | 结果 |
|---|---|
| 5 m 直线 | 过冲 < 1 mm，横向误差 < 1 mm |
| 原地 90° / 179° | 过冲 0.02° |
| 厂房 7.5×6 m 区域整轮清扫 | 79 步全部完成，6.4 min，最大横向误差 1 mm，转弯最大过冲 0.02° |
| 延迟/滞后估错（实际 0.2 s / 0.2 s，参数仍 0.1 / 0.12）| 行末过冲 4 cm，转弯过冲 4.7° → 按实测调 `pose_latency` / `actuator_tau` |

## 使用
```zsh
cov plan        # 按 RViz 框规划
cov start | pause | stop | corner | clear | state
cov speed 0.8   # 或 slow / normal / fast
ros2 param set /coverage motion.zeta 1.5          # 在线调参，从下一段起生效
ros2 run rs_navigation plan_preview maps/factory/factory.yaml --robot -2 -7 -o /tmp/cov.png
```

## 实车标定顺序
1. `actuator_tau`：给阶跃速度指令，看 `/wheel/odom` 到 63 % 的时间
2. `pose_latency`：`/global_pose` 时间戳与当前时间之差的典型值
3. `fc_v / fc_w`：慢慢增大指令直到车刚好起步，取该值
4. 速度环 `kp_v / ki_v`：从小往大，`/wheel/odom` 跟随无振荡为止
5. 横向 `k_heading / zeta`：直线摆动 → 加大 zeta；纠偏慢 → 加大 k_heading
