# Debug 记录：导航启动后原地摆动不执行（2026-11-29）

## 问题描述

车辆启动导航任务后，进入原地转向阶段，转到最后只剩很轻微的摆动——按理说此时已经基本对准、该切换到直行阶段了，但实际上一直停在这个状态，不再执行。

## 诊断过程

### 1. 现场数据

用户提供了两份材料：
- `robot_stack.zip`：完整代码仓库（含架构说明、诊断手册）
- `current_20261129_134506.zip`：当次测试的 ROS2 日志（`app/lidar/tf/nav/chassis/loc/lio` 各节点日志）+ 一份 ROS2 bag（`motion_20261129_134304`）

日志本身信息有限：`coverage_node` 在 INFO 级别只打印了 `PLANNED`→`RUNNING` 两条状态切换，没有转向/直行分段的细节；定位、底盘链路均正常（`relocalization` 顺利进入 `TRACKING`，底盘 `cmd_vel` 无掉线）。真正定位问题靠**解析 bag 里的原始话题数据**。

### 2. 解析 bag，还原真实时间线

bag 没有 `rosbag2_py`/`rclpy` 可用，手工按 CDR 格式解析了关键话题（`/coverage/state`、`/cmd_vel_out`、`/global_pose`），还原出的时间线：

| 时间段 | 现象 |
|---|---|
| 0~16s | 第一次原地转向：yaw 从 168.5° 转到 36.4°，`w` 恒为 -0.2 rad/s |
| 16~20s | 转向 DONE，进入直行，车前进约 0.17m |
| 20~99s（录制结束时仍如此） | 卡在第二次转向附近：yaw 在 36°~51° 之间来回摆动（标准差约 2.6°，峰峰值约 15.7°），`cmd_vel_out` 的角速度在 ±0.05~0.1 rad/s 反复变号（**46 次符号反转**），近 80 秒没有再前进一步，也没有被判定为堵转 |

这与用户描述的"转到最后只是很轻微的摆动，但不执行"完全吻合。

### 3. 定位代码版本与根因

代码仓库里带着两份说明文档（`诊断.md`、`11-29.md`），记录了这套"原地转向→直行"架构在 11-29 当天已经针对"原地摇摆"问题修过一轮：

- 引入 `kp_turn`（旋转 P 增益）+ `turn_delay`（执行延迟预测）替代旧的恒速 bang-bang 转向
- `yaw_tol` 从 0.02rad 放宽到 0.04rad
- `fusion.py` 加了 `fusion_global_weight` 低通融合，避免全局配准结果反复覆盖 IMU 积分航向

但这次新 bag 显示的摆动（±5~6°，持续近 80 秒）比上一轮修复时参照的 bag（文档记录 "±3°摆动、66次翻转"）更严重，说明代码仓库当前状态已经修过一轮、但没修全。

进一步比对代码发现，这次摆动**不是** `_turn_step`（原地转向段）的问题，而是 `_line_step`（直行段）内部一个单独的"原地对准"子分支：

```python
# segment_controller.py，修复前
if not drive and remain > p.goal_tol:
    # 原地对准：只用航向项，不让横向偏差项在原地"拧"
    w_corr = clamp(-p.lateral.kp_psi * psi if p.lateral else -1.8 * psi, -p.w_cmd, p.w_cmd)
```

这段逻辑用裸的比例控制（`kp_psi=1.8`），**没有** `_turn_step` 那套 `turn_delay` 执行延迟补偿。在真实的 0.3~0.5s 电机响应延迟下，这个分支重犯了 `_turn_step` 曾经犯过的同一个错误：指令翻转后车还要晚 0.3~0.5s 才真正响应，于是在 `align_tol`(20°)/`align_release`(11.5°) 两个阈值之间来回踏空，车就反复横跳在"该不该进入直行"的判定边界上。

即：**11-29 的那次修复只覆盖了 `_turn_step`，没有同步覆盖 `_line_step` 里同样需要延迟补偿的"原地对准"分支**，这是本次问题的直接根因。

### 4. 卡住检测本身也有漏洞

旧的卡住检测（`lag` 判断）只比较"这一步 `|err|` 是否比上一步小"：

```python
actual_derr = abs(err) - abs(self._last_yaw_err)
lag = ... and -actual_derr < expected_derr
```

车在目标附近来回摆动时，`|err|` 本来就会一会儿变大一会儿变小，偶然某一步比上一步略小就会让 `lag` 判 `False`，`frozen` 计时器被清零，`stall_time`（4秒）永远攒不满。这正是"持续在容差外摆动、却近 80 秒都不报堵转"的原因——不是没有卡住检测，是这种"持续振荡但单步偶尔变好"的模式会绕过它。

## 修复方案

在 `rs_navigation/control/segment_controller.py` 做了三处改动：

1. **根因修复**：抽出共享函数 `_delayed_turn_p()`，把 `_turn_step` 原有的延迟预测逻辑复用给 `_line_step` 的"原地对准"分支，两处的收敛行为统一。
   - 过程中发现并修正了一个符号 bug：`_delayed_turn_p` 的误差语义是"目标-当前"，而 `psi`（航向误差）是"当前-目标"，调用处需要传 `-psi`，否则会转向误差增大的方向（用闭环仿真复现过：不取负号时车会一直饱和转到 90°+ 收不回来）。

2. **align 状态切换防抖**：给 `_aligned` 的状态翻转加 `align_min_hold`（0.8s）最小保持时间，避免延迟期内的往返冲量刚好落在两个阈值间反复触发切换；同时修正了一个初始化副作用——`_align_hold` 初值要设成 `align_min_hold` 本身，否则段刚开始的 0.8 秒内即使误差已经很小也不会被判定为"已对准"，会拖慢正常收敛（回归测试 `test_line_converges_and_finishes` 的 mpc 边界 case 验证过这点）。

3. **振荡卡住检测**（双保险）：新增 `_osc_stuck()`，用滑动窗口判断"持续在容差外、且净收敛量不足"，取代只看单步变化的脆弱判断。
   - 中途发现并修正了一个设计缺陷：净收敛判断必须用**绝对**收敛量（按恒定角速度在窗口时间内应该走完的量），不能用相对初始误差的百分比——否则 179° 这种大角度目标的正常匀速转向会被误判为卡住（已用回归测试复现并修正）。

## 验证

- 补充了 4 个新的单元测试（`test_line_align_converges_under_actuator_delay`、`test_osc_stuck_detects_persistent_oscillation`、`test_osc_stuck_does_not_false_positive_on_large_target`、`test_turn_and_line_align_share_delay_compensation`），覆盖这次问题和修复过程中发现的两个具体坑点（符号 bug、相对/绝对收敛量误判）。
- 连同原有 6 个单元测试，共 10 项全部通过。
- 用这次 bag 的真实初始条件（约 26° 初始航向偏差 + 0.4s 执行延迟）跑闭环仿真复现：修复前会一直饱和摆动不收敛；修复后约 22 秒内平稳收敛到位，无振荡。

## 后续建议

- 下次改动涉及"原地对准 / 原地旋转"类控制逻辑时，注意 `_turn_step` 和 `_line_step` 的对准分支容易出现"修一个、忘另一个"的不对称状态——两者现在共用 `_delayed_turn_p()`，以后调参数只需要改一处（`motion.kp_turn`、`motion.turn_delay`）。
- 现场复测时建议同时录 `/global_pose`、`/cmd_vel_out`、`/coverage/state` 这三个话题，配合 `tools/diagnose.sh` 的分层排查表，能比只看节点日志更快定位到是哪一段卡住。
