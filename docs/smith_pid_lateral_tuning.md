# Smith-PID 横向控制器：原理与实车整定方案

## 为什么普通 PID 在纯滞后下会振荡

横向环的被控对象是**双积分 + 输入侧纯滞后**：

```
psi_dot(t) = w(t - θ)      e_dot(t) = v · psi(t)
E(s)/W(s) = v/s² · e^(-θs)
```

`θ ≈ 0.44 s`（链路延迟 0.42 s + 执行器约 0.02 s），控制周期 20 ms。
普通 PD 的相位裕度随带宽升高被 `e^(-θs)` 吃掉：当前 `kp_e=4 / kp_psi=1.8`
的真实相位裕度只有 **37°**；再提高增益就进入持续振荡。

FOPDT / Z-N / Cohen-Coon 那一套经验公式**不适用于这个对象**：对象无自衡、
没有稳态增益 K，三个公式的分母 K 读不出来。不要用它们整定这条回路。

## Smith 预估补偿原理

控制器每拍都保存"实际发给电机的 w"历史（限幅后的值）。过去 θ 秒内发出的
指令正在"途中"、尚未反映到测量位姿里。把这些指令按发出顺序积分，就能把
测量到的 `(e, psi)` 向前预测 θ 秒：

```
psi_pred = psi_meas + Σ(w_hist[k] · dt)       k = 最近 θ/dt 拍
e_pred   = e_meas   + Σ(v · psi_pred[k] · dt)
```

然后用 `(e_pred, psi_pred)` 做反馈。这样控制器"提前看到"在途指令的效果，
纯滞后被移出反馈环，等效对象变成**无延迟双积分**，可以用经典二阶极点配置整定。

额外内置**定位跳变抑制**：测量 e 相对模型外推值的单拍偏差超过
`jump_reject_tol` 时只接受阈值内的修正，避免 4~8 cm 的 global_pose 跳变
触发对不存在偏差的纠错（这是 12-12 14:17 那次摇摆的主因）。

## 参数说明（都是 `motion.lateral.*`）

| 参数 | 默认 | 含义 |
|---|---:|---|
| `kp_e` | 2.5 | 横向误差增益，整定时由 ωn 决定 |
| `kp_psi` | 1.8 | 航向误差增益，**不可为 0**（双积分+延迟无 D 项无稳定解） |
| `ki_e` | 0.15 | 通常保持 0；短段内积分来不及生效，还可能放大噪声 |
| `kd_e` | 0.0 | 保持 0；Smith 已提供相位超前，无需再微分 |
| `dead_time` | 0.44 | 输入侧纯滞后 θ (s) |
| `smith_enable` | true | 预测补偿开关；false 退化为普通 PID |
| `jump_reject_tol` | 0.02 | 定位跳变抑制阈值 (m)；<=0 关闭 |
| `pred_e_clamp` | 0.30 | 预测横偏限幅 (m)，防 θ 失配发散 |

## 整定表（v = 0.10 m/s，ζ = 1.0 临界阻尼）

补偿后闭环特征方程 `s² + kp_psi·s + kp_e·v = 0`，故：

```
ωn = √(kp_e · v)          ζ = kp_psi / (2√(kp_e·v))
kp_e = ωn² / v            kp_psi = 2ζ·ωn
```

| ωn (rad/s) | kp_e | kp_psi | 4/(ζωn) 整定时间 | Δθ 容忍 |
|---:|---:|---:|---:|---:|
| 0.6 | 3.6 | 1.2 | 6.7 s | ±0.83 s |
| 0.8 | 6.4 | 1.6 | 5.0 s | ±0.62 s |
| **1.0** | **10.0** | **2.0** | **4.0 s** | **±0.50 s** ← 推荐起步 |
| 1.5 | 22.5 | 3.0 | 2.7 s | ±0.33 s |
| 2.0 | 40.0 | 4.0 | 2.0 s | ±0.25 s |
| 3.0 | 90.0 | 6.0 | 1.3 s | ±0.17 s |

当前 `kp_e=4 / kp_psi=1.8` 反推 `ωn=0.63, ζ=1.42`（过阻尼、偏慢）。

"Δθ 容忍"是相位滞后约 0.5 rad (29°) 的粗略边界。中等增益下模型误差
±0.16 s 实测仍干净收敛；提高 ωn 时若延迟标定不准会先表现为轻微摆动。

## 实车步骤

1. **先确认定位稳定**。定位在 4~8 cm 跳时任何 PID 都压不住——那不是增益问题。
   如果 `app.log` 里还有 `pose settle timeout`，先处理定位再调参。

2. **在线切换并设保守参数**（下一段 `start_line()` 生效，不用重启节点）：

   ```bash
   ros2 param set /coverage motion.lateral_kind smith_pid
   ros2 param set /coverage motion.lateral.dead_time 0.44
   ros2 param set /coverage motion.lateral.jump_reject_tol 0.02
   ros2 param set /coverage motion.lateral.kp_e 10.0
   ros2 param set /coverage motion.lateral.kp_psi 2.0
   ros2 param set /coverage motion.lateral.ki_e 0.0
   ros2 param set /coverage motion.lateral.kd_e 0.0
   ```

3. **跑同一条 sweep**，记录 `line_stats.txt` 的 `rms_cross / max_abs_w / end_cross`，
   并确认 app.log 里 `lateral controller (re)created: kind=smith_pid`。
   **参数和轨迹必须在同一次 bag 里**——之前出现过两次日志错位。

4. **逐级放带宽**：平稳但收敛慢 → `kp_e=22.5 / kp_psi=3.0`（ωn=1.5）；
   还慢 → `40.0 / 4.0`（ωn=2.0）。每次只动一档，跑同一段对比。

5. **若出现摆动**：优先降回上一档；其次检查 `dead_time` 是否与实际延迟匹配
   （用 `delay_estimate.txt` 的 `lag_s` 核对）；再考虑把 `jump_reject_tol`
   调大到 0.03。不要用 `w_max` 掩盖振荡。

## 边界与风险

- `kp_psi` 通道是稳定性的支点，任何情况下不要设 0。
- 等待定位稳定的门控（`motion.settle_by_pose`）与本控制器独立，可同时开启；
  它自带定位质量自检，跳变时会自动退回纯计时放行。
- 若 θ 随工况大幅变化（例如速度改变导致延迟明显不同），固定 Smith 模型会失配；
  这时需要按速度分档设 `dead_time`，或上增益调度。
- 部署需重新编译：`colcon build --packages-select rs_navigation && source install/setup.bash`。
  install 目录是旧拷贝，不要手动覆盖文件。
