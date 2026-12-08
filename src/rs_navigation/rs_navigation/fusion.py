"""控制用位姿融合（纯 Python）：最近一次全局位姿 ⊕ 之后的 IMU 角速度积分航向。

2026-11-29 架构调整：不再用 /wheel/odom 做高频位姿外推（原因：电机控制协议优先保证
cmd_vel 的执行，轮速反馈这条支路延迟/频率都让不出更多带宽；现在 coverage 也不再做
纵向速度闭环，不需要轮速反馈当速度测量）。改为只用 IMU 角速度积分航向（高频、不占
串口带宽），位置仍锚定在最近一次 /global_pose（~10Hz）不做外推——因为纵向速度恒定
给定，位置误差由"走的时间"而非"位置外推"来判定（见 segment_controller 的 _line_step
用全局位姿直接算横向误差，不依赖高频位置估计）。

接口保留 velocity 属性（恒返回 0, imu_yaw_rate）是为了兼容 coverage_node 旧调用点，
新版 segment_controller 已不使用测量速度做闭环，只用于完成判定时的"是否静止"参考。
"""
import math
from collections import deque


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class PoseFusion:
    def __init__(self, max_pair_dt=0.1, history=200, global_weight=0.15):
        self.max_pair_dt = max_pair_dt
        self.global_weight = global_weight    # 新全局配准覆盖累积 yaw 的权重（0~1，越小越信任 IMU 积分）
        self.imu = deque(maxlen=history)      # (t, yaw_rate)
        self.anchor_t = None                  # 最近一次 /global_pose 的时刻
        self.anchor_yaw = 0.0                  # 融合后的 yaw（积分起点）
        self.global_pose = None
        self.global_t = None
        self._yaw_acc = 0.0                   # 从 anchor_t 起累计的 IMU 积分量

    def add_wheel(self, t, x, y, yaw, v, w):
        """兼容旧接口名：不再使用轮速，保留空实现避免调用方逐一改名。"""
        pass

    def add_imu(self, t, yaw_rate):
        self.imu.append((t, yaw_rate))
        if self.anchor_t is not None and t >= self.anchor_t:
            dt = t - (self.imu[-2][0] if len(self.imu) >= 2 else self.anchor_t)
            if 0.0 < dt < 0.5:
                self._yaw_acc += yaw_rate * dt

    def add_global(self, t, x, y, yaw):
        """2026-11-29 修复：原地旋转"一直转、状态不收敛"的根因就在这里——之前每次收到
        /global_pose 都无条件把 anchor_yaw 重置成本次配准的 yaw、清空 IMU 积分量。
        relocalization 在 scheduled 模式下配准不是恒定节奏，车快速旋转时配准结果本身
        滞后/带噪声，于是每次新 /global_pose 一来，刚刚转过的角度就被"报告的 yaw"
        覆盖掉重新开始积分，_turn_step 算出来的误差在"真实转了多少"和"配准报告转了
        多少"之间来回跳，永远收不到 yaw_tol 容差内。直行段用的是 (x,y) 不受影响，
        只有依赖这段 yaw 融合的旋转段会卡——这也是为什么只旋转不前进时才复现。
        修复：全局位姿到达时，不是简单覆盖，而是把"本次 IMU 积分值"和"全局配准给出的
        yaw"做加权融合（低通），参考 relocalization 自己的 tf_smoothing 思路——全局
        配准只占一小部分权重，不允许单次配准结果把刚转过的角度直接抹掉。
        """
        self.global_pose, self.global_t = (x, y, yaw), t
        if self.anchor_t is None:
            fused_yaw = yaw                      # 第一次，没有累积量可参考
        else:
            imu_yaw = wrap(self.anchor_yaw + self._yaw_acc)   # IMU 积分认为现在的 yaw
            fused_yaw = wrap(imu_yaw + self.global_weight * wrap(yaw - imu_yaw))
        self.anchor_t, self.anchor_yaw = t, fused_yaw
        self._yaw_acc = 0.0

    @property
    def velocity(self):
        """返回 (0, 平滑后的 IMU 角速度)。

        2026-12-07：原来直接返回最近一帧瞬时角速度，喂给 _delayed_turn_p 的
        e_pred = err - w_meas*turn_delay（turn_delay=0.4s）。IMU 单帧噪声大，
        乘上 0.4s 后被放大成 ±0.04~0.12rad 的预测抖动，在 yaw_tol=0.04 附近
        表现为反复翻号、永远稳不住（app.log 里 turn 段 178 次 oscillation-stuck）。
        改成最近 0.1s 滑动平均（约 5 帧 @50Hz），既能反映真实转向速率，又滤掉
        单帧尖峰；窗口短，不引入额外相位滞后。
        """
        if not self.imu:
            return 0.0, 0.0
        t_last = self.imu[-1][0]
        acc = 0.0
        n = 0
        for t, yaw_rate in self.imu:
            if t_last - t <= 0.1:
                acc += yaw_rate
                n += 1
        return 0.0, acc / n if n else self.imu[-1][1]

    @property
    def wheel_time(self):
        """沿用旧属性名供 coverage_node 的超时判断复用；语义改为"IMU 最近一次数据时刻"。"""
        return self.imu[-1][0] if self.imu else None

    def pose(self):
        """返回 (x, y, yaw, source)。x/y 直接用最近一次全局位姿（不外推，纵向不闭环不需要）；
        yaw 用 IMU 积分修正（填补 /global_pose 10Hz 之间的空档，供横向控制器高频使用）。
        source: fused | global | None。"""
        if self.global_pose is None:
            return None
        gx, gy, gyaw = self.global_pose
        if self.anchor_t is not None and self.imu:
            return gx, gy, wrap(self.anchor_yaw + self._yaw_acc), 'fused'
        return gx, gy, gyaw, 'global'
