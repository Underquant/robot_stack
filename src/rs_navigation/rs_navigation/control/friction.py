"""摩擦前馈：库仑 + 粘滞，库仑项用 tanh 平滑过零，避免低速抖动。

输出单位与指令一致（线速度 m/s / 角速度 rad/s），等效于补偿底盘死区：
    u_ff = coulomb · tanh(ref / eps) + viscous · ref
仿真里 Gazebo 差速插件没有死区，默认 0；实车按“刚好能起步的最小指令”标定 coulomb。
"""
import math


class FrictionFF:
    def __init__(self, coulomb=0.0, viscous=0.0, eps=0.02):
        self.coulomb, self.viscous, self.eps = float(coulomb), float(viscous), max(float(eps), 1e-4)

    def __call__(self, ref):
        if self.coulomb == 0.0 and self.viscous == 0.0:
            return 0.0
        return self.coulomb * math.tanh(ref / self.eps) + self.viscous * ref
