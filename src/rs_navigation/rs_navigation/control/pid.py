"""带积分防饱和的 PI 控制器。

防饱和两层：
  1. 积分项本身限幅（i_limit）
  2. 条件积分：输出已饱和且误差仍朝饱和方向推时，本周期不累积积分
"""


def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


class PI:
    def __init__(self, kp=0.0, ki=0.0, i_limit=0.0, out_limit=None):
        self.kp, self.ki = float(kp), float(ki)
        self.i_limit = abs(float(i_limit))
        self.out_limit = None if out_limit is None else abs(float(out_limit))
        self.i = 0.0

    def reset(self):
        self.i = 0.0

    def update(self, err, dt, ff=0.0):
        p = self.kp * err
        i_new = clamp(self.i + self.ki * err * dt, -self.i_limit, self.i_limit)
        u = ff + p + i_new
        if self.out_limit is not None:
            u_sat = clamp(u, -self.out_limit, self.out_limit)
            if u != u_sat and (u - u_sat) * err > 0.0:
                i_new = self.i                      # 条件积分：饱和时不再累积
            self.i = i_new
            return clamp(ff + p + self.i, -self.out_limit, self.out_limit)
        self.i = i_new
        return u
