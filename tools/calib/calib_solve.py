#!/usr/bin/env python3
"""激光雷达 → 驱动轴心（base_footprint）外参标定求解。

用法:
  python3 tools/calib/calib_solve.py <bag目录> [--fastlio-config X.yaml] [--mount mount.yaml] [--apply]

输入话题: /Odometry (FAST-LIO, IMU 位姿)  /livox/imu  /cloud_registered  /calib/phase
          可选 /grinder/left_speed /grinder/right_speed（轮速诊断）

求解内容（全部在 FAST-LIO body=IMU 系中算，最后换到 livox_frame）:
  1. z 轴   : 原地旋转阶段陀螺仪平均角速度方向（= 车体竖直轴），与静止重力方向交叉校验
  2. 旋转中心: 原地旋转时世界中静止不动的车体点 c：R_k c + t_k = p（线性最小二乘）
             差速车纯旋转的瞬时中心 = 驱动轮轴中点 → base_footprint 的 x、y
  3. 高度   : 静止时点云拟合地面平面，把旋转中心沿 z 轴投影到地面
  4. x 轴   : 前进/后退阶段车体系下的运动方向（投影到与 z 轴垂直的平面）
  5. 诊断   : 直行时的偏航率（→ 走弧线的轮径不对称）、轮速 vs LIO 的距离/转角比例
"""
import argparse
import math
import shutil
import sys
from pathlib import Path

import numpy as np
import yaml


# ----------------------------------------------------------------------------- bag
def read_bag(path, topics):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = rosbag2_py.SequentialReader()
    storage = 'mcap' if any(Path(path).glob('*.mcap')) else 'sqlite3'
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id=storage),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(topics=[t for t in topics if t in types]))
    out = {t: [] for t in topics}
    while reader.has_next():
        topic, data, t = reader.read_next()
        out[topic].append((t * 1e-9, deserialize_message(data, get_message(types[topic]))))
    return out


def quat_to_R(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rot_angle(R):
    return math.acos(max(-1.0, min(1.0, (np.trace(R) - 1) / 2)))


def unit(v):
    return v / np.linalg.norm(v)


def phases_of(msgs, t_end):
    """[(name, t0, t1)]"""
    ph = [(t, m.data) for t, m in msgs]
    res = []
    for i, (t, n) in enumerate(ph):
        t1 = ph[i + 1][0] if i + 1 < len(ph) else t_end
        res.append((n, t, t1))
    return res


def in_phase(series, t0, t1, trim=0.0):
    return [(t, m) for t, m in series if t0 + trim <= t <= t1 - trim]


# ----------------------------------------------------------------------------- solve
def rotation_center(poses):
    """poses: [(R, t)] → 车体系中世界静止点 c 与世界点 p；返回 c, p, rms"""
    A, b = [], []
    for R, t in poses:
        A.append(np.hstack([R, -np.eye(3)]))
        b.append(-t)
    A, b = np.vstack(A), np.hstack(b)
    # 沿旋转轴方向不可观：加一个很弱的正则（拉向 0），之后再由地面平面确定高度
    reg = 1e-4 * np.eye(6)
    x = np.linalg.solve(A.T @ A + reg, A.T @ b)
    c, p = x[:3], x[3:]
    r = A @ x - b
    rms = math.sqrt(np.mean(r.reshape(-1, 3)[:, :2] ** 2) * 2)  # 近似水平残差
    return c, p, rms


def ground_plane(points, up, iters=300, thr=0.03, rng=np.random.default_rng(0)):
    """车体系点云 → 平面 (n, d) 满足 n·p + d = 0，n 与 up 同向"""
    h = points @ up
    cand = points[h < np.percentile(h, 30)]           # 只用最低的 30 % 点
    if len(cand) < 50:
        return None
    best, best_n = None, 0
    for _ in range(iters):
        s = cand[rng.choice(len(cand), 3, replace=False)]
        n = np.cross(s[1] - s[0], s[2] - s[0])
        if np.linalg.norm(n) < 1e-6:
            continue
        n = unit(n)
        if n @ up < 0:
            n = -n
        if n @ up < math.cos(math.radians(15)):
            continue
        d = -n @ s[0]
        inl = np.abs(cand @ n + d) < thr
        if inl.sum() > best_n:
            best_n, best = inl.sum(), inl
    if best is None:
        return None
    P = cand[best]
    c = P.mean(0)
    _, _, vt = np.linalg.svd(P - c)
    n = vt[2] if vt[2] @ up > 0 else -vt[2]
    return n, -n @ c, best_n


def rpy_from_R(R):
    return (math.atan2(R[2, 1], R[2, 2]), -math.asin(max(-1, min(1, R[2, 0]))), math.atan2(R[1, 0], R[0, 0]))


def load_fastlio_ext(path):
    cfg = yaml.safe_load(Path(path).read_text())
    m = {}
    for scope in ('/**', 'laser_mapping', '/laser_mapping'):
        m.update(cfg.get(scope, {}).get('ros__parameters', {}).get('mapping', {}))
    return np.array(m['extrinsic_R'], float).reshape(3, 3), np.array(m['extrinsic_T'], float)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ws = Path(__file__).resolve().parents[2]
    ap.add_argument('--fastlio-config', default=str(ws / 'src/third_party/FAST_LIO/config/mid360_rk3588.yaml'))
    ap.add_argument('--mount', default=str(ws / 'src/rs_bringup/config/mount.yaml'))
    ap.add_argument('--wheel-radius', type=float, default=0.153)
    ap.add_argument('--wheel-separation', type=float, default=0.765)
    ap.add_argument('--reduction', type=float, default=125.0)
    ap.add_argument('--apply', action='store_true', help='写入 mount.yaml（自动备份）')
    a = ap.parse_args()

    R_li, T_li = load_fastlio_ext(a.fastlio_config)          # p_imu = R_li p_lidar + T_li
    topics = ['/Odometry', '/livox/imu', '/cloud_registered', '/calib/phase',
              '/grinder/left_speed', '/grinder/right_speed']
    print(f'读取 {a.bag} ...')
    D = read_bag(a.bag, topics)
    if not D['/calib/phase'] or not D['/Odometry']:
        sys.exit('包里缺少 /calib/phase 或 /Odometry')
    t_end = D['/Odometry'][-1][0]
    P = {n: (t0, t1) for n, t0, t1 in phases_of(D['/calib/phase'], t_end)}
    odom = [(t, quat_to_R(m.pose.pose.orientation),
             np.array([m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z]))
            for t, m in D['/Odometry']]
    imu = [(t, np.array([m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z]),
            np.array([m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z]))
           for t, m in D['/livox/imu']]

    def sel(series, name, trim=0.0):
        t0, t1 = P[name]
        return [s for s in series if t0 + trim <= s[0] <= t1 - trim]

    report = []
    say = lambda s: (print(s), report.append(s))  # noqa: E731

    # ---- 1. z 轴：旋转陀螺仪 + 静止重力 ----
    gyro_axes = []
    for name, sgn in (('rotate_ccw', 1), ('rotate_cw', -1)):
        g = np.array([w for _, w, _ in sel(imu, name, trim=1.5)])
        gm = g.mean(0) * sgn
        gyro_axes.append(unit(gm))
        say(f'[{name}] 陀螺仪平均角速度 {np.linalg.norm(g.mean(0)):.3f} rad/s，轴(IMU系) {np.round(unit(gm), 4)}')
    z_rot = unit(gyro_axes[0] + gyro_axes[1])
    acc = np.array([f for n in P if n.startswith('static') for _, _, f in sel(imu, n, trim=0.5)])
    z_grav = unit(acc.mean(0))
    tilt = math.degrees(math.acos(min(1, z_rot @ z_grav)))
    say(f'z 轴(旋转) {np.round(z_rot, 4)}   z 轴(重力) {np.round(z_grav, 4)}   夹角 {tilt:.2f}°'
        + ('  ← 偏大：地面不平或车体旋转时晃动' if tilt > 1.0 else ''))
    z_b = z_rot

    # ---- 2. 旋转中心 ----
    centers = {}
    for name in ('rotate_ccw', 'rotate_cw'):
        poses = [(R, t) for _, R, t in sel(odom, name, trim=1.5)]
        total = sum(rot_angle(poses[i][0].T @ poses[i + 1][0]) for i in range(len(poses) - 1))
        c, p, rms = rotation_center(poses)
        c_perp = c - (c @ z_b) * z_b
        centers[name] = c_perp
        say(f'[{name}] 转过 {math.degrees(total):.0f}°  旋转中心(IMU系,水平) {np.round(c_perp, 4)}  残差 {rms * 100:.1f} cm')
        if math.degrees(total) < 300:
            say('   ⚠ 转角不足 300°，中心估计不可靠')
    c_mean = (centers['rotate_ccw'] + centers['rotate_cw']) / 2
    dc = np.linalg.norm(centers['rotate_ccw'] - centers['rotate_cw'])
    say(f'正反转中心差 {dc * 100:.1f} cm' + ('  ← 偏大：轮子打滑/万向轮拖拽，建议降低角速度重录' if dc > 0.03 else '  ✔'))

    # ---- 3. 地面高度 ----
    clouds = sel(D['/cloud_registered'], 'static_0', trim=1.0) or sel(D['/cloud_registered'], 'static_1')
    from sensor_msgs_py import point_cloud2
    pts_b = []
    for t, m in clouds[:20]:
        k = min(range(len(odom)), key=lambda i: abs(odom[i][0] - t))
        R, tt = odom[k][1], odom[k][2]
        w = np.array([[p[0], p[1], p[2]] for p in point_cloud2.read_points(m, ('x', 'y', 'z'), skip_nans=True)])
        if len(w):
            pts_b.append((w - tt) @ R)                 # 世界 → 车体(IMU)系
    pl = ground_plane(np.vstack(pts_b), z_b) if pts_b else None
    if pl is None:
        say('⚠ 未拟合出地面，高度沿用旧值')
        h = None
    else:
        n, d, cnt = pl
        h = n @ c_mean + d                             # 旋转中心离地高度
        say(f'地面平面法向 {np.round(n, 4)}（与 z 轴夹角 {math.degrees(math.acos(min(1, n @ z_b))):.2f}°），'
            f'内点 {cnt}，IMU 离地 {d:.3f} m')
        c_mean = c_mean - h * z_b
    c_b = c_mean                                       # base 原点（IMU 系）

    # ---- 4. x 轴：直行方向 ----
    dirs = []
    for name, sgn in (('forward', 1), ('backward', -1)):
        seg = sel(odom, name, trim=1.0)
        if len(seg) < 5:
            continue
        v = np.zeros(3)
        for (t0, R0, p0), (t1, R1, p1) in zip(seg[:-1], seg[1:]):
            # 原点轨迹：p + R c
            v += R0.T @ ((p1 + R1 @ c_b) - (p0 + R0 @ c_b))
        v *= sgn
        v -= (v @ z_b) * z_b
        dirs.append(unit(v))
        R0, R1 = seg[0][1], seg[-1][1]
        dyaw = math.degrees(rot_angle(R0.T @ R1))
        dist = np.linalg.norm((seg[-1][2] + R1 @ c_b) - (seg[0][2] + R0 @ c_b))
        say(f'[{name}] 方向(IMU系) {np.round(unit(v), 4)}  距离 {dist:.2f} m  航向变化 {dyaw:.2f}°'
            + (f'  → 弧线半径约 {dist / math.radians(dyaw):.0f} m' if dyaw > 0.3 else ''))
    if not dirs:
        sys.exit('缺少 forward/backward 数据')
    x_b = unit(sum(dirs))
    if len(dirs) == 2:
        say(f'前进/后退方向差 {math.degrees(math.acos(min(1, dirs[0] @ dirs[1]))):.2f}°')
    y_b = unit(np.cross(z_b, x_b))
    x_b = np.cross(y_b, z_b)
    R_ib = np.column_stack([x_b, y_b, z_b])           # base 轴在 IMU 系

    # ---- 换到 livox_frame ----
    R_lb = R_li.T @ R_ib
    t_lb = R_li.T @ (c_b - T_li)
    roll, pitch, yaw = rpy_from_R(R_lb)
    say('')
    say('================ 结果（mount.yaml 约定：base 在 livox_frame 中）================')
    say(f'base_in_lidar:     [{t_lb[0]:.4f}, {t_lb[1]:.4f}, {t_lb[2]:.4f}]')
    say(f'base_rpy_in_lidar: [{roll:.5f}, {pitch:.5f}, {yaw:.5f}]   '
        f'(deg: {math.degrees(roll):.2f}, {math.degrees(pitch):.2f}, {math.degrees(yaw):.2f})')
    old = yaml.safe_load(Path(a.mount).read_text())
    ob, orpy = np.array(old['base_in_lidar']), np.array(old['base_rpy_in_lidar'])
    say(f'旧值: base_in_lidar {ob.tolist()}  rpy {orpy.tolist()}')
    say(f'差异: 平移 {np.round((t_lb - ob) * 100, 1).tolist()} cm   yaw {math.degrees(yaw - orpy[2]):.2f}°')
    R_bl = R_lb.T
    say(f'（等价：雷达在 base 中位置 {np.round(-R_bl @ t_lb, 4).tolist()}，车头方向偏航 {math.degrees(-yaw):.2f}°）')

    # ---- 5. 轮速诊断 ----
    L, Rr = D['/grinder/left_speed'], D['/grinder/right_speed']
    if L and Rr:
        k = 2 * math.pi * a.wheel_radius / 60 / a.reduction
        def wheel_int(name):
            t0, t1 = P[name]
            l = [(t, m.data * k) for t, m in L if t0 <= t <= t1]
            r = [(t, m.data * k) for t, m in Rr if t0 <= t <= t1]
            n = min(len(l), len(r))
            if n < 3:
                return None
            tl = np.array([x[0] for x in l[:n]]); vl = np.array([x[1] for x in l[:n]]); vr = np.array([x[1] for x in r[:n]])
            dt = np.diff(tl)
            return float(np.sum((vl[:-1] + vr[:-1]) / 2 * dt)), float(np.sum((vr[:-1] - vl[:-1]) / a.wheel_separation * dt)), float(np.mean(vl)), float(np.mean(vr))
        say('')
        say('================ 轮速诊断（/grinder/*_speed，与 LIO 对比）================')
        for name in ('forward', 'backward'):
            w = wheel_int(name)
            seg = sel(odom, name)
            if w and len(seg) > 2:
                lio = np.linalg.norm((seg[-1][2] + seg[-1][1] @ c_b) - (seg[0][2] + seg[0][1] @ c_b))
                say(f'[{name}] 轮速距离 {abs(w[0]):.3f} m / LIO {lio:.3f} m → wheel_radius 建议 × {lio / max(1e-6, abs(w[0])):.4f}'
                    f'   左右轮反馈均值 {w[2]:.4f} / {w[3]:.4f} m/s')
        for name in ('rotate_ccw', 'rotate_cw'):
            w = wheel_int(name)
            seg = sel(odom, name)
            if w and len(seg) > 2:
                lio = sum(rot_angle(seg[i][1].T @ seg[i + 1][1]) for i in range(len(seg) - 1))
                say(f'[{name}] 轮速转角 {math.degrees(abs(w[1])):.0f}° / LIO {math.degrees(lio):.0f}° → '
                    f'wheel_separation 建议 × {abs(w[1]) / max(1e-6, lio):.4f}（打滑会偏大，仅供参考）')
        say('说明：直行时左右轮反馈相同但 LIO 航向在变 → 左右轮实际直径/驱动器增益不一致（机械原因），'
            '控制器能闭环纠正；若反馈本身不同 → 驱动器速度环问题')

    out = Path(a.bag) / 'calib_result.txt'
    out.write_text('\n'.join(report) + '\n')
    print(f'\n报告已保存 {out}')
    if a.apply:
        mp = Path(a.mount)
        shutil.copy(mp, mp.with_suffix('.yaml.bak'))
        old['base_in_lidar'] = [round(float(x), 4) for x in t_lb]
        old['base_rpy_in_lidar'] = [round(float(x), 5) for x in (roll, pitch, yaw)]
        txt = mp.read_text().splitlines()
        new = []
        for line in txt:
            if line.startswith('base_in_lidar:'):
                line = f'base_in_lidar: {old["base_in_lidar"]}'
            elif line.startswith('base_rpy_in_lidar:'):
                line = f'base_rpy_in_lidar: {old["base_rpy_in_lidar"]}'
            new.append(line)
        mp.write_text('\n'.join(new) + '\n')
        print(f'已写入 {mp}（备份 {mp.with_suffix(".yaml.bak")}）；重新 colcon build rs_bringup 或 --symlink-install 下重启 tf 模块生效')


if __name__ == '__main__':
    main()
