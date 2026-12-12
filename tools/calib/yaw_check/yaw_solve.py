#!/usr/bin/env python3
"""偏航（蟹行）检查求解。

用法:
  python3 tools/calib/yaw_check/yaw_solve.py <bag目录> [--mount mount.yaml] [--fastlio-config X.yaml]
                                            [--trim 1.0] [--apply]

对每段直行（forward_i / backward_i）：
  base 位姿 = LIO 位姿(IMU 系) ∘ 外参(IMU→lidar→base，来自 FAST-LIO 配置 + mount.yaml)
  crab  = 车体系下 base 原点水平速度方向（后退段取反）   正 = 车实际向左偏着走
  curv  = 航向变化 / 距离（deg/m），开环 w=0 下反映左右轮不一致
同样对 /global_pose（若有）计算 crab_map = yaw - atan2(实际位移)，它与 coverage 控制器 psi 同义。

修正：真实车体 x 轴 = 当前 x 轴绕 z 转 crab → R_lb_new = R_lb · Rz(crab)。
"""
import argparse
import math
import re
import shutil
import sys
from pathlib import Path

import numpy as np
import yaml


# ----------------------------------------------------------------------------- 数学
def quat_to_R(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rpy_to_R(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return Rz @ Ry @ Rx


def rpy_from_R(R):
    return (math.atan2(R[2, 1], R[2, 2]), -math.asin(max(-1, min(1, R[2, 0]))), math.atan2(R[1, 0], R[0, 0]))


def Rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ----------------------------------------------------------------------------- 核心（纯 numpy，可离线测试）
def segment_metrics(t, R_wi, p_wi, R_ib, t_ib, sign, trim=1.0, min_speed=0.03):
    """单段直行。R_wi:(N,3,3) p_wi:(N,3) IMU 在世界；R_ib/t_ib: base 在 IMU 系。
    返回 dict(crab_deg, curv_deg_per_m, dist, n) 或 None。"""
    t = np.asarray(t)
    R_wb = R_wi @ R_ib
    p_wb = p_wi + R_wi @ t_ib
    # 只用匀速段：去掉首尾 trim 秒，再剔除速度过低的样本（起步/滑行）
    m = (t >= t[0] + trim) & (t <= t[-1] - trim)
    if m.sum() < 5:
        return None
    t, R_wb, p_wb = t[m], R_wb[m], p_wb[m]
    dp = np.diff(p_wb, axis=0)
    dt = np.diff(t)
    spd = np.linalg.norm(dp[:, :2], axis=1) / np.maximum(dt, 1e-6)
    if np.median(spd) < min_speed:
        return None
    # 每步位移转到当时车体系再求和：不做逐点筛选，保证求和对位置噪声"首尾相消"
    v_b = np.einsum('nji,nj->ni', R_wb[:-1], dp) * sign
    vx, vy = v_b[:, 0].sum(), v_b[:, 1].sum()
    crab = math.atan2(vy, vx)
    yaw = np.unwrap([math.atan2(R[1, 0], R[0, 0]) for R in R_wb])
    dist = float(np.linalg.norm(p_wb[-1, :2] - p_wb[0, :2]))
    curv = math.degrees(yaw[-1] - yaw[0]) / max(dist, 1e-6)
    return dict(crab_deg=math.degrees(crab), curv_deg_per_m=curv, dist=dist, n=int(len(dp)))


def map_crab(t, x, y, yaw, sign, trim=1.0):
    """/global_pose 段：crab_map = 平均 yaw - 实际位移方向（与控制器 psi 同义，正 = 车头偏左）"""
    t = np.asarray(t)
    m = (t >= t[0] + trim) & (t <= t[-1] - trim)
    if m.sum() < 5:
        return None
    x, y, yaw = np.asarray(x)[m], np.asarray(y)[m], np.unwrap(np.asarray(yaw)[m])
    P = np.c_[x - x.mean(), y - y.mean()]
    d = np.linalg.svd(P, full_matrices=False)[2][0]
    if d @ np.array([x[-1] - x[0], y[-1] - y[0]]) < 0:
        d = -d
    mov = math.atan2(d[1], d[0]) + (math.pi if sign < 0 else 0.0)
    return math.degrees(wrap(math.atan2(np.sin(yaw).mean(), np.cos(yaw).mean()) - mov))


def summarize(rows):
    f = [r['crab_deg'] for r in rows if r['dir'] == 'forward']
    b = [r['crab_deg'] for r in rows if r['dir'] == 'backward']
    allc = f + b
    return dict(mean=float(np.mean(allc)), std=float(np.std(allc)),
                fwd=float(np.mean(f)) if f else float('nan'), bwd=float(np.mean(b)) if b else float('nan'),
                curv=float(np.mean([abs(r['curv_deg_per_m']) for r in rows])))


# ----------------------------------------------------------------------------- 读包 / 配置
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


def load_fastlio_ext(path):
    cfg = yaml.safe_load(Path(path).read_text())
    m = {}
    for scope in ('/**', 'laser_mapping', '/laser_mapping'):
        m.update((cfg.get(scope) or {}).get('ros__parameters', {}).get('mapping', {}))
    return np.array(m['extrinsic_R'], float).reshape(3, 3), np.array(m['extrinsic_T'], float)


def phases(msgs, t_end):
    ph = [(t, m.data) for t, m in msgs]
    return [(n, t, ph[i + 1][0] if i + 1 < len(ph) else t_end) for i, (t, n) in enumerate(ph)]


# ----------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ws = Path(__file__).resolve().parents[3]
    ap.add_argument('--fastlio-config', default=str(ws / 'src/third_party/FAST_LIO/config/mid360_rk3588.yaml'))
    ap.add_argument('--mount', default=str(ws / 'src/rs_bringup/config/mount.yaml'))
    ap.add_argument('--trim', type=float, default=1.0, help='每段首尾丢弃秒数（起步/滑行）')
    ap.add_argument('--apply', action='store_true', help='把修正后的 yaw 写入 mount.yaml（备份 .yawbak）')
    a = ap.parse_args()

    R_li, T_li = load_fastlio_ext(a.fastlio_config)          # p_imu = R_li p_lidar + T_li
    mount = yaml.safe_load(Path(a.mount).read_text())
    t_lb = np.array(mount['base_in_lidar'], float)
    rpy = [float(x) for x in mount['base_rpy_in_lidar']]
    R_lb = rpy_to_R(*rpy)                                   # base 轴在 lidar 系
    R_ib, t_ib = R_li @ R_lb, R_li @ t_lb + T_li             # base 在 IMU 系

    D = read_bag(a.bag, ['/Odometry', '/global_pose', '/calib/yaw_phase'])
    if not D['/calib/yaw_phase'] or not D['/Odometry']:
        sys.exit('包里缺少 /calib/yaw_phase 或 /Odometry（是否用 yaw_record.sh 录的？）')
    od = D['/Odometry']
    T = np.array([t for t, _ in od])
    Rw = np.array([quat_to_R(m.pose.pose.orientation.x, m.pose.pose.orientation.y,
                             m.pose.pose.orientation.z, m.pose.pose.orientation.w) for _, m in od])
    Pw = np.array([[m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z] for _, m in od])
    gp = D['/global_pose']
    if gp:
        GT = np.array([t for t, _ in gp])
        GX = np.array([m.pose.position.x for _, m in gp])
        GY = np.array([m.pose.position.y for _, m in gp])
        GY_ = np.array([math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                        for q in (m.pose.orientation for _, m in gp)])

    rep = []
    say = lambda s='': (print(s), rep.append(s))  # noqa: E731
    say(f'当前 mount yaw = {math.degrees(rpy[2]):+.3f}°')
    say(f'{"段":<12}{"距离m":>7}{"crab°":>9}{"曲率°/m":>10}{"map crab°":>11}')
    rows = []
    for name, t0, t1 in phases(D['/calib/yaw_phase'], T[-1]):
        mm = re.match(r'(forward|backward)_(\d+)', name)
        if not mm:
            continue
        sign = 1.0 if mm.group(1) == 'forward' else -1.0
        k = (T >= t0) & (T <= t1)
        r = segment_metrics(T[k], Rw[k], Pw[k], R_ib, t_ib, sign, a.trim)
        if r is None:
            say(f'{name:<12}  数据不足，跳过')
            continue
        mc = float('nan')
        if gp:
            g = (GT >= t0) & (GT <= t1)
            mc = map_crab(GT[g], GX[g], GY[g], GY_[g], sign, a.trim) if g.sum() > 8 else float('nan')
        r.update(dir=mm.group(1), map_crab=mc)
        rows.append(r)
        say(f'{name:<12}{r["dist"]:7.2f}{r["crab_deg"]:+9.2f}{r["curv_deg_per_m"]:+10.2f}{mc:+11.2f}')
    if len(rows) < 2:
        sys.exit('有效直行段不足 2 段')

    S = summarize(rows)
    say()
    say(f'crab 均值 {S["mean"]:+.2f}°  标准差 {S["std"]:.2f}°   前进 {S["fwd"]:+.2f}° / 后退 {S["bwd"]:+.2f}°   |曲率| {S["curv"]:.2f}°/m')
    mcs = [r['map_crab'] for r in rows if not math.isnan(r['map_crab'])]
    if mcs:
        say(f'/global_pose crab（= 控制器稳态 psi）均值 {np.mean(mcs):+.2f}°  → 若不改外参，coverage heading_offset ≈ {math.radians(np.mean(mcs)):+.4f} rad')

    say()
    say('================ 结论 ================')
    bad = []
    if S['std'] > 0.3:
        bad.append(f'各段 crab 离散 {S["std"]:.2f}° > 0.3°：打滑/地面不平/LIO 退化，建议重录')
    if abs(S['fwd'] - S['bwd']) > 0.5:
        bad.append(f'前进/后退 crab 差 {abs(S["fwd"] - S["bwd"]):.2f}° > 0.5°：不是单纯外参偏航（检查万向轮、打滑）')
    if S['curv'] > 0.5:
        bad.append(f'开环直行曲率 {S["curv"]:.2f}°/m > 0.5°/m：左右轮径/驱动器增益不一致（机械/驱动问题，外参修不了）')
    for b in bad:
        say('⚠ ' + b)
    if abs(S['mean']) < 0.3:
        say(f'✔ 外参偏航正常（|crab| {abs(S["mean"]):.2f}° < 0.3°），无需修正')
    else:
        say(f'✘ 存在偏航 {S["mean"]:+.2f}°（正 = 车实际向车体左侧斜着走）')
    R_new = R_lb @ Rz(math.radians(S['mean']))
    rpy_new = rpy_from_R(R_new)
    t_new = t_lb                                            # 平移不变（只转轴向）
    say(f'建议 base_rpy_in_lidar: [{rpy_new[0]:.5f}, {rpy_new[1]:.5f}, {rpy_new[2]:.5f}]'
        f'   (yaw {math.degrees(rpy[2]):+.3f}° → {math.degrees(rpy_new[2]):+.3f}°)')
    say('注意：改 mount.yaml 后 coverage.yaml 的 heading_offset 要置 0，二者只能二选一')

    out = Path(a.bag) / 'yaw_check_result.txt'
    out.write_text('\n'.join(rep) + '\n')
    print(f'\n报告已保存 {out}')

    if a.apply:
        if bad:
            sys.exit('存在 ⚠ 项，拒绝自动写入；处理后重录，或手动修改')
        mp = Path(a.mount)
        bak = mp.with_suffix('.yaml.yawbak')
        shutil.copy(mp, bak)
        val = [round(float(x), 5) for x in rpy_new]
        lines = [f'base_rpy_in_lidar: {val}' if l.startswith('base_rpy_in_lidar:') else l
                 for l in mp.read_text().splitlines()]
        mp.write_text('\n'.join(lines) + '\n')
        print(f'已写入 {mp}（备份 {bak}）；重启 tf lio loc 生效，并把 heading_offset 置 0')


if __name__ == '__main__':
    main()
