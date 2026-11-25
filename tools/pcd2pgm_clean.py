#!/usr/bin/env python3
"""离线重新投影：已保存的 PCD → 干净的 PGM/YAML（与 lio_bridge 在线算法一致，可反复调参，不用重新建图）

  python3 tools/pcd2pgm_clean.py maps/map_xxx/map_xxx.pcd               # 覆盖同名 .pgm/.yaml
  python3 tools/pcd2pgm_clean.py in.pcd -o maps/site/site --min-points 5 --max-z 1.2
  python3 tools/pcd2pgm_clean.py in.pcd --crop -12 12 -8 15             # 裁掉窗外/门外点
"""
import argparse
import os

import numpy as np


def read_pcd(path):
    with open(path, 'rb') as f:
        hdr = {}
        while True:
            line = f.readline().decode('ascii', 'ignore').strip()
            if not line or line.startswith('#'):
                continue
            k, *v = line.split()
            hdr[k] = v
            if k == 'DATA':
                break
        fields, sizes, types = hdr['FIELDS'], list(map(int, hdr['SIZE'])), hdr['TYPE']
        counts = list(map(int, hdr.get('COUNT', ['1'] * len(fields))))
        n = int(hdr['POINTS'][0])
        tmap = {('F', 4): 'f4', ('F', 8): 'f8', ('U', 1): 'u1', ('U', 2): 'u2', ('U', 4): 'u4',
                ('I', 1): 'i1', ('I', 2): 'i2', ('I', 4): 'i4'}
        dt = np.dtype([(fn if fn != '_' else f'_pad{i}', tmap[(t, s)], (c,) if c > 1 else ())
                       for i, (fn, s, t, c) in enumerate(zip(fields, sizes, types, counts))])
        mode = hdr['DATA'][0]
        if mode == 'binary':
            arr = np.frombuffer(f.read(n * dt.itemsize), dtype=dt, count=n)
            pts = np.stack([arr['x'], arr['y'], arr['z']], 1)
        elif mode == 'ascii':
            arr = np.loadtxt(f, max_rows=n, ndmin=2)
            pts = arr[:, [fields.index(c) for c in 'xyz']]
        else:
            raise SystemExit('binary_compressed 不支持，先转换：pcl_convert_pcd_ascii_binary in.pcd out.pcd 1')
    pts = pts.astype(np.float64)
    return pts[np.isfinite(pts).all(1)]


def project(pts, a):
    res = a.resolution
    lo = pts[:, :2].min(0) - 2 * res
    hi = pts[:, :2].max(0) + 2 * res
    # 1) 局部地面：粗格第 3 低点 → 邻域最小
    g = a.ground_cell
    gw, gh = (np.ceil((hi - lo) / g).astype(int) + 1)
    gi = np.clip(((pts[:, :2] - lo) / g).astype(int), 0, [gw - 1, gh - 1])
    gk = gi[:, 1] * gw + gi[:, 0]
    order = np.lexsort((pts[:, 2], gk))
    gk_s, z_s = gk[order], pts[order, 2]
    first = np.r_[0, np.flatnonzero(np.diff(gk_s)) + 1]
    cnt = np.diff(np.r_[first, len(gk_s)])
    pick = first + np.minimum(cnt - 1, 2)
    cell_ground = np.full(gw * gh, np.inf)
    cell_ground[gk_s[first]] = z_s[pick]
    cg = cell_ground.reshape(gh, gw)
    r = a.ground_window
    pad = np.pad(cg, r, constant_values=np.inf)
    ground = np.full_like(cg, np.inf)
    for dj in range(2 * r + 1):
        for di in range(2 * r + 1):
            ground = np.minimum(ground, pad[dj:dj + gh, di:di + gw])
    h = pts[:, 2] - ground.ravel()[gk]
    # 2) 细栅格
    W, H = np.ceil((hi - lo) / res).astype(int)
    ij = np.clip(((pts[:, :2] - lo) / res).astype(int), 0, [W - 1, H - 1])
    k = ij[:, 1] * W + ij[:, 0]
    floor = np.zeros(W * H, bool)
    floor[k[h < a.ground_tolerance]] = True
    sel = (h >= a.min_z) & (h <= a.max_z)
    hits = np.bincount(k[sel], minlength=W * H)
    occ = (hits >= a.min_points).reshape(H, W)
    # 3) 去孤立簇（8 邻域）
    if a.min_cluster_cells > 1:
        lab = np.zeros(occ.shape, np.int32)
        sizes = [0]
        ys, xs = np.nonzero(occ)
        for y0, x0 in zip(ys, xs):
            if lab[y0, x0]:
                continue
            lid = len(sizes)
            stack = [(y0, x0)]
            lab[y0, x0] = lid
            n = 0
            while stack:
                y, x = stack.pop()
                n += 1
                for dy in (-1, 0, 1):
                    for dx in (-1, 0, 1):
                        yy, xx = y + dy, x + dx
                        if 0 <= yy < H and 0 <= xx < W and occ[yy, xx] and not lab[yy, xx]:
                            lab[yy, xx] = lid
                            stack.append((yy, xx))
            sizes.append(n)
        sizes = np.array(sizes)
        occ &= sizes[lab] >= a.min_cluster_cells
    # 4) free 膨胀
    free = floor.reshape(H, W)
    for _ in range(a.free_dilation):
        f2 = free.copy()
        f2[1:, :] |= free[:-1, :]
        f2[:-1, :] |= free[1:, :]
        f2[:, 1:] |= free[:, :-1]
        f2[:, :-1] |= free[:, 1:]
        free = f2
    img = np.full((H, W), 205, np.uint8)
    img[free] = 254
    img[occ] = 0
    return np.flipud(img), lo


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('pcd')
    ap.add_argument('-o', '--out', help='输出前缀（默认与 pcd 同名）')
    ap.add_argument('--resolution', type=float, default=0.05)
    ap.add_argument('--min-z', dest='min_z', type=float, default=0.15)
    ap.add_argument('--max-z', dest='max_z', type=float, default=1.5)
    ap.add_argument('--ground-cell', dest='ground_cell', type=float, default=0.5)
    ap.add_argument('--ground-window', dest='ground_window', type=int, default=2)
    ap.add_argument('--ground-tolerance', dest='ground_tolerance', type=float, default=0.08)
    ap.add_argument('--min-points', dest='min_points', type=int, default=3)
    ap.add_argument('--min-cluster', dest='min_cluster_cells', type=int, default=4)
    ap.add_argument('--free-dilation', dest='free_dilation', type=int, default=1)
    ap.add_argument('--crop', type=float, nargs=4, metavar=('XMIN', 'XMAX', 'YMIN', 'YMAX'),
                    help='只保留该矩形内的点（去掉窗外/门外穿透点）')
    a = ap.parse_args()
    pts = read_pcd(a.pcd)
    if a.crop:
        x0, x1, y0, y1 = a.crop
        pts = pts[(pts[:, 0] >= x0) & (pts[:, 0] <= x1) & (pts[:, 1] >= y0) & (pts[:, 1] <= y1)]
    img, lo = project(pts, a)
    out = a.out or os.path.splitext(a.pcd)[0]
    with open(out + '.pgm', 'wb') as f:
        f.write(f'P5\n{img.shape[1]} {img.shape[0]}\n255\n'.encode())
        f.write(img.tobytes())
    with open(out + '.yaml', 'w') as f:
        f.write(f'image: {os.path.basename(out)}.pgm\nmode: trinary\nresolution: {a.resolution}\n'
                f'origin: [{lo[0]:.6f}, {lo[1]:.6f}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
    print(f'{len(pts)} pts -> {img.shape[1]}x{img.shape[0]}  occupied={int((img == 0).sum())}  -> {out}.pgm/.yaml')


if __name__ == '__main__':
    main()
