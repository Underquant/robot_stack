#!/usr/bin/env python3
"""离线预览：在 PGM 地图上生成并绘制清扫路径（不需要 ROS）。
  ros2 run rs_navigation plan_preview maps/factory/factory.yaml --robot -2 -7 --width 0.5 -o /tmp/cov.png
"""
import argparse
import os

import numpy as np
import yaml

from .boustrophedon import CoveragePlanner, Params


def load_map(yaml_path):
    with open(yaml_path) as f:
        meta = yaml.safe_load(f)
    img_path = os.path.join(os.path.dirname(yaml_path), meta['image'])
    with open(img_path, 'rb') as f:
        assert f.readline().strip() == b'P5'
        line = f.readline()
        while line.startswith(b'#'):
            line = f.readline()
        w, h = map(int, line.split())
        f.readline()
        img = np.frombuffer(f.read(w * h), np.uint8).reshape(h, w)
    neg = meta.get('negate', 0)
    p = (255 - img) / 255.0 if not neg else img / 255.0
    occ = np.where(p > meta.get('occupied_thresh', 0.65), 100, np.where(p < meta.get('free_thresh', 0.25), 0, -1))
    return occ[::-1].astype(np.int8), meta['resolution'], meta['origin'][:2], img


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('map_yaml')
    ap.add_argument('--robot', type=float, nargs=2, default=(0.0, 0.0))
    ap.add_argument('--width', type=float, default=0.5)
    ap.add_argument('--overlap', type=float, default=0.1)
    ap.add_argument('--angle', type=float, default=float('nan'))
    ap.add_argument('-o', '--out', default='coverage_preview.png')
    a = ap.parse_args()
    occ, res, origin, img = load_map(a.map_yaml)
    plan = CoveragePlanner(Params(clean_width=a.width, overlap=a.overlap, sweep_angle=a.angle)).plan(
        occ.ravel(), occ.shape[1], occ.shape[0], res, origin, a.robot)
    print(plan.stats)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    h, w = img.shape
    fig, ax = plt.subplots(figsize=(10, 10 * h / w))
    ax.imshow(img, cmap='gray', extent=(origin[0], origin[0] + w * res, origin[1], origin[1] + h * res))
    style = {'sweep': ('#1f77b4', '-', 1.5), 'lateral': ('#d62728', '-', 2.0), 'transit': ('#ff7f0e', '--', 1.2)}
    for s in plan.steps:
        if s.kind in style:
            c, ls, lw = style[s.kind]
            ax.plot(s.points[:, 0], s.points[:, 1], color=c, ls=ls, lw=lw)
    ax.plot(*plan.start_corner, 'o', color='lime', ms=12, label='start')
    ax.plot(*plan.end_corner, 's', color='red', ms=12, label='end')
    ax.plot(*a.robot, '^', color='k', ms=10, label='robot')
    ax.legend(loc='upper right')
    fig.savefig(a.out, dpi=90, bbox_inches='tight')
    print('saved', a.out)


if __name__ == '__main__':
    main()
