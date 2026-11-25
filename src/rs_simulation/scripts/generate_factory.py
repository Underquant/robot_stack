#!/usr/bin/env python3
# 生成 20x20 m 厂房 world（Gazebo Fortress / SDF 1.8）及真值先验地图（PCD + PGM + YAML）。
#   python3 generate_factory.py --world ../worlds/factory.sdf --map-dir ../../../maps/factory
# 所有几何体只在本脚本定义一次，world 与真值地图由同一份数据生成，保证一致。
# 坐标：厂房中心为原点，地面 z=0，x 向东、y 向北。
import argparse
import os
import random

import numpy as np

HALF = 10.0          # 20 x 20 m
WALL_H = 6.0
WALL_T = 0.2
ROOF_Z = 6.0

COLORS = {
    'wall': '0.75 0.75 0.72 1', 'roof': '0.55 0.57 0.6 1', 'column': '0.85 0.55 0.15 1',
    'rack': '0.15 0.35 0.75 1', 'shelf': '0.9 0.5 0.1 1', 'box': '0.72 0.55 0.35 1',
    'pallet': '0.6 0.45 0.3 1', 'machine': '0.3 0.55 0.35 1', 'conveyor': '0.35 0.35 0.38 1',
    'office': '0.9 0.9 0.88 1', 'bench': '0.5 0.5 0.55 1', 'beam': '0.4 0.4 0.42 1',
    'bollard': '0.95 0.8 0.1 1', 'line': '0.95 0.85 0.1 1', 'door': '0.6 0.62 0.65 1',
}


class Scene:
    def __init__(self):
        self.boxes = []      # (name, cx, cy, cz, sx, sy, sz, color, collide)
        self.cyls = []       # (name, cx, cy, cz, r, h, color)

    def box(self, name, cx, cy, cz, sx, sy, sz, color, collide=True):
        self.boxes.append((name, cx, cy, cz, sx, sy, sz, color, collide))

    def box_on_floor(self, name, cx, cy, sx, sy, sz, color, z0=0.0, collide=True):
        self.box(name, cx, cy, z0 + sz / 2, sx, sy, sz, color, collide)

    def cyl(self, name, cx, cy, r, h, color):
        self.cyls.append((name, cx, cy, h / 2, r, h, color))


def build(seed=7):
    rnd = random.Random(seed)
    s = Scene()
    # ---------- 围护结构 ----------
    door_w = 4.0  # 南墙卷帘门（关闭）
    s.box('wall_north', 0, HALF + WALL_T / 2, WALL_H / 2, 2 * HALF + 2 * WALL_T, WALL_T, WALL_H, 'wall')
    s.box('wall_west', -HALF - WALL_T / 2, 0, WALL_H / 2, WALL_T, 2 * HALF, WALL_H, 'wall')
    s.box('wall_east', HALF + WALL_T / 2, 0, WALL_H / 2, WALL_T, 2 * HALF, WALL_H, 'wall')
    seg = (2 * HALF - door_w) / 2
    s.box('wall_south_w', -HALF + seg / 2 - WALL_T / 2, -HALF - WALL_T / 2, WALL_H / 2, seg + WALL_T, WALL_T, WALL_H, 'wall')
    s.box('wall_south_e', HALF - seg / 2 + WALL_T / 2, -HALF - WALL_T / 2, WALL_H / 2, seg + WALL_T, WALL_T, WALL_H, 'wall')
    s.box('door_shutter', 0, -HALF - WALL_T / 2, 2.25, door_w, 0.05, 4.5, 'door')
    s.box('door_lintel', 0, -HALF - WALL_T / 2, 5.25, door_w, WALL_T, 1.5, 'wall')
    # 无屋顶/屋梁：便于在 Gazebo 中俯视观察
    # ---------- 立柱 ----------
    for i, (x, y) in enumerate([(-3.5, -5), (-3.5, 0), (-3.5, 5), (3.5, -5), (3.5, 0), (3.5, 5)]):
        s.box_on_floor(f'column_{i}', x, y, 0.4, 0.4, ROOF_Z - 0.6, 'column')

    # ---------- 西侧货架区（两排，通道 2.0 m）----------
    def rack(name, cx, cy, length=2.4, depth=1.0, height=3.0, levels=(0.1, 1.1, 2.1, 2.95)):
        post = 0.08
        for k, (dx, dy) in enumerate([(-depth / 2, -length / 2), (depth / 2, -length / 2),
                                      (-depth / 2, length / 2), (depth / 2, length / 2),
                                      (-depth / 2, 0), (depth / 2, 0)]):
            s.box_on_floor(f'{name}_post{k}', cx + dx, cy + dy, post, post, height, 'rack')
        for k, z in enumerate(levels):
            s.box(f'{name}_shelf{k}', cx, cy, z, depth, length, 0.05, 'shelf')
            if z > 2.5:
                continue
            for b in range(3):                       # 每层随机放货箱
                if rnd.random() < 0.3:
                    continue
                bx, by, bz = rnd.uniform(0.5, 0.9), rnd.uniform(0.5, 0.7), rnd.uniform(0.3, 0.8)
                s.box(f'{name}_box{k}_{b}', cx, cy - length / 2 + (b + 0.5) * length / 3,
                      z + 0.025 + bz / 2, min(bx, depth - 0.1), by, bz, 'box')
    for row, x in (('A', -9.3), ('B', -6.3)):
        for j, y in enumerate((-6.0, -3.5, -1.0, 1.5, 4.0)):
            rack(f'rack{row}{j}', x, y)
    # ---------- 东侧产线 ----------
    s.box_on_floor('conveyor', 6.0, -1.0, 0.8, 10.0, 0.85, 'conveyor')
    for i, y in enumerate((-5.0, 0.0, 4.0)):
        s.box_on_floor(f'machine_{i}', 8.4, y, 1.5, 1.6, 2.0, 'machine')
    s.box_on_floor('control_cabinet', 9.6, -8.5, 0.6, 1.2, 1.8, 'machine')
    # ---------- 东北角办公室（3 m 隔墙，门洞 x∈[6.5, 7.5]）----------
    s.box_on_floor('office_wall_s1', 5.75, 6.5, 1.5, 0.12, 3.0, 'office')
    s.box_on_floor('office_wall_s2', 8.75, 6.5, 2.5, 0.12, 3.0, 'office')
    s.box_on_floor('office_wall_w', 5.0, 8.25, 0.12, 3.5, 3.0, 'office')
    s.box_on_floor('office_desk', 8.5, 8.8, 1.6, 0.8, 0.75, 'bench')
    # ---------- 中部：托盘、工作台、隔离柱 ----------
    s.box_on_floor('pallet_0', 0.0, -7.8, 1.2, 1.0, 1.0, 'pallet')
    s.box_on_floor('pallet_1', 1.8, -7.8, 1.2, 1.0, 1.4, 'pallet')
    s.box_on_floor('pallet_2', -1.0, 3.2, 1.2, 1.0, 1.5, 'pallet')
    s.box_on_floor('pallet_3', 1.5, 7.8, 1.2, 1.0, 0.6, 'pallet')
    s.box_on_floor('pallet_3b', 1.5, 7.8, 1.0, 0.8, 0.8, 'box', z0=0.6)
    # 工作台：台面 + 4 条细腿（测试 3D 避障：2D 激光会漏检台面）
    bx, by = 1.5, 2.8
    s.box('bench_top', bx, by, 0.88, 1.8, 0.8, 0.04, 'bench')
    for k, (dx, dy) in enumerate([(-0.85, -0.35), (0.85, -0.35), (-0.85, 0.35), (0.85, 0.35)]):
        s.box_on_floor(f'bench_leg{k}', bx + dx, by + dy, 0.05, 0.05, 0.86, 'bench')
    for k, x in enumerate((-2.5, -1.5, 1.5, 2.5)):
        s.cyl(f'bollard_{k}', x, -8.6, 0.08, 1.0, 'bollard')
    # ---------- 地面标线（仅视觉）----------
    for k, (cx, cy, sx, sy) in enumerate([(-4.6, 0, 0.1, 18), (4.6, 0, 0.1, 18), (0, -9.0, 9.2, 0.1)]):
        s.box(f'floor_line_{k}', cx, cy, 0.002, sx, sy, 0.004, 'line', collide=False)
    return s


# ============================ SDF ============================
def material(color):
    rgba = COLORS[color]
    return (f'<material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse>'
            f'<specular>0.1 0.1 0.1 1</specular></material>')


def model_xml(name, pose, geom, color, collide=True):
    col = f'<collision name="c">{geom}</collision>' if collide else ''
    return (f'    <model name="{name}"><static>true</static><pose>{pose}</pose>\n'
            f'      <link name="link">{col}<visual name="v">{geom}{material(color)}</visual></link></model>')


def sdf_world(scene):
    models = []
    for name, cx, cy, cz, sx, sy, sz, color, collide in scene.boxes:
        geom = f'<geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>'
        models.append(model_xml(name, f'{cx:.4f} {cy:.4f} {cz:.4f} 0 0 0', geom, color, collide))
    for name, cx, cy, cz, r, h, color in scene.cyls:
        geom = f'<geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry>'
        models.append(model_xml(name, f'{cx:.4f} {cy:.4f} {cz:.4f} 0 0 0', geom, color))
    lights = []
    for i, (x, y) in enumerate([(-5, -5), (-5, 5), (5, -5), (5, 5), (0, 0)]):
        lights.append(
            f'    <light type="point" name="lamp_{i}"><pose>{x} {y} 5.4 0 0 0</pose><cast_shadows>false</cast_shadows>\n'
            f'      <diffuse>0.9 0.9 0.85 1</diffuse><specular>0.2 0.2 0.2 1</specular>\n'
            f'      <attenuation><range>18</range><constant>0.4</constant><linear>0.03</linear>'
            f'<quadratic>0.002</quadratic></attenuation></light>')
    head = [
        '<?xml version="1.0"?>',
        '<!-- 自动生成：src/rs_simulation/scripts/generate_factory.py，请勿手改 -->',
        '<sdf version="1.8">',
        '  <world name="factory">',
        '    <physics name="1ms" type="ignored"><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>',
        '    <plugin filename="ignition-gazebo-physics-system" name="ignition::gazebo::systems::Physics"/>',
        '    <plugin filename="ignition-gazebo-user-commands-system" name="ignition::gazebo::systems::UserCommands"/>',
        '    <plugin filename="ignition-gazebo-scene-broadcaster-system" name="ignition::gazebo::systems::SceneBroadcaster"/>',
        '    <plugin filename="ignition-gazebo-sensors-system" name="ignition::gazebo::systems::Sensors"><render_engine>ogre2</render_engine></plugin>',
        '    <plugin filename="ignition-gazebo-imu-system" name="ignition::gazebo::systems::Imu"/>',
        '    <gravity>0 0 -9.8</gravity>',
        '    <scene><ambient>0.5 0.5 0.5 1</ambient><background>0.7 0.7 0.75 1</background><shadows>false</shadows></scene>',
        '    <light type="directional" name="sun"><cast_shadows>false</cast_shadows><pose>0 0 20 0 0 0</pose>',
        '      <diffuse>0.6 0.6 0.6 1</diffuse><specular>0.1 0.1 0.1 1</specular><direction>-0.3 0.2 -0.9</direction></light>',
        *lights,
        '    <model name="ground"><static>true</static>',
        '      <link name="link">',
        '        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>',
        '          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>',
        '        <visual name="v"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>',
        '          <material><ambient>0.45 0.47 0.45 1</ambient><diffuse>0.45 0.47 0.45 1</diffuse></material></visual>',
        '      </link></model>',
    ]
    return '\n'.join(head + models + ['  </world>', '</sdf>', ''])


# ============================ 真值地图 ============================
def sample_box(cx, cy, cz, sx, sy, sz, step):
    pts = []
    lo = np.array([cx - sx / 2, cy - sy / 2, cz - sz / 2])
    hi = np.array([cx + sx / 2, cy + sy / 2, cz + sz / 2])
    axes = [np.arange(lo[i], hi[i] + 1e-9, step) if hi[i] - lo[i] > step else np.array([(lo[i] + hi[i]) / 2])
            for i in range(3)]
    for fixed in range(3):
        a, b = [i for i in range(3) if i != fixed]
        ga, gb = np.meshgrid(axes[a], axes[b], indexing='ij')
        for val in (lo[fixed], hi[fixed]):
            p = np.zeros((ga.size, 3))
            p[:, a], p[:, b], p[:, fixed] = ga.ravel(), gb.ravel(), val
            pts.append(p)
    return np.concatenate(pts)


def sample_cyl(cx, cy, cz, r, h, step):
    n = max(8, int(2 * np.pi * r / step))
    th = np.linspace(0, 2 * np.pi, n, endpoint=False)
    zs = np.arange(cz - h / 2, cz + h / 2 + 1e-9, step)
    t, z = np.meshgrid(th, zs)
    return np.stack([cx + r * np.cos(t).ravel(), cy + r * np.sin(t).ravel(), z.ravel()], 1)


def ground_truth_cloud(scene, step):
    pts = []
    for _, cx, cy, cz, sx, sy, sz, _, collide in scene.boxes:
        if collide:
            pts.append(sample_box(cx, cy, cz, sx, sy, sz, step))
    for _, cx, cy, cz, r, h, _ in scene.cyls:
        pts.append(sample_cyl(cx, cy, cz, r, h, step))
    g = np.arange(-HALF, HALF + 1e-9, step * 2)        # 室内地面
    gx, gy = np.meshgrid(g, g)
    pts.append(np.stack([gx.ravel(), gy.ravel(), np.zeros(gx.size)], 1))
    cloud = np.concatenate(pts)
    keep = (np.abs(cloud[:, 0]) <= HALF + WALL_T + 0.01) & (np.abs(cloud[:, 1]) <= HALF + WALL_T + 0.05)
    cloud = cloud[keep]
    _, idx = np.unique(np.round(cloud / (step * 0.5)).astype(np.int64), axis=0, return_index=True)
    return cloud[np.sort(idx)].astype(np.float32)


def write_pcd(path, pts):
    with open(path, 'wb') as f:
        f.write((f'# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\n'
                 f'TYPE F F F\nCOUNT 1 1 1\nWIDTH {len(pts)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n'
                 f'POINTS {len(pts)}\nDATA binary\n').encode())
        f.write(pts.astype('<f4').tobytes())


def write_grid(scene, stem, res=0.05, zmin=0.10, zmax=1.5, margin=1.0):
    lo = -HALF - margin
    n = int(round((2 * HALF + 2 * margin) / res))
    img = np.full((n, n), 205, np.uint8)                 # unknown
    a, b = int(round(margin / res)), int(round((margin + 2 * HALF) / res))
    img[a:b, a:b] = 254                                  # 室内 free

    def mark(x0, x1, y0, y1):
        i0, i1 = int(np.floor((x0 - lo) / res)), int(np.ceil((x1 - lo) / res))
        j0, j1 = int(np.floor((y0 - lo) / res)), int(np.ceil((y1 - lo) / res))
        i0, j0, i1, j1 = max(i0, 0), max(j0, 0), min(i1, n), min(j1, n)
        img[n - j1:n - j0, i0:i1] = 0                    # 图像行向下 = y 递减

    for _, cx, cy, cz, sx, sy, sz, _, collide in scene.boxes:
        if collide and cz - sz / 2 < zmax and cz + sz / 2 > zmin:
            mark(cx - sx / 2, cx + sx / 2, cy - sy / 2, cy + sy / 2)
    for _, cx, cy, cz, r, h, _ in scene.cyls:
        mark(cx - r, cx + r, cy - r, cy + r)
    with open(stem + '.pgm', 'wb') as f:
        f.write(f'P5\n{n} {n}\n255\n'.encode())
        f.write(img.tobytes())
    name = os.path.basename(stem)
    with open(stem + '.yaml', 'w') as f:
        f.write(f'image: {name}.pgm\nmode: trinary\nresolution: {res}\norigin: [{lo}, {lo}, 0.0]\n'
                f'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser()
    ap.add_argument('--world', default=os.path.join(here, '..', 'worlds', 'factory.sdf'))
    ap.add_argument('--map-dir', default=os.path.join(here, '..', '..', '..', 'maps', 'factory'))
    ap.add_argument('--step', type=float, default=0.1, help='真值点云表面采样间距 m')
    ap.add_argument('--seed', type=int, default=7)
    a = ap.parse_args()
    scene = build(a.seed)
    os.makedirs(os.path.dirname(os.path.abspath(a.world)), exist_ok=True)
    with open(a.world, 'w') as f:
        f.write(sdf_world(scene))
    os.makedirs(a.map_dir, exist_ok=True)
    stem = os.path.join(a.map_dir, 'factory')
    cloud = ground_truth_cloud(scene, a.step)
    write_pcd(stem + '.pcd', cloud)
    write_grid(scene, stem)
    print(f'world: {a.world}  ({len(scene.boxes)} boxes, {len(scene.cyls)} cylinders)')
    print(f'map:   {stem}.pcd ({len(cloud)} pts) / .pgm / .yaml')


if __name__ == '__main__':
    main()
