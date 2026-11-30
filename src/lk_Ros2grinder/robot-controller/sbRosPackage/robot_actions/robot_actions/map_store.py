# -*- coding: utf-8 -*-
"""栅格地图加载 —— 单一事实来源 (segment_planner 覆盖路径避障 / nav_server 点选导航共用)。

PGM + YAML → 三值占据栅格 (0=空闲 / 100=障碍 / 255=未知), 障碍判定统一为 (occ == 100)。
转换统一走 sbRos.utils.map_converter.pgm_to_occupancy, 与 App 的 /map/nav 接口同口径
(trinary: 像素 0 → 障碍, >=250 → 空闲, 其余 → 未知) —— 两端阈值一旦分叉, 就会出现
"App 上看着是墙、车机判成空闲"从而直接穿障。

原先这段逻辑只存在于 segment_planner 的载图方法内。nav_server 接规划后也要同一份地图,
抽到这里避免两份实现各自漂移。

2026-09-13: 增加 load_forbidden_mask —— 地图分区里的「禁区」(map_areas.json,
type=FORBIDDEN) 也是不可通行区, 覆盖路径裁剪与点选导航都要绕开它。

2026-09-13: 再把两处逐字重复的"地图派生态"一并上提 —— plan_mask(规划掩码膨胀口径)、
snap_rings(就近吸附环数)、map_mtime(热重载判据三件套), 原先 segment_planner 与
nav_server 各存一份, 只能靠注释互相指认, 改一处就分叉。
"""

import math
import os

import numpy as np
import yaml

# 走门面 path_planner 而非直取 plan_grid: 门面是包内对外的统一入口
# (plan_geometry / plan_grid / plan_detour 的拆分对调用方透明, 见 path_planner 文件头),
# map_store 在门面依赖闭环之外, 可以安全地反向依赖它。
from .path_planner import inflate_mask
from .json_codec import read_json_file

# 分区文件与 map.pgm 同目录: 后端分区接口(/api/v1/map/areas)按地图目录写盘
AREAS_FILENAME = "map_areas.json"
FORBIDDEN_TYPE = "FORBIDDEN"
# 数字序号的兼容口径, 与 App MapAreaUtils.normalizeAreaType 的列表一致:
# 0=CUSTOM 1=FORBIDDEN 2=WORKING 3=CHARGING 4=PARKING
FORBIDDEN_TYPE_INDEX = 1

# 与 App 一致的 trinary 三值化 (导入 sbRos 失败时退回手写阈值, 见 load_occupancy 的 else 分支)
# 兜 Exception 而不是 ImportError: sbRos/__init__.py 是后端聚合入口 (import rclpy/fastapi/整个
# 后端), 只要其中一步报错就不是 ImportError —— 那会直接冒出去, 而不是退到 else 兜底分支。
try:
    from sbkit.ros.utils.map_converter import parse_pgm, pgm_to_occupancy
    _HAS_SHARED_CONVERTER = True
except Exception:
    _HAS_SHARED_CONVERTER = False

try:
    import cv2
except ImportError:
    cv2 = None


def load_occupancy(pgm_path, yaml_path):
    """加载 PGM+YAML → (occ_map, origin, resolution)

    occ_map: int8 [h, w], 0=空闲 / 100=障碍 / 255=未知
    origin:  [x, y] (米), resolution: 米/格
    文件缺失或解析失败直接抛异常, 由调用方决定降级策略。
    """
    if not os.path.exists(pgm_path):
        raise FileNotFoundError(f"地图文件不存在: {pgm_path}")
    if not os.path.exists(yaml_path):
        raise FileNotFoundError(f"YAML文件不存在: {yaml_path}")

    with open(yaml_path, 'r', encoding='utf-8') as f:
        meta = yaml.safe_load(f)
    resolution = meta['resolution']
    origin = [float(meta['origin'][0]), float(meta['origin'][1])]

    if _HAS_SHARED_CONVERTER:
        with open(pgm_path, 'rb') as f:
            pgm_bytes = f.read()
        w, h, pixels = parse_pgm(pgm_bytes)
        if w <= 0 or h <= 0:
            raise ValueError(f"PGM 解析失败: w={w}, h={h}")
        occ_raw = pgm_to_occupancy(bytes(pixels), w, h, meta)
        # .copy(): frombuffer 出来的数组是只读的, 而下面兜底分支的 occ.view(int8) 可写。
        # 两条分支返回值的可写性必须一致 —— 否则"就地改 occ_map"的代码会在其中一条上崩,
        # 且因分支选择取决于环境 (车机走 else) 而极难复现。
        occ_map = np.frombuffer(bytes(occ_raw), dtype=np.int8).reshape(h, w).copy()
    else:
        # 兜底: 直接读灰度, 逐条对齐 pgm_to_occupancy 的两条分支。
        # 这条是车机侧的实际路径: sbRos 不在 Action Server 进程的 PYTHONPATH 上
        # (start.sh 4e-5 只 source ROS 环境; sbRos 只作为后端装在 /opt/robot-controller,
        #  且不在 ROS 部署清单里), 所以车上 import sbkit.ros as sbRos 必然失败, 走的就是这里。
        # 阈值与分支都必须与共享实现完全一致 —— 曾经用 img<50 判障碍, 而 trinary 只有像素 0
        # 才是障碍, 兜底路径会把 App 上的墙判成空闲, 直接穿障。
        if cv2 is None:
            # sbRos 与 cv2 都没有 → 没有任何 PGM 解析能力。显式报出来, 而不是让它变成
            # 后面那句 cv2.imread 的 "NoneType has no attribute 'imread'"。
            raise RuntimeError(
                f"地图加载失败: 既无法导入 sbRos.utils.map_converter, 也没有 cv2, "
                f"无 PGM 解析能力 ({pgm_path})")
        img = cv2.imread(pgm_path, cv2.IMREAD_GRAYSCALE)
        if img is None:
            raise ValueError(f"无法加载地图: {pgm_path}")
        # 先用 uint8 构造 (0/100/255 语义直观), 末尾 view 成 int8 —— 与上面共享分支的
        # np.frombuffer(occ_raw, dtype=np.int8) 结果完全一致 (255 即 -1),
        # 调用方统一按 (occ == 100) 判障碍。int8 数组不能直接赋值 255, 会 OverflowError。
        occ = np.full(img.shape, 255, dtype=np.uint8)
        if str(meta.get("mode", "trinary")).strip().lower() == "trinary":
            occ[img >= 250] = 0              # 空闲
            occ[img == 0] = 100              # 障碍
        else:
            # 标准模式 (scale/raw): 按 free/occupied 阈值归一化判定
            norm = (255.0 - img.astype(np.float32)) / 255.0
            occ[norm <= float(meta.get("free_thresh", 0.196))] = 0
            hit = norm >= float(meta.get("occupied_thresh", 0.65))
            occ[hit] = np.minimum(100, np.round(norm[hit] * 100)).astype(np.uint8)
        occ_map = occ.view(np.int8)

    return occ_map, origin, resolution


def files_mtime(*paths):
    """多个文件的最新 mtime; 文件不存在按 0 计。

    用作"地图被 /map/erase 原地改写后热重载"的判据: /map_file、/map_yaml 只在路径
    字符串变化时回调, 同名地图改图不会触发重载, 不重载则新加的障碍不参与规划。
    """
    mt = 0.0
    for f in paths:
        try:
            mt = max(mt, os.path.getmtime(f))
        except OSError:
            pass
    return mt


def areas_path(pgm_path):
    """分区文件(map_areas.json)路径 —— 与 map.pgm 同目录"""
    return os.path.join(os.path.dirname(pgm_path), AREAS_FILENAME)


def map_mtime(pgm_path, yaml_path):
    """地图"三件套"(pgm / yaml / 分区 json)的最新 mtime —— 热重载判据的统一口径

    含 map_areas.json: App 里新画/删除禁区后也要重载, 否则禁区在下次重启前不参与
    裁剪与规划(路径照样穿过去)。
    """
    return files_mtime(pgm_path, yaml_path, areas_path(pgm_path))


def load_forbidden_mask(pgm_path, origin, resolution, shape):
    """读取地图分区里的不可通行区(「障碍区」) → 栅格掩码 (True=障碍区格)。

    分区(map_areas.json)有好几类: 工作区 WORKING / 充电区 CHARGING / 停车区 PARKING /
    自定义 CUSTOM / 以及唯一表示"不可通行"的 FORBIDDEN —— App 里显示名是「禁区」,
    现场也叫「障碍区」, 三处指同一类数据。只有这一类要绕开: 其余类型是业务标注,
    不影响通行(比如车停在停车区里也是合法的)。

    与 PGM 上的实际障碍一样必须绕开: 调用方把它与 (occ == 100) 的障碍掩码合并,
    后续 DetourTrimmer 裁剪 / A* 绕行 / 进段规划全部共用同一份掩码。

    光栅化复用 coverage_geom._polygon_mask(格中心落点判定), 与"框选区域外当障碍"的
    口径完全一致, 避免出现"看着在障碍区里却判成可走"。

    Returns:
        (mask, count): mask 为 2D bool 或 None(无这类分区/文件缺失/解析失败);
                       count 为生效的多边形个数(仅日志用)。
    """
    data = read_json_file(areas_path(pgm_path), {})
    areas = data.get("areas") if isinstance(data, dict) else None
    if not isinstance(areas, list):
        return None, 0

    polys = []
    for a in areas:
        if not isinstance(a, dict):
            continue
        t = a.get("type")
        # type 正常是字符串 "FORBIDDEN"; 老数据/手工改过的 json 里可能是数字序号
        # (App 的 MapAreaUtils.normalizeAreaType 同样两种都认: 序号 1 = FORBIDDEN)
        if isinstance(t, (int, float)):
            hit = int(t) == FORBIDDEN_TYPE_INDEX
        else:
            hit = str(t or "").strip().upper() == FORBIDDEN_TYPE
        if not hit:
            continue
        pts = []
        for p in (a.get("points") or []):
            try:
                pts.append((float(p[0]), float(p[1])))
            except Exception:
                # 顶点格式非法 → 整个多边形作废, 不能只丢一个顶点(会连出错误形状)
                pts = []
                break
        if len(pts) >= 3:
            polys.append(pts)
    if not polys:
        return None, 0

    # 延迟导入: coverage_geom 依赖 numpy/plan_geometry, 只有真存在这类分区时才需要
    from .coverage_geom import _polygon_mask

    mask = None
    for pts in polys:
        m = _polygon_mask(pts, origin, resolution, shape)
        mask = m if mask is None else (mask | m)
    return mask, len(polys)


def plan_mask(base_obstacle_mask, robot_width, working_width, resolution):
    """规划用掩码 = 膨胀(障碍 ∪ 禁区) → (安全半径 r, 膨胀后掩码)

    调用方须自行判 base_obstacle_mask 为 None(未载图)的情况。

    r = max(车宽, 工作宽) * 0.8, 取较大者 —— 窄于 r 的缝隙本机过不去/磨不到, 膨胀后
    自然封死, 连通分量把它判成孤岛, 于是只会给出"绕过去"的路线, 不会给出"硬挤"的路线。

    系数口径(2026-09-19 由 /2 改为 *0.8, 现场要求"避障宽度直接 *0.8"):
      * 原口径 /2 = 取半宽, 车体/磨盘边缘刚好落在障碍面上, 不留富余;
      * 现口径 *0.8 更保守: 车体(及磨盘)外缘离障碍面再留出 0.3 倍宽度的余量。
    注意 region_edge_margin(选区边界内缩)的自动档**不再复用本半径**(2026-09-29 起改为
    半个作业宽, 见 segment_planner._region_edge_margin) —— 复用本口径(2.0m)会把窄选区
    整体缩没、生成空路径; 本半径只管障碍膨胀, 两者口径独立。

    只在载图与车宽/工作宽变更时重建(cv2.dilate 整图几毫秒), 其余时间复用; 新掩码在
    下一次生成路径时生效。
    """
    clearance_r = max(robot_width, working_width) * 0.8
    return clearance_r, inflate_mask(base_obstacle_mask, clearance_r, resolution)


def snap_rings(clearance_r, resolution):
    """就近吸附的最大环数(格): 安全半径越大, 贴墙停放/贴墙点选离自由格越远"""
    if not resolution:
        return 10
    return max(10, int(math.ceil(clearance_r / resolution)) + 2)

