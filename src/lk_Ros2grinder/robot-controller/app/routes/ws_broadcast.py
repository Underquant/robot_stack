"""主动状态推送 — 独立的 broadcast_status 协程

每 0.5s 轮询一次机器人状态，通过字段指纹比对判断推送间隔：
- 有变化 / 有导航中 / 有作业中 → 0.5s 推送（只推有变化的值）
- 完全空闲（无导航、VFD 停机、底盘静止、且无离散状态变化）→ 10s 心跳推送
  （只推有变化的值）
  空闲判定用「稳定指纹」fp["idle"]：只含离散状态量，剔除 NDT 原始分、VFD 电流/
  母线电压、底盘与定位厘米级抖动等持续小幅跳动的模拟量 —— 否则静止时噪声会被
  判成"有变化"，导致 0.5s 一次的状态刷屏（实测空闲仍 0.5~1s 一推）

规则：
- 每拍只构建一次全量状态：WS 增量广播与 MQTT status 共用同一份（见 _collect_state）
- 无 WS 客户端且 MQTT 离线 → 暂停采集（没有任何消费方，全量构建纯属空转；
  任一侧出现消费方后下一拍自动恢复）
- 有导航中 → 附带 nav 全部数据
- robot_state.force_broadcast（导航结束/停障/建图结束/框选区域变更等时效事件）
  → 无视空闲节流立即推一次，推完即清标志
- 大字段（full_path_pts / segment_labels / region_polygon）只在内容变化时随增量下发：
  这些字段上千点，而 grinder 里 ndt_confidence_raw 等字段会持续抖动，
  若跟着一起重推会导致未开始作业时也反复推送整条路径（刷屏 + 浪费带宽）

本文件另有一个独立协程 broadcast_upgrade_status：1s 观察 /tmp 的升级状态文件，
内容变化才推一帧 upgrade_status（升级是低频一次性事件，不混进 0.5s 的状态循环）。
"""

import asyncio
import datetime
import json
import math
import time

from fastapi import WebSocketDisconnect

from sbkit.ros import robot_state
from sbkit.ros import build_status_data
from app.services.robot_stack import update_status
from sbkit import log, get_config

from .ws_responder import WsResponder
from .system import read_update_status


def _json_clean_floats(obj):
    """JSON 序列化辅助：把接近整数的浮点（如 9.2 → 非 9.199999999999996）规整到 2~4 位小数"""
    if isinstance(obj, float):
        if math.isnan(obj) or math.isinf(obj):
            return None
        # 判断是否接近整数（误差 < 1e-9）：避免把 7.0000000000001 打印成 7.0
        if abs(obj - round(obj)) < 1e-9:
            return round(obj)
        # 保留 2 位小数（路径/坐标类 1cm 精度足够）
        r2 = round(obj, 2)
        if abs(obj - r2) < 1e-9:
            return r2
        # 小数值保留 3~4 位（如电流 0.01A 精度、压力 0.001bar 精度）
        r4 = round(obj, 4)
        return r4
    raise TypeError(f"Object of type {type(obj).__name__} is not JSON serializable")


def _clean_log_object(o):
    """递归规整日志对象中的所有 float，避免 json.dumps 输出 9.199999999999996 这类长尾巴。"""
    if isinstance(o, float):
        try:
            return _json_clean_floats(o)
        except TypeError:
            return o
    if isinstance(o, dict):
        return {k: _clean_log_object(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        cleaned = [_clean_log_object(v) for v in o]
        return type(o)(cleaned) if isinstance(o, tuple) else cleaned
    return o


async def broadcast_status():
    log("ws_status", "START", "broadcast_status 任务已启动")

    _last_broadcast_time = 0.0
    _last_full_data: dict = {}
    _last_odom_fp = ""
    _last_slam_fp = ""
    _last_nav_fp = ""
    _last_lift_fp = ""
    _last_mode_fp = ""
    _last_selected_map = ""
    _last_chassis_fp = ""
    _last_map_pose_fp = ""
    _last_vfd_fp = ""
    _last_grinder_fp = ""
    _last_aux_fp = ""
    _last_io_fp = ""
    # 空闲稳定指纹（只含离散状态，剔除抖动模拟量），用于空闲时判定"有意义变化"
    _last_idle_fp = ""
    # 最近一次已推送的地图增量序号（建图中 /map 每帧变化都应触发推送，见 _collect_state 注释）
    _last_map_seq = ""
    # 上一次推送的大字段快照（full_path_pts / segment_labels / region_polygon）
    _last_heavy_fields: dict = {}

    # 高频字段跳过增量比较，只在首次推送中附带
    HIGH_FREQ_FIELDS = {"system", "uptime", "message_count", "msg_status", "robot_err"}

    # 大字段：内容未变化时不随增量下发（详见模块 docstring）
    HEAVY_PATH_FIELDS = ("full_path_pts", "segment_labels", "region_polygon")

    # 是否把整份 diff 明细写进 ws_status 日志。明细需要递归规整 + json.dumps，
    # 而 log() 是在内部做级别过滤的 —— 参数会先被求值，默认级别下等于白算。
    _verbose_status_log = (
        str(get_config("log_level", "INFO", "ROBOT_LOG_LEVEL")).upper() == "DEBUG"
    )

    # ═══════════════════════════════════════════════════════
    #  方法一：采集包 — 获取全量状态 + 生成字段指纹
    # ═══════════════════════════════════════════════════════
    def _collect_state():
        """采集当前全量状态，生成各字段指纹，返回 (data, fp_dict, nav, full)

        full 是本次**完整**构建的快照，交由 publish_robot_status 复用 —— WS 增量广播与
        MQTT status 两个消费方共用同一次构建，省掉每拍第二次 build_status_data
        （整条路径点表重建 + 全量浮点规整，作业中每 0.5s 一次）。
        代价：诊断两份快照（robot_err / msg_status 的表遍历，量级几十 µs）从"仅推送拍"
        变成每拍都做 —— 与省下的整份构建相比可忽略。

        WS 视图 data 从它派生：诊断快照置空（与原先 include_diag=False 的取法逐字一致），
        注意**不能**在 full 上 pop —— MQTT 那份的告警评估要读 robot_err（p08 _internal_alerts）。
        """
        full = update_status(build_status_data())
        data = dict(full)
        data["robot_err"] = None
        data["msg_status"] = None
        # 参数版本号：仅 WS 下发（不进 build_status_data，避免污染 MQTT/REST 协议字段）。
        # 参数保存/恢复默认后 +1，App 据此自动刷新参数页，见 robot_state.bump_params_rev。
        data["params_rev"] = robot_state.params_rev

        slam_status = data["slam"]

        # ── gridmap（对齐 Ros1：仅建图中推送 map_diff 增量，非建图不推送）──
        # map_seq：本帧增量序号，纳入指纹参与"有变化"判定。map_diff 此前只能搭
        # 其它指纹变化的"顺风车"——而建图常是慢速直线（odom 指纹 x/y 取整到 1m、
        # yaw 取整到 1rad，十几秒才变一次），地图增量会被憋到 10s 心跳才推，
        # App 端表现就是"建图中地图长时间不动"。序号入指纹后，/map 每出一帧
        # 有效增量都立即触发一次推送（帧内无变化时 gridmap 不产 diff、不触发）。
        data.pop("map_diff", None)
        map_seq = ""
        if slam_status.get("is_mapping"):
            try:
                from sbkit.ros.core.gridmap import get_map_diff, get_map_stats
                md = get_map_diff()
                if md:
                    data["map_diff"] = md
                    map_seq = str(md.get("seq", ""))
                # 建图进度：已建面积（free+occ 已知格 × 分辨率²），给 App HUD 显示
                stats = get_map_stats()
                if stats:
                    res = stats.get("resolution", 0.0)
                    known = stats.get("free", 0) + stats.get("occ", 0)
                    data["mapping_progress"] = {
                        "area_m2": round(known * res * res, 2),
                        "known_cells": known,
                        "occ_cells": stats.get("occ", 0),
                        "resolution": res,
                    }
            except Exception:
                pass

        odom = data["odom"]
        # 里程计精度放宽：x/y 20cm、yaw 取整、total_distance 1m，避免静止漂移导致的误判
        odom_fp = f"{odom['x']:.0f}_{odom['y']:.0f}_{odom['yaw']:.0f}_{int(odom['total_distance'])}"
        slam_fp = f"{slam_status.get('available')}_{slam_status.get('is_mapping')}"
        nav = data.get("nav", {})
        nav_fp = "active" if nav.get("active") else ""
        lift = data.get("lift", {})
        lift_fp = str(lift.get("state", 0))
        mode_fp = data.get("robot_mode", "")
        map_fp = data.get("selected_map", "")

        map_pose = data.get("map_pose", {})
        # 空闲静止时 TF/SLAM 抖动约 1~5cm，角度抖动约 0.5~1°
        # x/y 用 .1f (10cm)、yaw 用 .1f 弧度(~5.7°)，避免微小抖动误判为变化
        map_pose_fp = f"{map_pose.get('available')}_{map_pose.get('x', 0):.1f}_{map_pose.get('y', 0):.1f}_{map_pose.get('yaw', 0):.1f}"

        # chassis_fb 直接取 build_status_data 已注入并规整过浮点的快照（非模拟模式下
        # 它就是 robot_state.get_chassis_fb_snapshot 的结果），只用来算指纹，
        # 不再重复取快照 / 二次 sanitize。
        chassis_fb = data.get("chassis_fb", {"ctrl_fb": {}, "bms_fb": {}, "error_fb": {}})
        # 电压取整（避免 0.1V 波动）、速度 0.1m/s 精度、SOC 整数
        chassis_fp = f"{chassis_fb.get('ctrl_fb', {}).get('gear', 0)}_{chassis_fb.get('ctrl_fb', {}).get('velocity', 0):.0f}_{chassis_fb.get('bms_fb', {}).get('soc', 0)}_{int(chassis_fb.get('bms_fb', {}).get('voltage', 0))}_{chassis_fb.get('bms_fb', {}).get('charging', False)}_{chassis_fb.get('error_fb', {}).get('error_fb_level', 0)}"

        # ── 研磨机专用指纹 ──
        vfd = data.get("vfd", {})
        vfd_fp = (f"{vfd.get('cmd','')}_{vfd.get('status','')}_{vfd.get('target_speed_rpm',0):.0f}_"
                  f"{vfd.get('run_speed_rpm',0):.0f}_{vfd.get('current_a',0):.1f}_"
                  f"{vfd.get('left_voltage_v',0):.0f}_{vfd.get('right_voltage_v',0):.0f}_"
                  f"{vfd.get('left_current_a',0):.1f}_{vfd.get('right_current_a',0):.1f}_"
                  f"{vfd.get('disc_rpm',0):.0f}")
        grinder = data.get("grinder", {})
        _fp_pts = grinder.get("full_path_pts") or []
        # 作业区域多边形：只在框选/清除时变化，属离散量，纳入指纹（详见 idle_fp 注释）
        _region_pts = grinder.get("region_polygon") or []
        # 区域多边形只用做指纹比对，而 grinder_fp 与 idle_fp 都要用它：
        # 这里 repr 一次复用，避免每拍把同一个多边形渲染两遍。
        _region_sig = repr(_region_pts)
        grinder_fp = (f"{grinder.get('path_variant',0)}_{grinder.get('edge_sweep',False)}_{grinder.get('servo_mode','')}_{grinder.get('obstacle_mode','')}_"
                      f"{grinder.get('ndt_confidence_raw',0):.2f}_{grinder.get('segment_progress','')}_"
                      f"{grinder.get('work_speed',0):.3f}_{grinder.get('turn_speed',0):.3f}_"
                      f"{len(_fp_pts)}_{grinder.get('full_path_variant',-1)}_{_region_sig}")

        # ── 辅助设备 + IO 指纹 ──
        # aux：4 个布尔单独做指纹；io 列表在任一相关状态（aux/在线/充电/升降/定位/触边/VFD）变化时重算
        aux = data.get("aux", {})
        aux_fp = f"{aux.get('grind_lift', False)}_{aux.get('water', False)}_{aux.get('fan', False)}_{aux.get('light', False)}"
        io_fp = (f"{aux_fp}_{data.get('robot_status', '')}_"
                 f"{chassis_fb.get('bms_fb', {}).get('charging', False)}_{lift.get('state', 0)}_"
                 f"{map_pose.get('available', False)}_{nav.get('obstacle_detected', False)}_"
                 f"{vfd.get('status', '')}")

        # ── 空闲稳定指纹 ──
        # 只保留"离散状态量"，剔除持续小幅抖动的模拟量：NDT 原始分（每秒跳）、
        # VFD 电流/母线电压（噪声）、底盘与定位的厘米级抖动。静止空闲时用它与上次
        # 比对判断是否"立即推"，否则这些噪声会把空闲误判成有变化 → 0.5s 一次刷屏。
        # 注意 grinder_fp 未含 working_width/robot_width，这里补上，否则空闲调参不推送。
        idle_fp = (
            f"{slam_fp}_{nav_fp}_{lift_fp}_{mode_fp}_{map_fp}_{chassis_fp}_{aux_fp}_{io_fp}_"
            f"{grinder.get('path_variant', 0)}_{grinder.get('edge_sweep', False)}_"
            f"{grinder.get('servo_mode', '')}_{grinder.get('obstacle_mode', '')}_"
            f"{grinder.get('working_width', 0)}_{grinder.get('robot_width', 0)}_"
            f"{grinder.get('work_speed', 0):.3f}_{grinder.get('turn_speed', 0):.3f}_"
            f"{grinder.get('segment_progress', '')}_{grinder.get('full_path_variant', -1)}_"
            f"{grinder.get('job_state', '')}_{grinder.get('resume_pending', False)}_"
            # 暂停原因/详情必须参与空闲指纹: 车停稳后置信度等模拟量不再变化,
            # 若只靠 job_state 变化搭车, 原因晚到一拍就会被憋到 10s 心跳
            f"{data.get('pause_reason', '')}_{data.get('pause_reason_detail', '')}_"
            # 横偏告警同理: 降速期间横偏是连续量, 只靠边沿触发会与 App 重连错开
            f"{data.get('lateral_warn', False)}_"
            f"{_region_sig}_{data.get('params_rev', 0)}_"
            f"{vfd.get('cmd', '')}_{vfd.get('status', '')}_"
            f"{vfd.get('target_speed_rpm', 0):.0f}_{vfd.get('run_speed_rpm', 0):.0f}_"
            f"{vfd.get('disc_rpm', 0):.0f}"
        )

        now = time.time()

        fp = dict(
            now=now,
            odom=odom_fp, slam=slam_fp, nav=nav_fp, lift=lift_fp,
            mode=mode_fp, map=map_fp, chassis=chassis_fp,
            map_pose=map_pose_fp, vfd=vfd_fp, grinder=grinder_fp,
            aux=aux_fp, io=io_fp, idle=idle_fp, map_seq=map_seq,
        )
        return data, fp, nav, full

    # ═══════════════════════════════════════════════════════
    #  方法二：推包 — 计算增量 diff 并推送给所有在线客户端
    # ═══════════════════════════════════════════════════════
    async def _push(data, fp, nav, full):
        """比对指纹 → 决策推送间隔 → 计算 diff → 推送给所有客户端"""
        nonlocal _last_broadcast_time, _last_full_data
        nonlocal _last_odom_fp, _last_slam_fp, _last_nav_fp, _last_lift_fp
        nonlocal _last_mode_fp, _last_selected_map, _last_chassis_fp, _last_map_pose_fp
        nonlocal _last_vfd_fp, _last_grinder_fp, _last_aux_fp, _last_io_fp, _last_idle_fp
        nonlocal _last_heavy_fields, _last_map_seq

        has_changes = (
            fp["odom"] != _last_odom_fp or fp["slam"] != _last_slam_fp or
            fp["nav"] != _last_nav_fp or fp["lift"] != _last_lift_fp or
            fp["mode"] != _last_mode_fp or fp["map"] != _last_selected_map or
            fp["chassis"] != _last_chassis_fp or
            fp["map_pose"] != _last_map_pose_fp or
            fp["vfd"] != _last_vfd_fp or fp["grinder"] != _last_grinder_fp or
            fp["aux"] != _last_aux_fp or fp["io"] != _last_io_fp or
            # 建图新帧到达（序号推进）即视为有变化；空串=本拍无新 diff，不参与
            bool(fp["map_seq"]) and fp["map_seq"] != _last_map_seq
        )
        time_since_last = fp["now"] - _last_broadcast_time

        # ── 空闲节流 ──
        # 静止且无导航/无作业时，模拟量噪声（NDT 原始分、VFD 电流母线电压、位姿
        # 厘米级抖动）会持续制造"有变化"的假象，使空闲也 0.5s 一推。空闲时改用
        # 稳定指纹 fp["idle"]（只含离散状态）判定：有离散变化立即推，否则 10s 心跳。
        odom_now = data.get("odom", {})
        vfd_now = data.get("vfd", {})
        nav_active = bool(nav.get("active"))
        vfd_running = (
            str(vfd_now.get("status", "")).upper() not in ("", "STOP")
            or float(vfd_now.get("run_speed_rpm", 0) or 0) > 1.0
            or float(vfd_now.get("disc_rpm", 0) or 0) > 1.0
        )
        # 建图中必须排除：建图用 fast_lio，/odom_base 不发布 ⟹ odom 速度恒为 0，
        # 会被误判成空闲；而空闲分支只比 idle_fp（不含 map_pose / map_seq），
        # 导致地图位姿与 /map 增量只能搭 10s 心跳 → App 上"车不动、图不长"。
        idle_now = (
            not robot_state.is_mapping
            and not nav_active and not vfd_running
            and abs(float(odom_now.get("linear_actual", 0) or 0)) < 0.01
            and abs(float(odom_now.get("angular_actual", 0) or 0)) < 0.01
        )

        client_count = robot_state.client_count
        # 新客户端接入后快照为空，需立即推全量（否则空闲节流会让它最多等 10s）
        snapshot_pending = client_count > 0 and not _last_full_data
        # 强制推送：导航结束/停障/建图结束/框选变更等时效性事件会置位
        # robot_state.force_broadcast。修复前主循环只在 _push 之后把标志清掉、
        # _push 从未读过它 → 这些"立即推一次"的意图全部落空，只能靠指纹变化或
        # 10s 心跳兜底（框选区域跨端显示最慢就是等这个心跳）。
        forced = robot_state.force_broadcast

        changed = (fp["idle"] != _last_idle_fp) if idle_now else has_changes
        heartbeat_only = (not changed) and time_since_last >= 10.0
        should_broadcast = changed or heartbeat_only or snapshot_pending or forced
        if not should_broadcast:
            if _last_broadcast_time == 0.0:
                log("ws_status", "BCAST", "跳过：首轮无变化（不应发生）")
            return

        # 消费掉强制标志（forced=True 时 should_broadcast 必然为 True，不会漏清）
        if forced:
            robot_state.force_broadcast = False

        # ── 更新指纹 ──
        _last_broadcast_time = fp["now"]
        _last_odom_fp = fp["odom"]
        _last_slam_fp = fp["slam"]
        _last_nav_fp = fp["nav"]
        _last_lift_fp = fp["lift"]
        _last_mode_fp = fp["mode"]
        _last_selected_map = fp["map"]
        _last_chassis_fp = fp["chassis"]
        _last_map_pose_fp = fp["map_pose"]
        _last_vfd_fp = fp["vfd"]
        _last_grinder_fp = fp["grinder"]
        _last_aux_fp = fp["aux"]
        _last_io_fp = fp["io"]
        _last_idle_fp = fp["idle"]
        # 地图序号只在真正带 diff 的拍更新（sticky）：无 diff 的拍保持旧值，
        # 避免其它原因触发的推送把序号清空、下一拍把同一份旧 diff 重推一遍
        if fp["map_seq"]:
            _last_map_seq = fp["map_seq"]

        # lift 不在这里重新规整：build_status_data 取的同样是
        # ros_bridge.get_lift_status()，并已随 data 一起 sanitize 过。

        # ── 计算增量 diff ──
        is_full_snapshot = not _last_full_data
        diff = {}
        for key, value in data.items():
            if key in HIGH_FREQ_FIELDS:
                continue
            if key == "nav" and value.get("active"):
                diff[key] = value   # 有导航中：附带 nav 全部数据
                continue
            if key not in _last_full_data or _last_full_data[key] != value:
                diff[key] = value

        if is_full_snapshot:
            diff = dict(data)
            diff.pop("robot_err", None)
            diff.pop("msg_status", None)

        # ── 大字段节流：内容与上次相同就不随增量下发 ──
        # grinder 是整对象替换语义，任一子字段变化都会带上整个 grinder；
        # 而 grinder 内 ndt_confidence_raw 等会持续抖动，未开始作业时
        # 也会把上千点的 full_path_pts 一起重推。内容没变时剔除大字段即可。
        grinder_now = data.get("grinder", {})
        heavy_now = {k: grinder_now.get(k) for k in HEAVY_PATH_FIELDS}
        if "grinder" in diff and not is_full_snapshot and heavy_now == _last_heavy_fields:
            diff["grinder"] = {k: v for k, v in diff["grinder"].items() if k not in HEAVY_PATH_FIELDS}
        _last_heavy_fields = heavy_now

        # 心跳推送时强制包含核心基础数据，避免只发送空的 action
        if heartbeat_only:
            diff["system"] = data.get("system")
            diff["uptime"] = data.get("uptime")
            diff["client_count"] = data.get("client_count")
        # 只在有客户端在线时保存快照，确保新客户端连接后下次广播能推送全量数据
        if client_count > 0:
            _last_full_data = {k: v for k, v in data.items() if k not in HIGH_FREQ_FIELDS}

        # ── 推送给所有在线客户端 ──
        disconnected = []
        status_payload = WsResponder.encode_ws_status(diff)
        for client in robot_state.get_clients_snapshot():
            try:
                await client.send_text(status_payload)
            except (WebSocketDisconnect, ConnectionError, RuntimeError):
                disconnected.append(client)

        # ── 日志 ──
        nav_stage = nav.get("stage", "")
        _LOG_EXCLUDE_KEYS = {"gridmap", "action", "map_diff"}
        log_data = {k: v for k, v in diff.items() if k not in _LOG_EXCLUDE_KEYS}
        # 大字段只记点数，避免日志被上千点路径刷爆
        if isinstance(log_data.get("grinder"), dict):
            _g = dict(log_data["grinder"])
            for _k in HEAVY_PATH_FIELDS:
                if _k in _g:
                    _g[_k] = f"<{len(_g[_k] or [])} 点>"
            log_data["grinder"] = _g
        log_label = "HEARTBEAT" if heartbeat_only else "STATUS"
        _status_msg = (
            f"mode={fp['mode']}, "
            f"odom=({data['odom']['x']:.1f},{data['odom']['y']:.1f},{data['odom']['yaw']:.0f}°), "
            f"nav={nav_stage}, clients={client_count}"
        )
        if _verbose_status_log:
            _status_msg += f" | data={json.dumps(_clean_log_object(log_data), ensure_ascii=False, default=str)}"
        else:
            _status_msg += f" | keys={len(log_data)}"
        log("ws_status", log_label, _status_msg)

        # ── 清理断开的客户端 ──
        for client in disconnected:
            client_ip = client.client.host if client.client else "unknown"
            robot_state.remove_client(client)
            log("ws", "DISCONNECT", f"客户端 {client_ip} 已断开(广播检测), 当前在线: {robot_state.client_count}")

    # ═══════════════════════════════════════════════════════
    #  主循环
    # ═══════════════════════════════════════════════════════
    _loop_count = 0
    _paused_logged = False
    _first_collect_logged = False
    while True:
        _loop_count += 1
        try:
            # 无 WS 客户端 + MQTT 离线时没有任何消费方（publish_robot_status 也会直接
            # return）。此时跳过全量采集：build_status_data 要重建整条路径点表、递归
            # 规整全部浮点，再与上一拍做深比较，全是白算。任一侧出现消费方即自动恢复。
            if robot_state.client_count == 0:
                if not _paused_logged:
                    _paused_logged = True
                    log("ws_status", "BCAST",
                        "无 App 客户端，暂停状态采集")
            else:
                if _paused_logged:
                    _paused_logged = False
                    log("ws_status", "BCAST", "状态采集已恢复")
                data, fp, nav, full = _collect_state()
                if not _first_collect_logged:
                    _first_collect_logged = True
                    log("ws_status", "BCAST", f"首轮采集成功, keys={list(data.keys())}, client_count={robot_state.client_count}")
                await _push(data, fp, nav, full)
        except asyncio.CancelledError:
            log("ws_err", "BCAST", "broadcast 任务被取消")
            raise
        except Exception as e:
            import traceback
            log("ws_err", "BCAST", f"broadcast 异常(#{_loop_count}): {type(e).__name__}: {e}")
            log("ws_err", "BCAST", traceback.format_exc())

        # reset_snapshot: 有新客户端连接，重置快照使下次广播发全量
        try:
            if robot_state.reset_snapshot:
                _last_full_data = {}
                robot_state.reset_snapshot = False
                log("ws_status", "RESET", "新客户端接入，重置广播快照")
        except Exception as e:
            log("ws_err", "BCAST", f"reset_snapshot 异常: {type(e).__name__}: {e}")

        # force_broadcast 的消费已移到 _push 内（读标志 → 强制推 → 紧跟清标志）。
        # 这里不再复位：原本在这清标志会让"本拍读取之前未置位"的事件被静默丢掉，
        # 而现在若在 _push 之后才置位，应留到下一轮（0.5s 后）被消费。

        # 1s 心跳任务：清扫记录累加、任务管理器推进（广播循环 0.5s/次，偶数次触发）
        if _loop_count % 2 == 0:
            try:
                from app.services import sweep_record as _sr
                _sr.tick()
            except Exception as e:
                log("ws_err", "SWEEP_TICK", f"{type(e).__name__}: {e}")
            try:
                # 开机统计跨天滚动：保证"开机时长每天一行"（真机常年不停机也照常落行）
                from app.services import daily_stats as _ds
                _ds.ensure_today()
            except Exception as e:
                log("ws_err", "BOOT_ROLL", f"{type(e).__name__}: {e}")
            try:
                from app.services import task_manager as _tm
                # tick() 会同步下发导航目标(Action), 放线程池避免阻塞广播事件循环
                await asyncio.to_thread(_tm.tick)
            except Exception as e:
                log("ws_err", "TASK_TICK", f"{type(e).__name__}: {e}")

        await asyncio.sleep(0.5)


async def broadcast_upgrade_status():
    """升级状态推送 — 观察 update.sh 状态与平台 MQTT 固件会话，内容变化即推一帧

    两个来源：
      1. update.sh 的 /tmp 状态文件（本地点「立即升级」、平台 apply 拉起刷写后的阶段）；
      2. p09_firmware_handler 的固件会话（平台下发 OTA 后**取包阶段**只有这份状态，
         不写 /tmp），映射成同一套 status/message 口径后平板才会立刻弹进度窗。

    升级末尾的 `systemctl restart robot-controller` 会结束本进程、WS 随之断开，
    窗口期内的 done/error 由 ws.py 的连接初始帧补推，不依赖本协程存活。
    """

    def _view() -> tuple[dict, str]:
        """当前 App 应看到的升级状态 → (状态, 来源)"""
        return read_update_status(), "update"

    def _status_epoch(status: dict) -> float:
        try:
            return datetime.datetime.fromisoformat(str(status.get("time") or "")).timestamp()
        except Exception:
            return 0.0

    # 启动先取基线：当前值已随各客户端的连接初始帧推过，不必再补一帧；
    # 基线只是本协程的比对基准，取到后这台车「升级进度」的每一次变化都会推。
    last, last_source = _view()
    fw_seen_at = time.time() if last_source == "firmware" else 0.0
    # 平台会话 abort / 超时后，/tmp 里可能留着上一次升级的旧终态。记住那份「过期状态」，
    # 在它被新值覆盖前一直按「已中止」推送，避免平板把旧的 done 当成本次升级完成。
    fw_abort_guard: dict | None = None
    log("ws_update", "START",
        f"broadcast_upgrade_status 任务已启动, 当前: {last.get('status')} ({last_source})")
    while True:
        try:
            cur, source = _view()
            if source == "firmware":
                fw_abort_guard = None
                # 平台会话从这一刻起算；会话结束时要靠它区分「本轮刷写成功的终态」
                # 与「/tmp 里上一次升级遗留的旧终态」。
                if last_source != "firmware":
                    fw_seen_at = time.time()
            elif last_source == "firmware":
                # 会话消失：只有本轮开始之后落下的终态才算本次结果。否则是平台
                # abort / 会话超时（设备没刷写），不能把旧的 done 当成本次「升级完成」。
                fresh_terminal = (
                    cur.get("status") in ("done", "rolled-back", "error")
                    and _status_epoch(cur) >= fw_seen_at - 1
                )
                if fresh_terminal:
                    fw_abort_guard = None
                else:
                    fw_abort_guard = dict(cur)
                    cur = {"status": "error", "message": "平台升级已中止，未执行刷写"}
            elif fw_abort_guard is not None:
                # 旧终态还没被新状态覆盖 → 继续保持「已中止」，而不是回退成旧的 done。
                if cur == fw_abort_guard:
                    cur = {"status": "error", "message": "平台升级已中止，未执行刷写"}
                else:
                    fw_abort_guard = None
            if cur != last:
                pushed = 0
                for client in robot_state.get_clients_snapshot():
                    try:
                        await WsResponder.push_upgrade_status(client, cur)
                        pushed += 1
                    except (WebSocketDisconnect, ConnectionError, RuntimeError):
                        robot_state.remove_client(client)
                log("ws_update", "PUSH",
                    f"{cur.get('status')} | {cur.get('message')} | clients={pushed}")
            last = cur
            last_source = source
        except asyncio.CancelledError:
            log("ws_err", "UPDATE", "升级状态推送任务被取消")
            raise
        except Exception as e:
            log("ws_err", "UPDATE", f"升级状态推送异常: {type(e).__name__}: {e}")

        await asyncio.sleep(1.0)
