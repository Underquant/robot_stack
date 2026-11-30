"""
区域作业路由 (region_server Action 模式, 对齐 ROS2 region_server 协议 0x1501~0x1509):
  POST /selected        → 0x1501 发布框选作业区域
  GET  /current         → robot_state 快照
  POST /start           → 0x1503 开始自动作业 (异步+feedback)
  POST /stop            → 0x1504 停止作业 (暂停, 可续)
  POST /abort           → 0x1509 结束作业 (作废车机现场 + 清后端选区)
  POST /obstacle-mode   → 0x1508 避障模式 (stop=只停障/off=停障关/detour=绕障)
  POST /servo-mode      → 舵机/伺服模式 (独立话题, 不走 region action)

支持 SIMULATION_MODE：true 时不发 action goal，只记录并保存到 robot_state
"""

import asyncio
from fastapi import APIRouter, Depends, Request
from app.utils import AppError, OperationLogger
from app.utils.robot_helpers import (
    check_task_start_available, check_job_hardware_ready, clear_job_cache,
    is_nav_running, is_task_running, require_polygon_points,
    sync_work_settings_to_robot, sync_region_to_robot,
)
from sbkit.ros.vendors.grinder.job_utils import (
    estimate_region_stats, decode_path_variant,
    segment_progress_text,
)
from sbkit.ros.vendors.grinder.vfd_hw import publish_vfd_speed
from sbkit.ros import (
    ros_bridge, robot_state, send_region_command,
    CMD_REGION_PUBLISH, CMD_REGION_START, CMD_REGION_STOP, CMD_REGION_OBSTACLE,
    CMD_REGION_ABORT,
)
from sbkit.ros.config import SIMULATION_MODE
from sbkit import get_current_user, ok_result, log

router = APIRouter(prefix="/api/v1/region")


@router.post("/selected")
async def post_selected_region(data: dict, request: Request, current_user: dict = Depends(get_current_user)):
    """
    请求格式：
    {
      "frame_id": "map",                         // 地图坐标系
      "points": [[x1,y1],[x2,y2],[x3,y3],[x4,y4]]   // 多边形顶点世界坐标
    }

    返回：含段数统计、面积估算、模拟模式标识
    """
    op_log = OperationLogger(current_user, request, module="region", action_type="UPDATE")
    points = require_polygon_points(data)
    frame = data.get("frame_id", "map")

    # 导航/作业进行中禁止重算清扫路径：新路径会覆盖执行端正在跟踪的路径并让它切到
    # GO_TURN，正在执行的任务被无声打断（判据与 mapPath 共用）
    if is_task_running():
        msg = "导航/作业进行中，无法重算清扫路径：新路径会覆盖执行端正在跟踪的路径。请先停止。"
        await op_log("发布框选区域被拒绝: 任务进行中", result=1, error_message=msg)
        raise AppError(status_code=409, message=msg)

    # 标准化为 [x,y,z]
    normalized_points = []
    for p in points:
        try:
            if len(p) < 2:
                raise ValueError("坐标不足2维")
            normalized_points.append([float(p[0]), float(p[1]), float(p[2]) if len(p) >= 3 else 0.0])
        except Exception as e:
            raise AppError(status_code=400, message=f"points 元素格式错误: {e}，期望 [x, y] 或 [x, y, z]")

    if not SIMULATION_MODE:
        # 这里**不校验定位**：选区域 / 选方案只让车机算一条覆盖路径，本身不产生运动。
        # 车机侧 _coverage_geometry 只依赖选区多边形，_with_approach 在无位姿时直接跳过
        # 进段、保留覆盖路径 —— 所以未标原点 / NDT 未收敛时也能预览弓字/螺旋路径。
        # 真正"不能起步"的门禁仍在开始作业那一拍（REST /region/start 的
        # check_job_hardware_ready、region_server 0x1503/0x1505 的置信度门槛、App
        # AutoFragment.startJob），定位不可用时机器人不会动。
        # MQTT 侧 grind_region 保留协议 21 § 4506 的定位门槛；REST 是 App 预览入口，
        # 提前拦截只会让"没定位就看不到路径"，与作业安全无关。
        # 补推作业设置（宽度/车体宽/方案/避障/舵机）：车机侧参数是内存值，节点重启即
        # 回硬编码初值，而后端存的是用户设的值 → 不补推则本次重算仍按初值规划
        failed = await asyncio.to_thread(sync_work_settings_to_robot)
        if failed:
            log("grinder", "SYNC_SETTINGS_FAIL", "; ".join(failed))
        # region_server 0x1501: 统一走 Action 入口, 由 region_server 校验并发布 /selected_region
        res = await asyncio.to_thread(send_region_command, CMD_REGION_PUBLISH, points=normalized_points)
        if res.get("status") != "success":
            log("grinder", "REGION_PUBLISH_FAIL", f"{res.get('message', '')}")
            raise AppError(status_code=502, message=res.get("message", "发布框选区域失败"))
        # 同步写入本地区域多边形：主控未回传 /full_path 时，
        # 供本地 mapPath 兜底生成路径使用真实框选区域（方案 B：不依赖 master_panel）
        robot_state.set_region_polygon(normalized_points)
        log("grinder", "REGION_PUBLISH", f"{len(normalized_points)} points, frame={frame}")
    else:
        log("grinder", "SIM_selected_region", f"{len(normalized_points)} points, sim=true")
        # 模拟模式：保存多边形，供模拟数据生成器生成 full_path
        robot_state.set_region_polygon(normalized_points)

    # 估算统计，供前端显示
    # 重新框选 = 以新现场取代旧现场：车机侧断点已由 segment_planner 在首批规划里清掉，
    # 后端"上次作业被打断"的待确认标记也要一起消费，否则下次开机仍会弹"是否继续作业"
    robot_state.clear_resume_pending()
    variant = robot_state.path_variant
    stats = estimate_region_stats(
        normalized_points,
        variant=variant,
        working_width=robot_state.working_width,
        robot_width=robot_state.robot_width,
        # 预计时长必须用真实作业速度，不能用函数内的兜底值（见 grinder_utils._DEFAULT_SPEED_MPS）
        speed_mps=robot_state.work_speed,
    )
    # 补全上下文字段，供 WS 推送 / /region/current 回填
    stats["variant"] = variant
    stats["working_width"] = round(robot_state.working_width, 3)
    stats["robot_width"] = round(robot_state.robot_width, 3)
    robot_state.region_stats = stats
    # 模拟模式：写入进度文本，便于 WS 推送
    if SIMULATION_MODE:
        # 分母必须是**末段号** = 段数 - 1：车机 segment_planner._publish_progress 用的就是
        # len(segments)-1，而 estimate_region_stats 返回的 total_segments 是**段数**。
        # 直接拿段数当分母会让下游 segment_count()（末段号+1，见 sweep_record）多算一段。
        total = stats["total_segments"] or 0
        robot_state.segment_progress = segment_progress_text(0, total - 1, 0) if total > 0 else ""

    await op_log(
        f"发布框选区域 {len(normalized_points)} 顶点 "
        f"area={stats['total_area_m2']}m² segments={stats['total_segments']} (sim={SIMULATION_MODE})"
    )
    info = decode_path_variant(variant)
    return ok_result({
        "points_count": len(normalized_points),
        "frame_id": frame,
        "simulation": SIMULATION_MODE,
        "variant": variant,
        "variant_description": info.description,
        **stats,
    })


@router.delete("/selected")
async def clear_selected_region(request: Request, current_user: dict = Depends(get_current_user)):
    """清除框选区域 → 切换为"全图覆盖"模式。

    实现: 发布空 PolygonStamped(/selected_region, 0x1501 空顶点),
    segment_planner 收到空多边形后按整张已探明地图(空闲栅格包围盒)生成路径。
    """
    op_log = OperationLogger(current_user, request, module="region", action_type="UPDATE")
    if is_task_running():
        msg = "导航/作业进行中，无法清除作业区域重算路径。请先停止。"
        await op_log("清除框选区域被拒绝: 任务进行中", result=1, error_message=msg)
        raise AppError(status_code=409, message=msg)

    if not SIMULATION_MODE:
        # 空点列表 = 全图模式信号 (region_server / segment_planner 已支持)
        res = await asyncio.to_thread(send_region_command, CMD_REGION_PUBLISH, points=[])
        if res.get("status") != "success":
            log("grinder", "REGION_CLEAR_FAIL", f"{res.get('message', '')}")
            raise AppError(status_code=502, message=res.get("message", "清除作业区域失败"))
        robot_state.set_region_polygon([])
    else:
        log("grinder", "SIM_clear_region", "sim=true → 全图模式")
        robot_state.set_region_polygon([])

    robot_state.region_stats = None
    # 全图模式也是"新现场取代旧现场"，待确认的中断标记一并消费（同上）
    robot_state.clear_resume_pending()
    await op_log("清除框选区域 → 全图覆盖模式")
    return ok_result({
        "message": "已切换为全图覆盖模式",
        "whole_map": True,
        "simulation": SIMULATION_MODE,
    })


@router.get("/current")
async def get_current_region(current_user: dict = Depends(get_current_user)):
    """查看当前 robot_state 中的 grinder 快照（用于前端恢复 UI）"""
    snap = robot_state.get_grinder_snapshot()
    return ok_result({
        **snap,
        "simulation": SIMULATION_MODE,
        "variant_description": decode_path_variant(snap["path_variant"]).description,
        "region_stats": robot_state.get_region_stats(),
        "selected_points_count": len(snap.get("region_polygon") or []),
    })


@router.post("/obstacle-mode")
async def set_obstacle_mode(data: dict, request: Request, current_user: dict = Depends(get_current_user)):
    """设置避障模式：{ "mode": "stop" }（只停障，默认）/ { "mode": "detour" }（绕障）/
    { "mode": "off" }（停障关）

    语义沿革：2026-09-27 锁死为「只停障」；2026-09-28 放开成二值停障开关(stop/off)；
    **2026-10-16 按现场要求重新放行 'detour'（绕障）** —— 执行端在 FOLLOW 段横向平移绕
    行人，绕不动（距段尾太近/障碍过宽/绕行超时/障碍已贴车）退回零速。

    车机侧同步放开：region_server 0x1508 接受 stop/detour/off；执行端
    path_follower._obstacle_mode_cb 以同一白名单兜底，其余入参一律忽略。
    另：作业**终局**（完成/取消/超时/结束作业 0x1509）时车机会自动复位回 stop（每次作业
    默认开）；**「暂停」(0x1504) 不复位** —— 暂停后用 /resume 0x1505 接着跑仍属同一次作业，
    用户设的模式要保持（2026-09-30 现场：暂停把停障悄悄复位回开，再点继续就带着「开」跑）。
    后端状态由执行端的 /obstacle_status 回执镜像（见 sbRos/core/ros_twist.py），不在这里写死。
    """
    op_log = OperationLogger(current_user, request, module="region", action_type="UPDATE")
    mode = str(data.get("mode", "stop")).strip().lower()
    if mode not in ("stop", "detour", "off"):
        msg = "mode 只能是 'stop'(只停障)/'detour'(绕障)/'off'(停障关)"
        await op_log("避障模式设置失败", result=1, error_message=msg)
        raise AppError(status_code=400, message=msg)
    if SIMULATION_MODE:
        robot_state.obstacle_mode = mode
    else:
        # region_server 0x1508: 统一走 Action 入口, 由 region_server 发布 /obstacle_mode
        res = await asyncio.to_thread(send_region_command, CMD_REGION_OBSTACLE, mode=mode)
        if res.get("status") != "success":
            log("grinder", "REGION_OBSTACLE_FAIL", f"{mode}: {res.get('message', '')}")
            await op_log("避障模式设置失败", result=1, error_message=res.get("message", ""))
            raise AppError(status_code=502, message=res.get("message", "设置避障模式失败"))
        # 同步保存本地状态，便于下次读取
        robot_state.obstacle_mode = mode
    _label = {"stop": "只停障", "detour": "绕障", "off": "停障关"}[mode]
    await op_log(f"避障模式切换为: {_label} (sim={SIMULATION_MODE})")
    return ok_result({"mode": mode, "simulation": SIMULATION_MODE})


@router.post("/start")
async def start_region_job(data: dict = None, request: Request = None,
                           current_user: dict = Depends(get_current_user)):
    """开始自动作业 (region_server 0x1503)。

    请求: {
        "timeout": 7200,        # 可选, 作业时长上限(秒), 默认 7200
        "seg_from": 0,          # 可选, 起始段(绝对 0-based, 与车机段标签 /segment_labels 同口径)
        "seg_to": -1            # 可选, 结束段; -1 = 到末尾。两个都不带 = 不限段范围(整条路径)
    }

    段范围来自 App 的「确定开始」对话框: 车机 segment_planner 从 seg_from 段开始逐段下发,
    走到 seg_to 段即判定作业完成(不再等后台把剩余段算完)。
    """
    op_log = OperationLogger(current_user, request, module="region", action_type="EXECUTE")
    # 只能从空闲启动：建图/导航/手动/充电中启动会与在跑的任务争抢底盘
    block = check_task_start_available("开始作业")
    if block:
        await op_log("开始作业失败", result=1, error_message=block)
        raise AppError(status_code=409, message=block)
    # 段范围先校验: 非法值不进 Action(否则会在 action_region 里 int() 抛错变成 500)
    seg_from = seg_to = None
    if isinstance(data, dict) and ("seg_from" in data or "seg_to" in data):
        try:
            seg_from = int(data.get("seg_from", 0))
            seg_to = int(data.get("seg_to", -1))
        except (TypeError, ValueError):
            msg = "段范围必须是整数"
            await op_log("开始作业失败", result=1, error_message=msg)
            raise AppError(status_code=400, message=msg)
        if seg_from < 0 or (seg_to >= 0 and seg_to < seg_from):
            msg = f"段范围不合法: 第 {seg_from} 段 ~ 第 {seg_to} 段"
            await op_log("开始作业失败", result=1, error_message=msg)
            raise AppError(status_code=400, message=msg)
    if not SIMULATION_MODE:
        # 硬件与定位前置（与 MQTT grind_job 同一道门禁，协议 21 § 业务码 4501/4502/4506）：
        # 上面 check_task_start_available 只管运行态，电机故障 / 变频器母线异常 / 未标原点
        # 定位不可用时 REST 侧本来会照发 0x1503 —— 车机带着故障开磨盘、或按错误位姿规划。
        # 统一映射 409（车机现场状态冲突，需人工处理后再来），与运行态门禁同码；业务码只
        # 进审计日志，不放进给用户看的 message。
        blocked = check_job_hardware_ready("开始作业")
        if blocked:
            await op_log("开始作业失败", result=1, error_message=f"[{blocked[0]}] {blocked[1]}")
            raise AppError(status_code=409, message=blocked[1])
    if SIMULATION_MODE:
        # 模拟模式：直接写状态，供 WS 推送看到"作业进行中"
        robot_state.begin_job()
        await op_log(f"开始自动作业 (sim=True)"
                     + (f" 段范围 第 {seg_from} ~ 第 {seg_to} 段" if seg_from is not None else ""))
        return ok_result({"message": "作业已开始", "simulation": True})
    timeout = None
    if isinstance(data, dict) and data.get("timeout") is not None:
        try:
            timeout = float(data.get("timeout"))
        except (TypeError, ValueError):
            timeout = None
    # 补推作业选区(同 /path/set-variant)：车机 segment_planner 的选区是内存值，节点重启
    # (部署发布)即丢，不补推则"开始作业"只会让执行端拿到 cmd=start 却没有 /global_path，
    # 机器人停在原地而 App 显示"作业已开始"。纯配置指令不涉及运动；车机侧选区未变会
    # 自行跳过重算，因此"停止后再次开始接着走"的进度不会被清掉。
    failed_region = await asyncio.to_thread(sync_region_to_robot)
    if failed_region:
        log("grinder", "SYNC_REGION_FAIL", failed_region)
    kwargs = {}
    if timeout is not None:
        kwargs["timeout"] = timeout
    if seg_from is not None:
        kwargs["seg_from"] = seg_from
        kwargs["seg_to"] = seg_to
    # 与遥控页"先设转速再启动"同口径：车机 region_server 开磨盘时只发 /vfd/status(开关)、
    # 不发转速，变频器会按 0x4012 里残留的值转 —— 与界面滑条设定值不一致。故在 0x1503
    # 之前先补一次后台当前目标转速（滑条改动落在 robot_state.vfd_target_speed）。
    await asyncio.to_thread(publish_vfd_speed, robot_state.vfd_target_speed)
    res = await asyncio.to_thread(send_region_command, CMD_REGION_START, **kwargs)
    if res.get("status") != "success":
        await op_log("开始作业失败", result=1, error_message=res.get("message", ""))
        raise AppError(status_code=502, message=res.get("message", "开始作业失败"))
    # 顶层模式切到 JOB("路径中")：否则作业期间 robot_mode 仍是 idle，
    # App 状态栏显示"空闲"、手动摇杆/建图门禁全部放行 → 状态打架。
    # 结束出口由 action_region 的 result waiter 回调统一负责(含自然跑完/被停/失败)。
    robot_state.begin_job()
    # 作业会话（协议 10 § 任务上报）：REST 起作业原先不建会话，于是"作业开始/结束"两条
    # HTTP 上报一条都发不出去（车机 data/task_session.json 从不生成、离线队列恒空）。
    # 这里与 MQTT 的 grind_job 同一口径 —— 会话建起来后，段明细与自然跑完的终态由
    # p21_task_result.tick()（挂在 status 广播节拍上）自动补齐，无需在此手动收尾。
    from sbRosMqtt.src import p21_task_result as task_result
    # 暂停后"再点开始"，App 打的仍是 0x1503（0x1505 续打从未被调用过）：车机侧是接着走
    # 同一作业（10-06 17:35 实测 0x1504 后 4s 又 0x1503，sweep_record 仍是一条），故不能
    # 新开会话 —— 否则 begin() 会把暂停中的会话按"被新的开始作业顶替"补报成 cancelled，
    # 平台侧看到作业被提前结束。车机为 paused 且会话仍在 = 续打，沿用原会话（同 MQTT resume）。
    resuming = robot_state.job_state == "paused" and bool(task_result.current_job_id())
    if not resuming:
        task_result.begin()
    await op_log("开始自动作业 (region_server 0x1503)"
                 + (f" 段范围 第 {seg_from} ~ "
                    f"{'末尾' if seg_to < 0 else f'第 {seg_to}'} 段"
                    if seg_from is not None else ""))
    return ok_result({"message": res.get("message", "作业已开始"), "simulation": False})


@router.post("/stop")
async def stop_region_job(request: Request, current_user: dict = Depends(get_current_user)):
    """停止自动作业 (region_server 0x1504)"""
    op_log = OperationLogger(current_user, request, module="region", action_type="EXECUTE")
    if SIMULATION_MODE:
        robot_state.end_job()
        await op_log("停止区域作业 (sim=True)")
        return ok_result({"message": "作业已停止", "simulation": True})
    res = await asyncio.to_thread(send_region_command, CMD_REGION_STOP)
    if res.get("status") != "success":
        await op_log("停止作业失败", result=1, error_message=res.get("message", ""))
        raise AppError(status_code=502, message=res.get("message", "停止作业失败"))
    # 兜底复位 JOB 模式(幂等)：正常路径下 action_region 的 result waiter 回调也会复位，
    # 这里保证即使 goal 未及时返回也不把状态卡在"路径中"
    robot_state.end_job(servo=None)
    await op_log("停止区域作业 (region_server 0x1504)")
    return ok_result({"message": res.get("message", "作业已停止"), "simulation": False})


@router.post("/abort")
async def abort_region_job(request: Request, current_user: dict = Depends(get_current_user)):
    """结束作业 (region_server 0x1509)：停车 + 作废车机现场 + 清后端选区

    与 /stop 的区别：/stop 是**暂停**（车机保留已算好的段与进度，再点开始接着走）；
    /abort 是**结束** —— 车机丢弃段/进度/选区，后端缓存的选区也一并清空，回到
    "未选区域"的初始状态，必须重新选区域才能作业。
    """
    op_log = OperationLogger(current_user, request, module="region", action_type="EXECUTE")
    # 点选导航在跑时不接受: 0x1509 会发 /master_panel/cmd=stop 把执行端停下, 会打断导航
    if is_nav_running():
        msg = "点选导航进行中，请先停止导航再结束作业"
        await op_log("结束作业被拒绝: 导航进行中", result=1, error_message=msg)
        raise AppError(status_code=409, message=msg)
    if SIMULATION_MODE:
        clear_job_cache()
        await op_log("结束区域作业 (sim=True)")
        return ok_result({"message": "作业已结束", "simulation": True})
    res = await asyncio.to_thread(send_region_command, CMD_REGION_ABORT)
    if res.get("status") != "success":
        await op_log("结束作业失败", result=1, error_message=res.get("message", ""))
        raise AppError(status_code=502, message=res.get("message", "结束作业失败"))
    # 兜底复位 JOB 模式(幂等)：与 /stop 同理。2026-10-17 现场踩到:
    # path_follower 被部署重启杀掉后, 区域 Action 的 result waiter 没有回调,
    # robot_mode 一直停在 JOB("路径中") → App 主按钮显示"继续"、点它走 /region/start
    # 又被 JOB 门禁挡回, 死循环且 /abort 成功后也不复位。
    robot_state.end_job(servo=None)
    # 作业会话收尾（协议 10 § 任务上报）：与 MQTT 的 grind_job abort 同一口径 —— "结束作业"
    # 是人工提前结束，按 cancelled 报（段进度已满时 p21_task_result 会自行收敛为 success）。
    # **必须在 clear_job_cache() 之前**：finish() 要从 segment_progress 取"完成 N/M 段"，
    # 清完缓存再取全是 0（MQTT 侧同一处也踩过这个坑）。
    from sbRosMqtt.src import p21_task_result as task_result
    task_result.finish("cancelled", note="人工结束作业")
    # 后端缓存必须一起清零: 否则下次"开始作业"前的选区补推(sync_region_to_robot)会把
    # 刚作废的旧选区重新推回车机, 机器人又照着它跑起来 —— 与"结束"的语义正好相反。
    # 现场已作废 → 开机弹框的"待确认"标记一并消费掉（五连清缓存见 clear_job_cache）
    clear_job_cache()
    await op_log("结束区域作业 (region_server 0x1509)")
    return ok_result({"message": "作业已结束", "simulation": False})


@router.post("/servo-mode")
async def set_servo_mode(data: dict, request: Request, current_user: dict = Depends(get_current_user)):
    """舵机/伺服模式切换（磨头升降等）。与真实主控一致：发布 /mode。

    { "mode": "manual" | "auto" }
    """
    op_log = OperationLogger(current_user, request, module="region", action_type="UPDATE")
    mode = str(data.get("mode", "manual")).strip().lower()
    if mode not in ("manual", "auto"):
        msg = "mode 必须是 'manual'(手动) 或 'auto'(自动)"
        await op_log("舵机模式失败", result=1, error_message=msg)
        raise AppError(status_code=400, message=msg)
    if SIMULATION_MODE:
        robot_state.servo_mode = mode
    else:
        # 与主控一致：/mode
        try:
            ros_bridge.publish_topic("/mode", "std_msgs/String", {"data": mode})
        except Exception as e:
            log("grinder", "PUB_mode_FAIL", f"{mode}: {e}")
        # 与主控 _on_auto 一致：切入自动模式时同时发 confirm_init 确认初始位姿
        if mode == "auto":
            try:
                ros_bridge.publish_topic("/lightning/confirm_init", "std_msgs/Empty", {})
            except Exception as e:
                log("grinder", "PUB_confirm_init_FAIL", f"{e}")
        robot_state.servo_mode = mode
    await op_log(f"伺服模式切换为: {'手动' if mode == 'manual' else '自动'} (sim={SIMULATION_MODE})")
    return ok_result({"mode": mode, "topic": "/mode", "simulation": SIMULATION_MODE})
