"""
设备配置页路由 —— 机器型号 / 雷达类型 / 雷达网口 / 底盘串口的集中读写入口。

与「参数设置」页（app/routes/sweep_params.py）的分工：
  * 雷达网口（grinder_1_5_2 的 lidar_net_iface）、底盘串口设备与波特率（grinder_1_3_7 的
    chassis_serial_port / chassis_serial_baud）本就是普通参数项，读写仍走既有
    /api/v1/config/params 系列 —— 本模块只在 GET /device-options 里把它们的现值与选项
    一并回给 App（省一次往返），写入由 App 直接调参数接口（保存即下发/重启，护栏与超时
    都在那条链上，不在本模块重复实现）。
  * 机器型号（robot_type）与雷达类型（lidar_type）此前**没有任何远程切换入口**
    （robot_type 仅 MQTT configWrite 可改，lidar_type 全仓只读），本模块补上 HTTP 入口。

两条链的生效方式不同，都在响应里用 restart_required 如实回给 App：
  - robot_type：apply_robot_type 热切换机型常量 / 业务模块集 / 参数表模板；点云主题变了
    则立刻重派生到 ROS 侧两个消费端配置，但**跑着的建图 / 定位进程**要重启主控才换源。
  - lidar_type：驱动的 launch/config 文件名在进程启动时冻结（app/services/lidar_apply.py
    的 _LAUNCH_SUB/_CONFIG_SUB），必须重启主控（start.sh 开机重读 config.yaml 重解析）
    才换驱动 —— 故恒 restart_required=True。

重启主控由 POST /api/v1/robot/restart 负责：复用自检一键修复里那套「脱离服务 cgroup 的
延迟重启」（app/utils/selfcheck_repair.py），否则 systemctl restart 会连本进程一起被杀、
重启发不出去。
"""

from fastapi import APIRouter, Depends, Request

from app.config import APP_VERSION
from app.services import grinder_params as gp
from app.utils import AppError, OperationLogger
from sbkit import get_current_user, ok_result, log, set_robot_type
from sbkit.ros import config as ros_config, robot_state
from sbkit.ros.config import SIMULATION_MODE
from sbkit.models import list_models, load_lidars, resolve_model

router = APIRouter(prefix="/api/v1/robot")


def _field_def(group_key: str, field_key: str) -> dict:
    """取参数分组里某字段的定义（选项 / 类型），取不到回空 dict"""
    group = gp.get_group_def(group_key) or {}
    for f in group.get("fields") or []:
        if f.get("key") == field_key:
            return f
    return {}


def _field_value(group_key: str, field_key: str, default=None):
    """取参数分组里某字段的当前值（合并了默认值，字段必然存在）"""
    values = gp.get_group_values(group_key) or {}
    return values.get(field_key, default)


def _model_options() -> list[dict]:
    """机型选择项 —— 值 = robot_type，标签 = 头数（1头 / 2头 / 3头）

    机型**只让选不让填**（填错 = 点云链断、车动不了），故选项来自 list_models() 白名单。
    """
    out = []
    for name in list_models():
        try:
            heads = resolve_model(name)["heads"]
        except Exception:
            heads = "?"
        out.append({"value": name, "label": f"{heads}头"})
    return out


@router.get("/device-options")
async def get_device_options(current_user: dict = Depends(get_current_user)):
    """设备配置页所需的全部现值与候选项（一次读全，App 一次渲染）

    含机器人型号 / 雷达类型两个可切换项 + 雷达网口 / 底盘串口 / 波特率三个参数项的现值与选项。
    雷达网口 / 串口 / 波特率的选项取自参数分组定义，保证与参数页同一份候选项（不会两处漂移）。
    """
    return ok_result({
        "version": APP_VERSION,
        "robot_type": ros_config.ROBOT_TYPE,
        "lidar_type": ros_config.ROBOT_LIDAR,
        "models": _model_options(),
        "lidars": [{"value": n, "label": n} for n in sorted(load_lidars())],
        "lidar_net_iface": _field_value("grinder_1_5_2", "lidar_net_iface", "auto"),
        "lidar_net_iface_options": _field_def("grinder_1_5_2", "lidar_net_iface").get("options") or [],
        "chassis_serial_port": _field_value("grinder_1_3_7", "chassis_serial_port", ""),
        "chassis_serial_port_options": _field_def("grinder_1_3_7", "chassis_serial_port").get("options") or [],
        "chassis_serial_baud": _field_value("grinder_1_3_7", "chassis_serial_baud", 19200),
        "baud_options": _field_def("grinder_1_3_7", "chassis_serial_baud").get("options") or [],
    })


@router.put("/type")
async def set_robot_type_route(data: dict, request: Request,
                               current_user: dict = Depends(get_current_user)):
    """切换机器型号（robot_type）

    与 MQTT configWrite 同一语义：非 idle 拒写（写型号会换掉业务模块集 / 参数表模板 /
    点云主题，跑着作业时切会让前后半段口径不一致）。切换后点云主题若变化则立刻重派生到
    ROS 侧两份消费端配置，并在 restart_required 里提示「跑着的建图 / 定位进程要重启主控才换源」。
    """
    op_log = OperationLogger(current_user, request, module="system", action_type="UPDATE")
    robot_type = str(data.get("robot_type", "")).strip()
    options = list_models()
    if robot_type not in options:
        msg = f"机器型号不合法: {robot_type or '(空)'}（可选: {', '.join(options)}）"
        await op_log("切换机器型号失败", result=1, error_message=msg)
        raise AppError(status_code=400, message=msg)

    if robot_type == ros_config.ROBOT_TYPE:
        return ok_result({"robot_type": robot_type, "changed": False,
                          "restart_required": False})

    if not SIMULATION_MODE and robot_state.robot_mode_str != "idle":
        msg = f"切换机器型号须在空闲状态（当前: {robot_state.robot_mode_str}），请先回到空闲"
        await op_log("切换机器型号失败", result=1, error_message=msg)
        raise AppError(status_code=400, message=msg)

    lidar_topic_before = ros_config.MODEL_LIDAR_TOPIC
    try:
        ros_config.apply_robot_type(robot_type)
    except Exception as e:
        msg = f"机器型号切换失败: {e}"
        await op_log("切换机器型号失败", result=1, error_message=msg)
        raise AppError(status_code=400, message=msg)

    restart_required = ros_config.MODEL_LIDAR_TOPIC != lidar_topic_before
    if restart_required:
        # 点云源换了：把两份消费端配置改成新主题（下一次建图 / 下一次重定位即用新源），
        # 正在跑的建图 / 定位进程不打断 → 端到端生效要重启主控（见 lidar_apply 头注释）
        try:
            from app.services.lidar_apply import derive_model_lidar_topic
            report = derive_model_lidar_topic(robot_type)
            log("system", "CONFIG", f"点云主题重派生（机型 {robot_type}）: "
                                    f"ok={report.get('ok')} files={len(report.get('written') or [])}"
                                    + (f" {report.get('detail')}" if report.get("detail") else ""))
        except Exception as e:
            log("system", "WARN", f"点云主题重派生异常（机型 {robot_type}）: {type(e).__name__}: {e}")

    # robot_type 与报文外层 robot_type 同源：改后从下一次 status / online 推送起生效
    set_robot_type(robot_type)
    await op_log(f"切换机器型号: {ros_config.ROBOT_TYPE}")
    return ok_result({
        "robot_type": ros_config.ROBOT_TYPE,
        "changed": True,
        "restart_required": restart_required,
        "heads": ros_config.MODEL_HEADS,
        "lidar_topic": ros_config.MODEL_LIDAR_TOPIC,
    })


@router.put("/lidar-type")
async def set_lidar_type_route(data: dict, request: Request,
                               current_user: dict = Depends(get_current_user)):
    """切换雷达类型（lidar_type）

    型号写入 config.yaml 的 lidar_type 行并刷新 sbRos.config 常量；驱动的 launch/config
    文件名在进程启动时冻结，**必须重启主控**才换驱动，故恒 restart_required=True。
    """
    op_log = OperationLogger(current_user, request, module="system", action_type="UPDATE")
    lidar_type = str(data.get("lidar_type", "")).strip()
    options = sorted(load_lidars())
    if lidar_type not in options:
        msg = f"雷达类型不合法: {lidar_type or '(空)'}（可选: {', '.join(options)}）"
        await op_log("切换雷达类型失败", result=1, error_message=msg)
        raise AppError(status_code=400, message=msg)

    if lidar_type == ros_config.ROBOT_LIDAR:
        return ok_result({"lidar_type": lidar_type, "changed": False,
                          "restart_required": False})

    try:
        ros_config.set_lidar_type(lidar_type)
    except Exception as e:
        msg = f"雷达类型切换失败: {e}"
        await op_log("切换雷达类型失败", result=1, error_message=msg)
        raise AppError(status_code=400, message=msg)

    await op_log(f"切换雷达类型: {lidar_type}（需重启主控生效）")
    return ok_result({"lidar_type": lidar_type, "changed": True, "restart_required": True})


@router.post("/restart")
async def restart_controller(request: Request,
                             current_user: dict = Depends(get_current_user)):
    """一键重启主控服务（机型 / 雷达类型改动后使其端到端生效）

    复用自检一键修复里那套脱离服务 cgroup 的延迟重启：systemd 默认 KillMode=control-group，
    在本进程里直接 systemctl restart 会连自己一起被杀，重启永远发不出去（见 selfcheck_repair）。
    接口先回包、4 秒后真正重启，App 侧会看到连接断开属正常。
    """
    op_log = OperationLogger(current_user, request, module="system", action_type="EXECUTE")
    from sbkit.web.selfcheck_repair import _schedule_service_restart
    ok, unit = _schedule_service_restart()
    if not ok:
        await op_log("重启主控失败", result=1, error_message=unit)
        raise AppError(status_code=500, message=f"重启主控失败: {unit}")
    await op_log(f"重启主控（{unit}）")
    return ok_result({"scheduled": True, "unit": unit})
