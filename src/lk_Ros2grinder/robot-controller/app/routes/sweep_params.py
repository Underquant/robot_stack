"""
研磨机参数设置路由 — 结合 _fieldMeta 动态渲染机制（需求 6.1）

接口：
  GET  /api/v1/config/params                 全量: sections(元信息) + values + defaults
  GET  /api/v1/config/params/{group_key}     单组: group(元信息) + values
  PUT  /api/v1/config/params/{group_key}     {"values": {...}} 保存单组（类型/范围校验）
  POST /api/v1/config/params/reset           {"group_key": "..."} 恢复默认（缺省=全部）

支持 SIMULATION_MODE：参数仅持久化到参数页存档（t_sys_param 表），不涉及 ROS2 话题

「雷达参数」（grinder_1_5_*）、「算法参数」（grinder_1_6_*）与「停障设置」
（grinder_1_4_2 的两个字段）例外：保存/恢复默认后会随即下发到车机并重启对应节点
（保存即生效）——
  * 雷达参数 → app/services/lidar_apply.py 写 ws_livox 的 launch/config + 重启 Livox 驱动
  * 算法参数 → app/services/robot_param_apply.py 渲染 {ROS_WS}/params/<node>.yaml + 重启节点
  * 停障设置 → 同 robot_param_apply（写 params/path_follower.yaml + 重启 path_follower）
  * 通讯设置（grinder_1_3_7）与底盘运动参数（grinder_1_3_8）→ 同 robot_param_apply
    （合并写 params/grinder_remote.yaml + 重启底盘）
「建图和定位设置」的 ndt_confidence_threshold 不下发节点，由后端按次直读、保存即生效；
同组的建图投影高度（map_z_min / map_z_max）由 robot_param_apply 落 params/simple_mapper.yaml，
**不重启节点**，下次开始建图时由 simple_mapper 读取生效。
重启会中断点云/行走/规划数秒，故作业/导航/建图中一律拒绝执行（见 param_apply.RESTART_GROUPS；
只落盘的建图投影高度不受此限）。

**本模块只处理 HTTP 报文形态**（按分组整组保存）；「哪些分组要下发、下发前拦什么、怎么下发」
与 MQTT 的 `paramWrite`（按 key 下发）共享同一份编排 —— app/services/param_apply.py。
"""

import asyncio

from fastapi import APIRouter, Depends, Request

from app.services import grinder_params as gp
from app.services import param_apply
from app.utils import AppError, OperationLogger
from sbkit import get_current_user, ok_result, log
from sbkit.ros import robot_state
from sbkit.ros.config import SIMULATION_MODE

router = APIRouter(prefix="/api/v1/config/params")


async def _apply_groups(group_keys: list[str], values: dict[str, dict]) -> dict | None:
    """把需要下发的分组依次下发到车机，返回最后一个分组的报告（模拟模式返回 None）

    只有一组时"最后一个"即该组报告，与前端既有解析保持一致。
    """
    if SIMULATION_MODE or not group_keys:
        return None
    report = None
    for gk in group_keys:
        fn = param_apply.applier(gk)
        if fn is None:
            continue
        report = await asyncio.to_thread(fn, gk, values.get(gk) or {})
        if not report["ok"]:
            raise AppError(status_code=500,
                           message=f"参数已保存，但下发失败（{gk}）: {report['detail']}")
    return report


@router.get("")
async def get_all_params(current_user: dict = Depends(get_current_user)):
    """全量参数：sections(_fieldMeta) + values + defaults，前端一次拉取渲染三级树"""
    try:
        values = gp.load_params()
    except Exception as e:
        log("params", "LOAD_FAIL", f"{e}")
        raise AppError(status_code=500, message=f"读取参数失败: {e}")
    return ok_result({
        "simulation": SIMULATION_MODE,
        "sections": gp.build_field_meta(),
        "values": values,
        "defaults": gp.get_default_values(),
    })


@router.get("/{group_key}")
async def get_group_params(group_key: str, current_user: dict = Depends(get_current_user)):
    group = gp.get_group_def(group_key)
    if group is None:
        raise AppError(status_code=404, message=f"未知参数分组: {group_key}")
    try:
        values = gp.get_group_values(group_key)
    except Exception as e:
        log("params", "LOAD_FAIL", f"{group_key}: {e}")
        raise AppError(status_code=500, message=f"读取参数失败: {e}")
    return ok_result({
        "simulation": SIMULATION_MODE,
        "group": {
            "groupLabel": group["label"],
            "groupColumns": group["columns"],
            "fields": [gp._field_to_meta(f) for f in group["fields"]],
        },
        "values": values,
        "defaults": {f["key"]: f["default"] for f in group["fields"]},
    })


@router.put("/{group_key}")
async def save_group_params(group_key: str, data: dict, request: Request,
                            current_user: dict = Depends(get_current_user)):
    op_log = OperationLogger(current_user, request, module="params", action_type="UPDATE")
    values = data.get("values")
    if not isinstance(values, dict):
        msg = "请求体必须包含 values 对象"
        await op_log(f"保存参数失败: {group_key}", result=1, error_message=msg)
        raise AppError(status_code=400, message=msg)

    needs_apply = param_apply.applier(group_key) is not None
    if needs_apply:
        try:
            param_apply.guard_apply([group_key])
        except AppError as e:
            await op_log(f"保存参数失败: {group_key}", result=1, error_message=e.detail)
            raise
        fmt_err = param_apply.validate_apply(group_key, values)
        if fmt_err is not None:
            await op_log(f"保存参数失败: {group_key}", result=1, error_message=fmt_err)
            raise AppError(status_code=400, message=fmt_err)

    saved, err = gp.save_group(group_key, values)
    if err is not None:
        await op_log(f"保存参数失败: {group_key}", result=1, error_message=err)
        raise AppError(status_code=400, message=err)

    apply_report = await _apply_groups([group_key] if needs_apply else [], {group_key: saved})
    # 参数已落盘/下发：版本 +1 并触发立即广播，其它在线 App 收到后自动重拉参数
    robot_state.bump_params_rev()
    await op_log(f"保存参数: {group_key} ({len(saved)} 项, sim={SIMULATION_MODE})")
    return ok_result({"group_key": group_key, "values": saved,
                      "simulation": SIMULATION_MODE, "apply": apply_report})


@router.post("/reset")
async def reset_params(request: Request, data: dict | None = None,
                       current_user: dict = Depends(get_current_user)):
    op_log = OperationLogger(current_user, request, module="params", action_type="DELETE")
    group_key = None
    if isinstance(data, dict):
        group_key = data.get("group_key")

    # 缺省（group_key=None）会连带把需下发的分区全部恢复默认，同样需要下发
    targets = (list(param_apply.APPLY_GROUPS) if group_key is None
               else [group_key] if param_apply.applier(group_key) else [])
    if targets:
        try:
            param_apply.guard_apply(targets)
        except AppError as e:
            await op_log(f"恢复默认失败: {group_key}", result=1, error_message=e.detail)
            raise

    try:
        values = gp.reset_group(group_key)
    except KeyError:
        msg = f"未知参数分组: {group_key}"
        await op_log(f"恢复默认失败: {group_key}", result=1, error_message=msg)
        raise AppError(status_code=404, message=msg)

    apply_report = await _apply_groups(targets, values)
    # 参数已恢复默认并下发：版本 +1 并触发立即广播，其它在线 App 收到后自动重拉参数
    robot_state.bump_params_rev()
    await op_log(f"恢复默认: {'全部' if group_key is None else group_key} (sim={SIMULATION_MODE})")
    return ok_result({"group_key": group_key, "values": values,
                      "simulation": SIMULATION_MODE, "apply": apply_report})
