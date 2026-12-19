"""FastAPI 应用入口：生命周期里启动/停止 ROS 桥接节点，挂载各业务模块的路由。

装配：登录（auth）、地图库（maps）、进程管理（system，包装 robot.sh）、
机器人基本信息（robot，读 config/config.yaml）以及驱动 ROS 的各路由。
tasks/statistics/log/camera/wifi 等纯业务模块仍不在本包。
"""
import asyncio
import logging
from contextlib import asynccontextmanager

from fastapi import FastAPI, Request
from fastapi.exceptions import RequestValidationError
from fastapi.responses import JSONResponse
from starlette.exceptions import HTTPException as StarletteHTTPException

from .response import err_result, ok_result
from .api_log import install_api_logging

from .auth_store import store
from .ros_bridge import ros_bridge
from .routes import (auth, calib, chassis, maps, mapping, localization, navigation, region,
                     robot, status, system, working, ws)


def _build_lio_recovery():
    """组装 LIO 看门狗依赖：所有动作都指向真实的 bridge/job_control/system/region。"""
    from . import job_control, lio_recovery
    from .routes import mapping, system
    from .ros_bridge import ros_bridge as rb

    async def log(msg):
        logging.getLogger('rs_app_bridge.lio_recovery').warning(msg)

    def job_state():
        entry = rb.node.get_latest('job_state', max_age=None)
        return entry[0].data if entry else ''

    async def wait_localized(timeout):
        from .routes.localization import _wait_until_localized
        ok, info = await _wait_until_localized(rb.node, timeout_s=timeout)
        return ok, info

    async def resume_job():
        # start_job 内部会启磨盘 + 预热 + 触发 coverage/start；PAUSED 态下 cmd_start
        # 直接 resume，从断点继续。返回是否成功发起。
        ok, _msg, _data = await job_control.start_job(rb.node)
        return ok

    async def restart_lio():
        """看门狗重启 lio 也走统一命令锁，避免和建图/导航切换并发抢 robot.sh。"""
        async with system._lock:
            code, out = await asyncio.to_thread(system._run, ['restart', 'lio'], 240)
        return code == 0, out

    return lio_recovery.LioRecovery({
        'node': rb.node,
        'is_mapping': lambda: mapping.is_mapping(),
        'is_transitioning': lambda: mapping.is_transitioning(),
        'command_locked': lambda: system._lock.locked(),
        'job_state': job_state,
        'stop_grinder': lambda: job_control.stop_job(rb.node),
        'pause_coverage': lambda: asyncio.to_thread(rb.node.call_trigger, 'coverage/pause'),
        'restart_lio': restart_lio,
        'wait_localized': wait_localized,
        'resume_job': resume_job,
        'sleep': asyncio.sleep,
        'now': asyncio.get_running_loop().time,
        'log': log,
    })


@asynccontextmanager
async def lifespan(_app: FastAPI):
    from .routes import mapping
    mapping.reset_session_state()   # 新进程/新测试应用从干净内存态开始；session 文件仍会恢复 MAPPING
    store()  # 初始化账户库，首次启动自动创建 admin/admin123
    ros_bridge.start()
    recovery = None
    recovery_task = None
    try:
        # 2026-12-18：FAST-LIO 崩溃自动恢复看门狗（作业运行中 /odom 停流才触发）。
        # 任何异常都被 LioRecovery 内部吞掉记录，不会拖垮 FastAPI lifespan。
        try:
            recovery = _build_lio_recovery()
            recovery_task = asyncio.create_task(recovery.run())
        except Exception as error:  # noqa: BLE001 - 看门狗装配失败不影响主服务
            logging.getLogger('rs_app_bridge.lio_recovery').error(f'watchdog start failed: {error!r}')
        yield
    finally:
        if recovery_task is not None:
            recovery_task.cancel()
            try:
                await recovery_task
            except asyncio.CancelledError:
                pass
        ros_bridge.stop()


def create_app() -> FastAPI:
    app = FastAPI(title='robot_stack App Bridge', version='0.1.0', lifespan=lifespan)
    for module in (auth, maps, system, mapping, localization, navigation, region, status, ws,
                   chassis, calib, robot, working):
        app.include_router(module.router)

    # 错误统一成 {"status":"error","message":...}（乙方 GlobalExceptionHandler 同口径），
    # 否则 FastAPI 默认返回 {"detail":...}，App 解析不到 message。
    @app.exception_handler(StarletteHTTPException)
    async def _http_exc(_req: Request, exc: StarletteHTTPException):
        return JSONResponse(status_code=exc.status_code, content=err_result(str(exc.detail)))

    @app.exception_handler(RequestValidationError)
    async def _val_exc(_req: Request, exc: RequestValidationError):
        return JSONResponse(status_code=422, content=err_result(f'参数错误: {exc.errors()}'))

    @app.exception_handler(Exception)
    async def _any_exc(_req: Request, exc: Exception):
        return JSONResponse(status_code=500, content=err_result(f'服务器内部错误: {exc}'))

    # 乙方的健康检查（App/运维可能探测）
    for prefix in ('', '/api/v1'):
        app.add_api_route(prefix + '/health/live', lambda: ok_result({'live': True}), methods=['GET'])
        app.add_api_route(prefix + '/health/ready', lambda: ok_result({'ready': True}), methods=['GET'])

    # 请求参数 + 返回值写进 bridge.log（地图文件响应只记大小，避免刷屏）
    install_api_logging(app)
    return app


app = create_app()
