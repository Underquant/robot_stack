"""FastAPI 应用入口：生命周期里启动/停止 ROS 桥接节点，挂载各业务模块的路由。

装配：登录（auth）、地图库（maps）、进程管理（system，包装 robot.sh）、
以及驱动 ROS 的各路由。tasks/statistics/log/camera/wifi 等纯业务模块仍不在本包。
"""
from contextlib import asynccontextmanager

from fastapi import FastAPI

from .auth_store import store
from .ros_bridge import ros_bridge
from .routes import (auth, calib, chassis, maps, mapping, localization, navigation, region,
                     status, system, ws)


@asynccontextmanager
async def lifespan(_app: FastAPI):
    store()  # 初始化账户库，首次启动自动创建 admin/admin
    ros_bridge.start()
    try:
        yield
    finally:
        ros_bridge.stop()


def create_app() -> FastAPI:
    app = FastAPI(title='robot_stack App Bridge', version='0.1.0', lifespan=lifespan)
    for module in (auth, maps, system, mapping, localization, navigation, region, status, ws,
                   chassis, calib):
        app.include_router(module.router)
    return app


app = create_app()
