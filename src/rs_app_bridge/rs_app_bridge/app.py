"""FastAPI 应用入口：生命周期里启动/停止 ROS 桥接节点，挂载各业务模块的路由。

这里只装配"驱动ROS"的那部分接口清单；业务系统（auth/tasks/config/statistics/
log/system/camera 等与 ROS 无关的模块）按接口清单备注本就标"无关ROS"，不在本包
职责内，交给云端平台或后续业务层，这里不重复实现、也不假装占位符能用。
"""
from contextlib import asynccontextmanager

from fastapi import FastAPI

from .auth_store import store
from .ros_bridge import ros_bridge
from .routes import auth, calib, chassis, mapping, localization, navigation, region, status, ws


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
    for module in (auth, mapping, localization, navigation, region, status, ws, chassis, calib):
        app.include_router(module.router)
    return app


app = create_app()
