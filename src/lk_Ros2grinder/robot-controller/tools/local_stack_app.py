"""Run the Android mapping, localization and navigation routes against Gazebo."""

import argparse
import asyncio
from contextlib import ExitStack, asynccontextmanager, suppress
import fcntl
import os
from pathlib import Path
import secrets
import shutil
import sys
from tempfile import TemporaryDirectory

PROJECT = Path(__file__).resolve().parents[1]
WORKSPACE = PROJECT.parents[2]
SBKIT = PROJECT.parent / "vendor" / "wheels" / "subei_sbkit-0.2.22"
sys.path[:0] = [str(PROJECT), str(SBKIT)]


def create_app(scratch, nav_yaw=None, pose_hint=False):
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    os.environ.setdefault("ROS_DOMAIN_ID", "79")
    for key, path in (("DATA", scratch / "data"), ("MAP", scratch / "maps"), ("LOG", scratch / "log")):
        path.mkdir(parents=True, exist_ok=True)
        os.environ[f"ROBOT_{key}_DIR"] = str(path)
    os.environ["ROS_LOG_DIR"] = str(scratch / "log")
    import yaml
    config = scratch / "config.yaml"
    config.write_text(yaml.safe_dump({"dir_data": str(scratch / "data"), "simulation_mode": False}))
    os.environ["SBKIT_CONFIG_FILE"] = str(config)
    factory = scratch / "maps" / "factory"
    factory.mkdir(exist_ok=True)
    source = WORKSPACE / "maps" / "factory"
    for suffix in (".pcd", ".pgm"):
        shutil.copyfile(source / f"factory{suffix}", factory / f"map{suffix}")
    (factory / "map.yaml").write_text((source / "factory.yaml").read_text().replace("factory.pgm", "map.pgm"))

    from sbkit.common import set_project_root
    set_project_root(str(PROJECT))

    from app import app
    from app.routes import api  # noqa: F401
    from app.routes.ws_broadcast import broadcast_status
    from app.services import robot_stack
    from sbkit.ros import robot_state

    @asynccontextmanager
    async def local_lifespan(_):
        robot_state.set_mode(robot_stack.RobotMode.IDLE)
        robot_stack.stack = robot_stack.RobotStack(
            sim=True, test_nav_yaw=nav_yaw, test_pose_hint=pose_hint,
        )
        status = asyncio.create_task(broadcast_status())
        try:
            yield
        finally:
            status.cancel()
            with suppress(asyncio.CancelledError):
                await status
            await asyncio.to_thread(robot_stack.stack.close)
            robot_stack.stack = None

    app.router.lifespan_context = local_lifespan
    return app


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--state-dir", type=Path, help="保存联调用户库、地图和日志的目录")
    parser.add_argument("--test-nav-yaw", type=float, help="目标航向，仅 Gazebo 测试，单位弧度")
    parser.add_argument("--test-pose-hint", action="store_true", help="用弱位姿提示测试 /initialpose")
    args = parser.parse_args()
    import uvicorn
    with ExitStack() as stack:
        directory = args.state_dir
        if directory is None:
            directory = Path(stack.enter_context(TemporaryDirectory(prefix="robot-stack-app-")))
        directory = directory.expanduser().resolve()
        directory.mkdir(mode=0o700, parents=True, exist_ok=True)

        if not os.environ.get("ROBOT_AUTH_SECRET"):
            key_path = directory / "auth.key"
            with os.fdopen(os.open(key_path, os.O_RDWR | os.O_CREAT, 0o600), "r+") as key_file:
                fcntl.flock(key_file, fcntl.LOCK_EX)
                key = key_file.read().strip()
                if not key:
                    key = secrets.token_urlsafe(32)
                    key_file.seek(0)
                    key_file.write(key)
                    key_file.truncate()
                os.environ["ROBOT_AUTH_SECRET"] = key

        uvicorn.run(
            create_app(directory, args.test_nav_yaw, args.test_pose_hint),
            host="192.168.1.219", port=args.port,
        )


if __name__ == "__main__":
    main()
