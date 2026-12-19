"""console_script 入口：`ros2 run rs_app_bridge app_bridge`。
用 uvicorn 内嵌运行 FastAPI app；host/port/log-level 支持命令行覆盖，
默认绑定 192.168.90.1:8000，和 App/云端联调时按需改成实际部署地址/端口。
"""
import argparse

import uvicorn


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--host', default='192.168.90.1')
    parser.add_argument('--port', type=int, default=8000)
    parser.add_argument('--log-level', default='info')
    # 允许 ros2 run 额外传 --ros-args ... 而不报错（rclpy 内部自己会再解析一次）
    args, _unknown = parser.parse_known_args()
    uvicorn.run('rs_app_bridge.app:app', host=args.host, port=args.port,
               log_level=args.log_level)


if __name__ == '__main__':
    main()
