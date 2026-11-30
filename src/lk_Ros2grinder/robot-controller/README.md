# SbRos2grinder-2.0 主控后端

研磨机业务后端，通用实现来自 `../vendor/wheels/` 中的 `subei-sbkit 0.2.22` wheel。

## 结构

- `app/`：FastAPI 路由、服务、生命周期和业务数据库实体。
- `business/`：地图起点/终点等无法进入通用包的研磨机业务。
- `sbRosMqtt/`：研磨机 MQTT command handler；传输与云端框架使用
  `sbkit.commonIot` / `sbkit.cloud`。
- `sbRosPackage/`：ROS2 工作区；静态校验通过
  `python -m sbkit.ros.workspace sbRosPackage --strict-entrypoints`。
- `config/`：机型、雷达和现场运行配置。
- `deploy/`：Cython、安装、OTA、网络和卸载脚本。

## 本地运行

```powershell
python -m pip install -r requirements-dev.txt
python main.py
```

`requirements.txt` 是车机运行时清单，依赖 `subei-sbkit==0.2.22`；
`requirements-dev.txt` 通过 `-f ../vendor/wheels` 从本地 wheel 安装。

## 测试

```powershell
python -m pytest tests -q --override-ini testpaths=tests
```

测试覆盖主控 lifespan、数据库种子、ROS2 模拟生命周期、地图、MQTT、任务、
日志、平台签名、OTA 和 ROS2 停障/路径规划。
