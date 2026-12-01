# 开机自启动

开机只需要起 `bridge`（App 接口服务），建图/导航/底盘等由 App 通过
`POST /api/v1/system/start` 拉起。

```bash
# 1. 把 deploy/robot-stack-bridge.service 里的 %USER% 换成实际用户名
sed "s/%USER%/$USER/g" deploy/robot-stack-bridge.service | sudo tee /etc/systemd/system/robot-stack-bridge.service
sudo systemctl daemon-reload
sudo systemctl enable --now robot-stack-bridge
journalctl -u robot-stack-bridge -f
```

**未在真机上验证过**：`ExecStart` 里 `robot.sh start bridge` 之后用 `tail -f` 保持前台，
是因为 `robot.sh` 把进程 `setsid` 到后台后自己就退出，`Type=simple` 需要一个常驻前台进程；
若你的部署习惯不同（例如改 `Type=forking`），按需调整。
`ExecStop` 会停掉 `robot.sh` 管理的**全部**模块，包含底盘——停服务即停车。
