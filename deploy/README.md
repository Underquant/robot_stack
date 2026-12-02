# 开机自启动

开机由 `robot.sh system` 统一启动常驻基础 ROS 模块、区域作业服务和 App Bridge。
建图或导航算法按 App 的显式操作启动，登录只做认证，不承担系统启动工作。

```bash
# 1. 把 deploy/robot-stack-bridge.service 里的 %USER% 换成实际用户名
sed "s/%USER%/$USER/g" deploy/robot-stack-bridge.service | sudo tee /etc/systemd/system/robot-stack-bridge.service
sudo systemctl daemon-reload
sudo systemctl enable --now robot-stack-bridge
journalctl -u robot-stack-bridge -f
```

**未在真机上验证过**：`ExecStart` 里 `robot.sh system` 之后用 `tail -f` 保持前台，
是因为 `robot.sh` 把进程 `setsid` 到后台后自己就退出，`Type=simple` 需要一个常驻前台进程；
若你的部署习惯不同（例如改 `Type=forking`），按需调整。
`ExecStop` 和 App 的全系统停止操作都会停掉 `robot.sh` 管理的**全部**模块，包含 App Bridge 与底盘——停服务即停车。
