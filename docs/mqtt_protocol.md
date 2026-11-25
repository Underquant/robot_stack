# MQTT 协议 v1

所有 payload 为 JSON（UTF-8）。`{prefix}` 默认 `robots`，`{id}` = robot_id。

| 主题 | 方向 | QoS | retain | 说明 |
|---|---|---|---|---|
| `{prefix}/{id}/online` | 上行 | 1 | ✓ | `{"online":true,"ts":..}`，LWT 为 false |
| `{prefix}/{id}/status` | 上行 | 0 | | 1 Hz 状态聚合 |
| `{prefix}/{id}/pose` | 上行 | 0 | | 5 Hz，仅 TRACKING 时 |
| `{prefix}/{id}/event` | 上行 | 1 | | 状态变化事件 |
| `{prefix}/{id}/cmd` | 下行 | 1 | | 指令 |
| `{prefix}/{id}/cmd/ack` | 上行 | 1 | | 回执 |

## status
`localization`：`TRACKING`（/localization/ready=true）或 `NOT_READY`。
```json
{"robot_id":"robot001","localization":"TRACKING",
 "mission":{"id":"patrol_a","state":"RUNNING","index":1,"total":4,"msg":""},
 "battery":{"percent":86.0,"voltage":25.1},"safety":"OK","estop":false,"ts":1700000000.0}
```
## pose
`{"x":1.234,"y":-0.5,"yaw":1.5708,"ts":1700000000.1}`（map 系）

## cmd
```json
{"id":"uuid","ts":1700000000.0,"ttl":10,"type":"nav.goto","params":{"x":2,"y":1,"yaw":0}}
```
| type | params |
|---|---|
| mission.start | `{"mission_id":..,"waypoints":[{"x":..,"y":..,"yaw":..,"action":"wait:5"}],"loops":1}` 或 `{"file":"/path.yaml"}` |
| mission.pause / resume / cancel | `{}` |
| nav.goto | `{"x","y","yaw"}` |
| loc.relocalize | 暂不支持（返回 ok=false），重定位由 relocalization 自动完成 |
| teleop.velocity | `{"v","w"}`，需 ≥5 Hz 持续发送，0.5 s 超时自动停 |
| safety.estop / safety.release | `{}` |
| system.ping | `{}` |

规则：`ts+ttl` 过期拒绝；按 `id` 去重（QoS1 重复投递）；每条指令必有 ack。
## ack
`{"id":"uuid","ok":true,"code":0,"msg":"ok","ts":..}`
