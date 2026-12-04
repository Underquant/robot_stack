# App ↔ 车机接口问题排查记录

## 问题 1：定位已在跟踪，但"自动定位"失败、"定位到此处"提示"后端未完成定位"

**现象**：App 右上角显示"待定位"，但点进去能看到小车实时位姿（说明 relocalization 已经在 TRACKING），
点"自动定位"失败，点"定位到此处"（手动标注原点，对应 `POST /api/v1/slam/origin`）提示错误。

**根因**：`localization.py` 的 `set_origin()` 用 `node.count_subscribers('initialpose') == 0`
判断"定位节点是否已启动"，这是读本地 DDS 发现表的一次性快照。`relocalization` 节点对
`/initialpose` 的订阅和 app_bridge 侧 `initialpose_pub` 发布者之间的图发现存在滞后
（尤其是刚重启过 bridge 或 loc 之后的第一次请求），短暂读到 0 完全正常，但代码把它当成
"节点没启动"直接拒绝——这和 App 已经在显示实时位姿（证明 relocalization 本来就在跑）
互相矛盾，就是用户感觉到的"接口没对上"。

另外 `/api/v1/slam/origin/auto`（自动定位）调用的 ROS 服务 `relocalization/correct`
本身语义只是"提前触发下一周期的一次局部配准"（适用于 DEAD_RECKONING 推退或 init_only
模式下的手动校正），不是从零开始的全局重定位；若调用时该服务还没就绪（同样可能受图发现
滞后影响），会报 "service ... not available / timed out"。

**修复**（`src/rs_app_bridge/rs_app_bridge/routes/localization.py`）：
`set_origin()` 把一次性读 0 就报错，改为最多 2 秒的短轮询（10 次 × 0.2s），确认图发现
真的完成之后才下结论；轮询仍失败才返回错误，错误文案改为准确描述"尚未启动或还未完成订阅"。
**没有**额外要求 `localization_readiness()` 已经 ready 才能调用这个接口——"定位到此处"
本身就是定位丢失/未 TRACKING 时的手动恢复手段，反过来要求它已经 ready 会把恢复手段废掉，
这一点在代码注释里专门写明，避免以后又被改回去。

`auto_relocate()` 本次未改动：它的失败信息已经通过 `call_trigger` 原样带出 ROS 服务层的
真实原因，且函数自带的 note 已经说明了该服务的语义边界，判断为按设计工作，不属于本次缺陷。

## 问题 2：第一次"启动建图"提示"无法连接车机"，重试就能成功

**现象**：`无法连接车机` 是 App 侧 HTTP 层的连接失败文案（`safeApiCall` 捕获到
`Exception`/网络层异常时用 `e.message` 兜底的分支，不是后端业务错误里的 `message` 字段），
说明第一次请求时连 app_bridge 的端口都没连上，而非业务逻辑拒绝。

**根因**：`scripts/robot.sh` 的 `start_mod()` 对 `bridge` 模块的"存活判定"只检查进程组
是否还活着（`is_running`），再加一个固定的 `sleep 1` + `sleep 2`。但 app_bridge 真正能接
请求，依赖 uvicorn 把端口绑定完成 **并且** FastAPI 的 `lifespan`（里面会创建 rclpy 节点、
起 `MultiThreadedExecutor` 线程、做 ROS 图发现）跑完——这整个过程耗时不是固定的，脚本原有
注释里其实已经点破这个坑："bridge 的失败方式很隐蔽：进程能起来，1~2s 后日志里才报
EADDRINUSE 退出，而 start_mod 的 1s 存活检查已经打印过'已启动'"。固定 sleep 只是凭经验
垫了个时间差，一旦这台机器这次启动慢了（比如 lifespan 里 rclpy.init 排队、磁盘/CPU 负载
高），App 的第一次请求就会打在"进程活着但端口还没真正可用"的窗口上，表现为连接失败；
重试时这个窗口已经过去，自然就好了。

**修复**（`scripts/robot.sh`，`start_mod()` 函数里 `bridge` 模块的等待逻辑）：
把固定 `sleep 2` 换成对 `http://127.0.0.1:$APP_BRIDGE_PORT/health/live` 的轮询
（最多 20 次 × 0.3s ≈ 6s，期间如进程退出会提前跳出），用这个无鉴权的健康检查接口
（`app.py` 里 `/health/live` 和 `/api/v1/health/live` 都注册了，且不走统一鉴权/业务逻辑）
确认端口真的在正常响应之后，才让 `start_mod` 判定"已启动"。这样无论是整机 `start`/`system`
启动流程，还是 App 直接调 `POST /api/v1/slam/start` 之前的任意一次 `robot.sh start bridge`，
都会等到 bridge 真正可用才返回，从根上消除"进程起了但还连不上"的窗口，不再需要靠用户重试来
掩盖这个时间差。

## 风险与后续建议（未改动，供参考）

- `relocalization/correct` 的服务可用性同样受 DDS 图发现影响，如果以后还看到"自动定位"偶发
  报 "service relocalization/correct not available"，可以考虑给 `call_trigger` 也加一次
  短重试，和本次 `set_origin` 的处理方式保持一致；这次没有一并改，是因为没有看到用户报告这个
  具体症状，范围上先只动确认复现的两个问题。
- `start_mod` 里固定 `sleep 1`（所有模块通用的首次存活检查）仍然是固定值，没有做成轮询；
  本次只改了 `bridge` 这一个明确有"端口未就绪但进程存活"窗口的模块，其余模块的存活检查
  语义和之前一致，未做改动。
