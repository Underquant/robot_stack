#!/usr/bin/env python3
"""action 探针客户端 — 发送 goal 并实时打印 feedback / result (供 appMap/mini_ctl 及人工联调用)

用法:
  python3 action_probe.py 0x1301                      # 启动建图
  python3 action_probe.py 0x1302 is_save=1 [map_name=x]   # 保存地图 (map_name 缺省自动命名)
  python3 action_probe.py 0x1302 is_save=0            # 停止建图不保存
  python3 action_probe.py 0x1401 target="{\"x\":1.0,\"y\":2.0}"   # 导航到目标点
  python3 action_probe.py 0x1405 map_name=xxx         # 切换/启动定位
  python3 action_probe.py 0x1408 target="{\"x\":0,\"y\":0,\"theta\":0}"   # 补发初始位姿
  python3 action_probe.py 0x1503                      # 开始区域作业
  python3 action_probe.py 0x1504                      # 停止区域作业

路由: 0x13xx → /map_cmd_group, 0x1401/0x1404 → /nav_cmd_group, 0x1405/0x1406/0x1407/0x1408 → /loc_cmd_group,
     0x15xx → /region_cmd_group
输出格式: [step0]..[step3] 与原先一致; 新增 [fb] 打印服务端推送的每条 feedback
日志: 默认脚本同目录 (安装位置), 不含写死用户路径; 调用方可用 --log 传入业务日志文件夹,
      也可用环境变量 ACTION_PROBE_LOG 覆盖
      (远程 LANG=C 下 print 中文可能 UnicodeEncodeError, 已 try 兜底)
"""
import json
import os
import sys

# 默认日志 = 脚本所在目录(安装位置); 实际路径由调用方 --log / ACTION_PROBE_LOG 传入
LOG = os.path.expanduser(os.environ.get(
    "ACTION_PROBE_LOG",
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "action_probe.log")))

_SERVERS = {
    "/map_cmd_group": ("0x13",),
    "/nav_cmd_group": ("0x1401", "0x1404"),
    "/loc_cmd_group": ("0x1405", "0x1406", "0x1407", "0x1408"),
    "/region_cmd_group": ("0x15",),
}


def log(*args):
    text = " ".join(str(a) for a in args)
    try:
        print(text, flush=True)
    except Exception:
        pass
    try:
        with open(LOG, "a", encoding="utf-8", errors="replace") as f:
            f.write(text + "\n")
    except Exception:
        pass


def pick_server(cmd):
    for server, cmds in _SERVERS.items():
        if any(cmd.startswith(c) for c in cmds):
            return server
    return "/map_cmd_group"


def main():
    args = sys.argv[1:]
    # --log <路径> 覆盖日志文件 (优先级高于 ACTION_PROBE_LOG 环境变量)
    if "--log" in args:
        i = args.index("--log")
        if i + 1 < len(args):
            global LOG
            LOG = os.path.expanduser(args[i + 1])
        del args[i:i + 2]
    if not args:
        log("[usage] python3 action_probe.py <cmd_id> [key=value ...]")
        sys.exit(1)
    cmd = args[0]
    kv = {"cmd_id": cmd}
    for a in args[1:]:
        if "=" in a:
            k, _, v = a.partition("=")
            value = v.strip()
            # 服务端的 target/mode 等字段按 JSON 对象/数组读取。命令行里
            # target='{"x":1,"y":2}' 不能原样当字符串发送，否则 loc_server
            # 会报 "'str' object has no attribute 'get'" 并中止 goal。
            if value.startswith(("{", "[")):
                try:
                    value = json.loads(value)
                except json.JSONDecodeError:
                    pass
            kv[k.strip()] = value
    server_name = pick_server(cmd)
    log("[step0] start cmd=%s args=%s server=%s" % (cmd, args[1:], server_name))

    import rclpy
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from interface_package.action import CommonInterface

    rclpy.init()
    node = Node("action_probe")
    client = ActionClient(node, CommonInterface, server_name)
    log("[step1] 发送 goal: %s" % json.dumps(kv, ensure_ascii=False))

    if not client.wait_for_server(timeout_sec=10):
        log("[FAIL] action server 不可用: %s" % server_name)
        sys.exit(1)

    goal = CommonInterface.Goal()
    goal.req_msg = json.dumps(kv, ensure_ascii=False)

    def on_fb(feedback_msg):
        try:
            # rclpy 回调收到的是 FeedbackMessage 包装, 实际反馈字段在 .feedback.<字段>
            fb = json.loads(feedback_msg.feedback.feedback_msg)
            log("[fb] %s" % json.dumps(fb, ensure_ascii=False))
        except Exception as e:
            # 回调内任何异常都不能炸掉客户端
            log("[fb] <解析失败 %s>" % e)

    future = client.send_goal_async(goal, feedback_callback=on_fb)
    rclpy.spin_until_future_complete(node, future, timeout_sec=30)
    goal_handle = future.result()
    if goal_handle is None:
        log("[FAIL] goal 无响应(30s 超时): server 可能卡在旧 goal 上, 需重启 action server")
        sys.exit(1)
    if not goal_handle.accepted:
        log("[FAIL] goal 被拒绝")
        sys.exit(1)
    log("[step2] goal 已接受, 等待结果 ...")

    res = goal_handle.get_result_async()
    rclpy.spin_until_future_complete(node, res, timeout_sec=180)
    if res.result() is None:
        log("[FAIL] 结果超时 (180s)")
        sys.exit(1)
    log("[step3] 完成 status=%s" % res.result().status)
    try:
        msg = res.result().result.result_msg
    except Exception:
        msg = ""
    log("[result] %s" % msg)
    log("[OK] done")
    rclpy.shutdown()
    sys.exit(0)


if __name__ == "__main__":
    main()
