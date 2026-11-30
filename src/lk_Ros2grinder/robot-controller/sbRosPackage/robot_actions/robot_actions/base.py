"""Action Server 公共基类 — 消除四个 server 的重复骨架
(feedback / goal / cancel / Result 构造 / 停止确认 / main)

子类只需:
  - 设置 node_name / server_name
  - 实现 _execute(goal_handle)
  - 模块 main() 里调 ActionNodeBase.run_server(MyServer, args=args)
"""
import json
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

from interface_package.action import CommonInterface

from . import state
# 指令日志: 操作日志走 log_event(后端 sys_log), 失败/异常走 log_error(后端 sys_log_err)
from sb_ros_log.log import log_error, log_event, log_warn

# 节点名 → 操作日志动作标签 (只影响展示文案, 后端按节点名归类 module)
_LOG_ACTION = {
    "mapping_server": "建图指令",
    "loc_server": "定位指令",
    "nav_server": "导航指令",
    "region_server": "区域作业指令",
}

# "停止指令未送达执行端"的统一文案 (nav_server 0x1404 与 region_server 作业收尾共用):
# 执行端明确仍上报 running=true 时回给上层, 由 App 提示用户再点一次停止/断使能。
_STOP_NOT_EFFECTIVE_MSG = ("停止未生效：执行端仍在作业中（停止指令未送达）。"
                           "请再点一次停止；仍无响应请断使能或按急停")


def conf_to_percent(v: float) -> int:
    """NDT 原始分 → 置信度百分比 (对齐 master_panel._conf_cb 公式)

    导航(nav_server)与区域作业(region_server)共用同一门槛判定, 故只保留这一份。
    """
    if v <= 1.0:
        c = v * 30
    elif v <= 1.8:
        c = 30 + (v - 1.0) / 0.8 * 40
    elif v <= 2.5:
        c = 70 + (v - 1.8) / 0.7 * 25
    elif v <= 3.5:
        c = 95 + (v - 2.5) / 1.0 * 5
    else:
        c = 100
    return max(0, min(100, int(c)))


class ActionNodeBase(Node):
    """Action Server 公共基类"""

    node_name = "action_server"
    # 子类必须覆盖: 漏设会让 ActionServer 静默建在一个谁都不认识的名字上
    server_name = None

    def __init__(self):
        super().__init__(self.node_name)
        if not self.server_name:
            raise ValueError(f"{type(self).__name__} 未设置 server_name")
        # 执行端作业态 (path_follower 的 /path_follower/state): (running, state, 收到时刻)。
        # 子类订阅后由 _exec_state_cb 写入, _send_stop_confirmed 用它确认停止是否生效
        self._exec_state = None
        self._srv = ActionServer(
            self, CommonInterface, self.server_name,
            execute_callback=self._execute_logged,
            goal_callback=self._goal_cb,
            cancel_callback=self._cancel_logged)
        self.get_logger().info(f"{self.node_name} Action Server 就绪: {self.server_name}")

    # ---- 协议工具 ----
    def _fb(self, goal_handle, status, step, detail=""):
        """发布 feedback (JSON 字符串)"""
        goal_handle.publish_feedback(CommonInterface.Feedback(
            feedback_msg=json.dumps({"status": status, "step": step, "detail": detail},
                                    ensure_ascii=False)))

    def _parse_goal(self, goal_handle) -> dict:
        """解析 Goal.req_msg JSON → dict"""
        return json.loads(goal_handle.request.req_msg or "{}")

    def _ok(self, message: str, extra: dict = None) -> CommonInterface.Result:
        payload = {"status": "success", "message": message}
        if extra:
            payload.update(extra)
        return CommonInterface.Result(result_msg=json.dumps(payload, ensure_ascii=False))

    def _err(self, message: str, extra: dict = None) -> CommonInterface.Result:
        payload = {"status": "error", "message": message}
        if extra:
            payload.update(extra)
        return CommonInterface.Result(result_msg=json.dumps(payload, ensure_ascii=False))

    # ---- 导航/作业共用的运行时状态 (置信度 + 执行端避障状态 + 停止指令) ----
    # 依赖子类在 __init__ 中准备: self._lock / self._conf / self._obstacle /
    # self._pub_cmd / self._pub_mode。此前 nav_server 与 region_server 各存一份
    # 逐字相同的实现, 任一侧漏改就会出现"导航与作业行为不一致"。

    def _conf_cb(self, msg):
        """缓存 NDT 原始置信度分 (经 conf_to_percent 折算为百分比)"""
        with self._lock:
            self._conf = msg.data

    def _obstacle_cb(self, msg):
        """执行端 /obstacle_status (JSON) → (detected, distance) 缓存

        解析失败/字段缺失保持上次值: 执行端只在"状态翻转或 1s 心跳"才发,
        偶发坏包不应把 feedback 打回"无障碍"。
        """
        try:
            data = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        with self._lock:
            self._obstacle = (bool(data.get("obstacle_detected", False)),
                              float(data.get("obstacle_distance", 0.0)))

    def _obstacle_status(self):
        with self._lock:
            return self._obstacle

    def _send_stop(self):
        """停止执行端: /master_panel/cmd=stop + /mode=manual"""
        self._pub_cmd.publish(String(data="stop"))
        self._pub_mode.publish(String(data="manual"))

    def _exec_state_cb(self, msg):
        """执行端 /path_follower/state (JSON) → 执行状态缓存

        解析失败保持上次值 (同 _obstacle_cb): 执行端 1s 心跳,
        偶发坏包不该被当成"已停"。
        fault 为执行端自停原因代码(如 loc_fault), 手动停止时为空。
        healing 为执行端"行末自愈中"(车停但作业不收尾, 见 path_follower ROW_END_HEAL)。
        long_straight_safe 为执行端确认的"长直线中段可低置信继续"窗口。
        """
        try:
            data = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        with self._lock:
            self._exec_state = (bool(data.get("running", False)),
                                str(data.get("state", "")), time.monotonic(),
                                str(data.get("fault") or ""),
                                bool(data.get("healing", False)),
                                bool(data.get("long_straight_safe", False)))

    def _exec_healing(self):
        """执行端是否正在行末自愈(心跳新鲜才认)"""
        with self._lock:
            st = self._exec_state
        if st is None or time.monotonic() - st[2] > 3.0:
            return False
        return st[4]

    def _exec_fault(self):
        """执行端自停原因: 仅"已停 + 心跳新鲜 + 带 fault"时返回, 否则空串

        用于作业监控循环把执行端的自我保护停车(定位跳变/降级/行末一致性)
        接成"暂停(可续)"并给 App 一个可弹框的原因, 而不是让作业静默卡住。
        上一轮残留的 fault 由调用方"先见 running=true 再认"过滤, 见 _watch_job。
        """
        with self._lock:
            st = self._exec_state
        if st is None or time.monotonic() - st[2] > 3.0:
            return ""
        if st[0]:          # 仍在作业态: fault 是上一轮的残留, 不认
            return ""
        return st[3]

    def _exec_long_straight_safe(self):
        """执行端是否处于长直线中段低置信许可窗口(心跳新鲜才认)"""
        with self._lock:
            st = self._exec_state
        if st is None or time.monotonic() - st[2] > 3.0:
            return False
        return bool(st[5]) if len(st) > 5 else False

    def _exec_running(self):
        """执行端是否仍在作业态: True/False, 无法判定返回 None

        None 的两种情况 —— 从没收到过上报(旧版执行端/执行端没起来), 或
        3s 无心跳(上报链路本身断了): 两者都不能当作"已停", 否则丢包会被
        误判成停止成功, 正是 2026-09-12 那类事故的温床。
        """
        with self._lock:
            st = self._exec_state
        if st is None or time.monotonic() - st[2] > 3.0:
            return None
        return st[0]

    def _send_stop_confirmed(self, retries: int = 3, wait: float = 0.6) -> bool:
        """发停止并确认执行端收到 —— 返回 True=已确认停在非作业态

        /master_panel/cmd 是单向话题, 丢包时调用方完全无感: 2026-09-12 现场连点
        8 次"结束作业"(0x1509), path_follower 一条都没收到, 仍在按残留速度跑,
        而 App 显示已停止。这里拿 /path_follower/state 当回执: 未确认就重发
        (默认 3 次 × 0.6s), 仍未确认由调用方如实上报, 不是静默返回成功。

        执行端没有该话题(旧版)时恒返回 False —— 调用方按"无法确认"处理并
        照常停车, 不因此阻断停止动作。
        """
        for _ in range(max(1, retries)):
            self._send_stop()
            deadline = time.monotonic() + wait
            while time.monotonic() < deadline:
                if self._exec_running() is False:
                    return True
                time.sleep(0.05)
        return False

    def _cmd_result(self, progress, msg, success=True) -> CommonInterface.Result:
        """指令 Result {"status","progress","msg"} — nav_server/region_server 共用

        status 供 _execute_logged 判成败: 原先只发 progress/msg, 该函数读不到 status
        ⟹ 每条指令(含成功)都被记成 result=1 + 错误日志。progress/msg 是 protocol 21 的
        既有字段(消费方 action_nav/action_region 按它们取值), 加 status 不影响。
        终止于 abort()/canceled() 的分支一律传 success=False。
        """
        return CommonInterface.Result(result_msg=json.dumps(
            {"status": "success" if success else "error",
             "progress": progress, "msg": msg}, ensure_ascii=False))

    def _stop_confirmed_result(self, done_msg: str) -> CommonInterface.Result:
        """停止执行端并确认送达 → 回给上层的 Result

        /master_panel/cmd 是单向话题, 丢包时"停止"会静默失败 —— 2026-09-12 现场连点
        8 次结束作业(0x1509)一条都没到 path_follower, 机器人仍按残留速度在跑, 而 App
        显示已停止。这里区分两种未确认(原来 nav_server 的 0x1404 与 region_server 的
        作业收尾各写一遍, 文案与判据必须同口径):
          * 已确认        → 成功 Result(done_msg 即成功文案);
          * running=True  → 执行端明确仍在上报作业中: 回 error, 上层(→App)必须提示
                            "停止未生效", 而不是假装停好了;
          * running=None  → 拿不到回执(旧版执行端 / 上报链路断): 回成功但文案注明
                            未确认, 不阻断停止动作本身。
        """
        if self._send_stop_confirmed():
            return self._cmd_result(0, done_msg)
        if self._exec_running() is True:
            log_error(self, f"{done_msg}未生效: 停止指令未送达执行端, "
                            f"/path_follower/state 仍上报 running=true")
            return self._cmd_result(0, _STOP_NOT_EFFECTIVE_MSG, success=False)
        log_warn(self, f"{done_msg}: 执行端无回执(/path_follower/state 未上报), 无法确认是否已停")
        return self._cmd_result(0, f"{done_msg}（执行端无回执，未确认）")

    def _cancel_cleanup(self, label: str):
        """取消指令的公共骨架: _cancel_hook → 置回 idle → 停执行端并确认送达

        nav_server / region_server 的 _cancel_cb 只差 label 文案与 region 的关磨盘
        (见 _cancel_hook)。停止指令是单向话题, 丢包时调用方完全无感 —— 用确认版重发
        (见 _send_stop_confirmed); 取消接口给不出同步回执, 未确认只记日志。
        """
        self.get_logger().info(f"收到{label}取消请求")
        self._cancel_hook()
        state.set_mode(self, state.MODE_IDLE)
        if not self._send_stop_confirmed():
            log_warn(self, f"{label}取消: 停止指令未获执行端确认"
                           "(/path_follower/state 仍 running=true 或无回执)")

    def _cancel_hook(self):
        """取消时的节点特有收尾(默认无; region_server 用它先关磨盘)"""

    # ---- 默认回调 (子类可按需覆盖) ----
    def _goal_cb(self, goal_request):
        return GoalResponse.ACCEPT

    def _cancel_cb(self, goal_handle):
        return CancelResponse.ACCEPT

    # ---- 指令日志 (每条指令一条操作日志, 失败/异常再一条错误日志 → 后端 sys_log / sys_log_err) ----

    def _log_action(self) -> str:
        """操作日志动作标签 (如 "建图指令")"""
        return _LOG_ACTION.get(self.node_name, "指令")

    def _goal_desc(self, req: dict) -> str:
        """指令描述: 动作标签 + cmd_id + 其余参数 (供操作日志展示)"""
        text = f"{self._log_action()} {req.get('cmd_id', '')}".strip()
        params = {k: v for k, v in req.items() if k != "cmd_id"}
        if params:
            try:
                text += " " + json.dumps(params, ensure_ascii=False)
            except (TypeError, ValueError):
                pass
        return text[:200]

    def _cancel_logged(self, goal_handle):
        """取消指令也记一条 (App 的"停止导航"走的就是这条路径)"""
        resp = self._cancel_cb(goal_handle)
        ok = resp != CancelResponse.REJECT
        log_event(self, self._log_action(), "取消指令",
                  result=0 if ok else 1,
                  error_message="" if ok else "取消请求被拒绝")
        return resp

    def _execute_logged(self, goal_handle):
        """包一层 _execute: 每条指令上报一条操作日志, 失败/异常再上报错误日志

        日志上报失败不影响指令执行 (见 sb_ros_log.log_event/log_error 的不抛异常约定)。
        """
        try:
            req = self._parse_goal(goal_handle)
        except (ValueError, TypeError):
            req = {}
        t0 = time.monotonic()
        try:
            result = self._execute(goal_handle)
        except Exception as e:
            # 子类没兜住的异常: 记错误日志后原样抛出, 不改变原有失败行为
            log_event(self, self._log_action(), self._goal_desc(req),
                      result=1, error_message=str(e))
            log_error(self, f"{self._log_action()}执行异常: {e}")
            raise
        status, message = "", ""
        try:
            payload = json.loads(getattr(result, "result_msg", "") or "{}")
            status = str(payload.get("status", ""))
            # 文案字段有两个来源: base._ok/_err 用 message, base._cmd_result(nav_server /
            # region_server 的结果)用 msg(protocol 21 的 Result 定义为 {"progress","msg"})。
            # 只认 message 会把区域作业/导航的失败原因吞掉, 落成通用"未知"。
            message = str(payload.get("message") or payload.get("msg") or "")
        except (ValueError, TypeError, AttributeError):
            pass
        ok = status == "success"
        log_event(self, self._log_action(),
                  f"{self._goal_desc(req)} → {status or '未知'} "
                  f"({time.monotonic() - t0:.1f}s)",
                  result=0 if ok else 1,
                  error_message="" if ok else (message or status))
        if not ok:
            log_error(self, f"{self._log_action()}失败: {message or status}")
        return result

    def _execute(self, goal_handle):
        """子类实现: 解析 goal → 执行 → succeed/abort → 返回 Result"""
        raise NotImplementedError

    @staticmethod
    def run_server(cls, args=None):
        """统一入口: 初始化 → spin → 清理 (MultiThreadedExecutor 保证 feedback/回调不被长任务阻塞)"""
        rclpy.init(args=args)
        node = cls()
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        try:
            executor.spin()
        except KeyboardInterrupt:
            pass
        finally:
            node.destroy_node()
            rclpy.shutdown()
