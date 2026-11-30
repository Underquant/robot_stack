"""
Action 客户端公共基类 — 收敛 action_slam / action_loc / action_nav 的重复骨架

三个客户端共用的基础设施（原各模块各自维护一份）：
  - rclpy Future 带超时等待（Event + done_callback）
  - interface_package.CommonInterface 加载
  - client 懒创建（节点重建后自动重建，缓存挂在节点实例上）
  - goal 句柄锁 + 单任务管理
  - 后台 result 等待线程（带超时, 自动清理句柄, 防服务端失联后句柄永久占位）

子类仅需配置 server_name / server_label / client_attr，
并保留各自协议差异与状态处理（feedback 回调、result 语义、模式切换等）。
"""

import json
import threading

from ..action_protocol import JsonActionAdapter


class ActionClientBase:
    """Action 客户端公共基类

    子类配置:
        server_name:  Action Server 名 (e.g. "/map_cmd_group")
        server_label: 错误提示/日志用中文名 (e.g. "建图")
        client_attr:  挂在 rclpy 节点实例上的 client 属性名 (e.g. "_map_action_client")
    """

    server_name = "/cmd_group"
    server_label = "Action"
    client_attr = "_action_client"

    def __init__(self):
        self._lock = threading.Lock()
        self._current_goal_handle = [None]  # 当前进行中的 goal handle（仅一个任务）
        self._protocol_adapter = None

    # ── 公共工具（原各模块 _future_result / _load_interface）──
    @staticmethod
    def future_result(future, timeout):
        """rclpy 的 Future 不支持 result(timeout=)，用 Event + done_callback 实现带超时等待

        Returns:
            (value, err_msg) — 成功时 err_msg=""
        """
        box = [None]
        err = [""]
        done = threading.Event()

        def _on_done(f):
            try:
                box[0] = f.result()
            except Exception as e:
                err[0] = str(e)
            done.set()

        future.add_done_callback(_on_done)
        if not done.wait(timeout=timeout):
            return None, "等待 Action 响应超时"
        return box[0], err[0]

    @staticmethod
    def load_interface():
        """加载 interface_package.CommonInterface（后端环境需 source ros_ws / PYTHONPATH 指向 install）"""
        from interface_package.action import CommonInterface
        return CommonInterface

    @staticmethod
    def result_payload(result) -> dict:
        """解析 Action result 的 result_msg(JSON 字符串) → dict（缺失/非法时返回 {}）"""
        try:
            return json.loads(result.result.result_msg or "{}")
        except Exception:
            return {}

    def get_protocol_adapter(self):
        """返回本客户端的 JSON Action 适配器，可由子类覆盖工厂。"""

        if self._protocol_adapter is None:
            self._protocol_adapter = JsonActionAdapter(
                interface_factory=self.load_interface
            )
        return self._protocol_adapter

    def result_outcome(self, result):
        """把 Action result 解析为结构化 outcome。"""

        return self.get_protocol_adapter().decode_result(result)

    # ── client 懒创建（节点重建后自动重建，缓存挂在节点实例上）──
    def get_client(self):
        """获取（懒创建）Action client；节点重建后自动重建（缓存挂在节点实例上）"""
        from ..state.robot_node import node_holder
        tp = node_holder.get()
        if tp is None:
            return None
        cli = getattr(tp, self.client_attr, None)
        if cli is None or not cli.server_is_ready():
            # 注意: 机器人端 rclpy 无 Node.create_action_client, 用 ActionClient(node, type, name)
            from rclpy.action import ActionClient
            cli = ActionClient(tp, self.load_interface(), self.server_name)
            setattr(tp, self.client_attr, cli)
        return cli

    # ── goal 句柄管理（单任务: 新 goal 前检查, 结束/超时后清理）──
    @property
    def current_handle(self):
        """当前进行中的 goal handle（无则 None）"""
        with self._lock:
            return self._current_goal_handle[0]

    def set_handle(self, gh):
        """登记当前 goal 句柄"""
        with self._lock:
            self._current_goal_handle[0] = gh

    def clear_handle(self, gh):
        """若句柄仍是 gh 则清空（防误清新任务）"""
        with self._lock:
            if self._current_goal_handle[0] is gh:
                self._current_goal_handle[0] = None

    # ── 发 goal → (goal_handle, err_msg)（含接受等待）──
    def send_goal(self, payload: dict, timeout: float, feedback_cb=None):
        """发 action goal → 返回 (goal_handle, err_msg)

        timeout: goal 接受等待上限；feedback_cb: 服务端 feedback 回调（可选）
        """
        from ..state.robot_node import node_holder
        tp = node_holder.get()
        if tp is None:
            return None, "ROS2 节点未初始化"
        client = self.get_client()
        if client is None:
            return None, "ROS2 节点未初始化"
        if not client.wait_for_server(timeout_sec=5.0):
            return None, f"{self.server_label} Action Server ({self.server_name}) 不可用"
        goal = self.get_protocol_adapter().encode_goal(payload)
        gh, err = self.future_result(client.send_goal_async(goal, feedback_callback=feedback_cb), timeout)
        if err:
            return None, f"发送{self.server_label}目标失败: {err}"
        if gh is None or not gh.accepted:
            return None, f"{self.server_label}目标被拒绝"
        return gh, ""

    # ── 后台 result 等待（带超时, 完成后自动清理句柄）──
    def spawn_result_waiter(self, gh, timeout, handler=None):
        """后台线程等 goal result（带超时）→ handler(result, err_msg, errored) → 清理句柄

        timeout: 等待上限；None 表示一直等到 result（长作业场景）。
        不阻塞 Web 请求线程；result 为 None 表示超时（errored=False）或等待异常（errored=True）。
        handler 缺省时仅清理句柄（fire & forget 场景）。
        """
        def _run():
            errored = False
            try:
                result, rerr = self.future_result(gh.get_result_async(), timeout)
            except Exception as e:
                result, rerr, errored = None, str(e), True
            try:
                if handler is not None:
                    handler(result, rerr, errored)
            finally:
                self.clear_handle(gh)
        threading.Thread(target=_run, daemon=True).start()
