"""ROS2 Action 客户端封装 —— JSON-over-Action。

对齐 sb 的 action_base.py + action_protocol.py：
  - 自定义 Action 消息 CommonInterface（Goal.req_msg / Result.result_msg / Feedback.feedback_msg 均为 string）
  - JsonActionAdapter 负责 dict <-> JSON 字符串 <-> Action 消息互转
  - ActionClientBase 提供懒创建 client、send_goal、带超时的 future_result、后台 result 等待

用法（在 ROS 节点里）：
    from .action_client import ActionClientBase, JsonActionAdapter
    cli = ActionClientBase(server_name="/map_cmd_group", server_label="建图")
    cli.bind_node(node)                     # 绑定 rclpy 节点
    gh, err = cli.send_goal({"cmd_id": "0x1301"}, timeout=5.0)
"""
import json
import threading

from . import ros_config


# action_msgs/GoalStatus 状态码 -> 中文名（rclpy 的 GoalStatus 是 msg 类，无 STATUS_NAMES）
_GOAL_STATUS_NAMES = {
    0: "UNKNOWN",
    1: "ACCEPTED",
    2: "EXECUTING",
    3: "CANCELING",
    4: "SUCCEEDED",
    5: "CANCELED",
    6: "ABORTED",
}


class JsonActionAdapter:
    """dict <-> Action 消息（JSON 字符串）适配器。

    CommonInterface 接口三个字段：
      Goal.req_msg         = JSON 字符串
      Result.result_msg    = JSON 字符串
      Feedback.feedback_msg = JSON 字符串
    """

    def __init__(self):
        self._interface = None

    def _load_interface(self):
        """懒加载 interface_package.action.CommonInterface。"""
        if self._interface is None:
            pkg = ros_config.ACTION_INTERFACE_PKG
            name = ros_config.ACTION_INTERFACE_NAME
            mod = __import__(f"{pkg}.action", fromlist=[name])
            self._interface = getattr(mod, name)
        return self._interface

    def encode_goal(self, payload: dict):
        """dict -> Goal 消息（req_msg = JSON 字符串）。"""
        ifc = self._load_interface()
        text = json.dumps(payload, ensure_ascii=False)
        return ifc.Goal(req_msg=text)

    def encode_cancel_goal(self, payload: dict = None):
        """dict -> Goal 消息（用于 cancel 兜底补发）。"""
        return self.encode_goal(payload or {})

    @staticmethod
    def _payload(value) -> dict:
        """把 JSON 字符串 / bytes / dict 统一解析成 dict。"""
        if isinstance(value, dict):
            return value
        if isinstance(value, (bytes, bytearray)):
            try:
                value = bytes(value).decode("utf-8")
            except UnicodeError:
                return {}
        if isinstance(value, str):
            try:
                decoded = json.loads(value or "{}")
            except (TypeError, ValueError):
                return {}
            return decoded if isinstance(decoded, dict) else {}
        return {}

    def decode_result(self, result) -> dict:
        """Action Result -> dict（result_msg JSON 字符串解析）。"""
        try:
            return self._payload(getattr(result, "result_msg", None))
        except Exception:
            return {}

    def decode_feedback(self, feedback) -> dict:
        """Action Feedback -> dict（feedback_msg JSON 字符串解析）。

        rclpy Humble 的 feedback 回调可能收到 FeedbackMessage 包装体
        （含 .feedback），需先解包。
        """
        fb = feedback
        if not hasattr(fb, "feedback_msg") and hasattr(fb, "feedback"):
            fb = fb.feedback
        try:
            return self._payload(getattr(fb, "feedback_msg", None))
        except Exception:
            return {}


class ActionClientBase:
    """通用 Action Client 基类。

    子类或实例只需指定 server_name / server_label，
    绑定 rclpy 节点后即可 send_goal。
    """

    def __init__(self, server_name: str, server_label: str = "Action"):
        self.server_name = server_name
        self.server_label = server_label
        self._lock = threading.Lock()
        self._current_goal_handle = [None]
        self._adapter = JsonActionAdapter()
        self._node = None
        self._client = None

    # ---------- 节点绑定 ----------
    def bind_node(self, node):
        """绑定 rclpy 节点；换节点后需重新绑定（懒重建 client）。"""
        self._node = node
        self._client = None

    # ---------- 客户端懒创建 ----------
    def get_client(self):
        if self._node is None:
            return None
        if self._client is None or not self._client.server_is_ready():
            from rclpy.action import ActionClient
            ifc = self._adapter._load_interface()
            self._client = ActionClient(self._node, ifc, self.server_name)
        return self._client

    # ---------- 带超时的 future 等待 ----------
    @staticmethod
    def future_result(future, timeout: float):
        """rclpy Future 带超时等待 -> (value, err_msg)。"""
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

    # ---------- goal 句柄管理 ----------
    @property
    def current_handle(self):
        with self._lock:
            return self._current_goal_handle[0]

    def set_handle(self, gh):
        with self._lock:
            self._current_goal_handle[0] = gh

    def clear_handle(self, gh):
        with self._lock:
            if self._current_goal_handle[0] is gh:
                self._current_goal_handle[0] = None

    # ---------- 默认打印（服务输出实时可见） ----------
    def _default_feedback_cb(self, feedback):
        """默认 feedback 回调：打印 Action Server 的进度反馈。"""
        try:
            data = self._adapter.decode_feedback(feedback)
            self._print(f"[Feedback] {self.server_label} 进度", data)
        except Exception as e:
            self._print(f"[Feedback] {self.server_label} 解析失败", {"error": str(e)})

    def _default_result_handler(self, result, err_msg, errored):
        """默认 result 回调：打印 Action Server 的最终结果。"""
        if errored:
            self._print(f"[Result] {self.server_label} 异常", {"error": err_msg})
            return
        if result is None:
            self._print(f"[Result] {self.server_label} 超时/无结果", {"error": err_msg or "timeout"})
            return
        try:
            status = getattr(result, "status", None)
            status_name = _GOAL_STATUS_NAMES.get(status, str(status))
            data = self._adapter.decode_result(result)
            self._print(f"[Result] {self.server_label} 完成 (status={status_name})", data)
        except Exception as e:
            self._print(f"[Result] {self.server_label} 解析失败", {"error": str(e)})

    def _print(self, title: str, data):
        """统一打印：带服务名 + JSON 格式化。"""
        try:
            body = json.dumps(data, ensure_ascii=False, indent=2)
        except Exception:
            body = str(data)
        print(f"{title} server={self.server_name}\n{body}")

    # ---------- 发送 goal ----------
    def send_goal(self, payload: dict, timeout: float = None,
                  feedback_cb=None):
        """发 Action Goal -> (goal_handle, err_msg)。

        成功返回 (gh, "")；失败返回 (None, 错误信息)。
        feedback_cb 缺省时使用默认打印回调（实时打印 feedback 进度）。
        """
        if ros_config.SIMULATION_MODE:
            print(f"[模拟] {self.server_label} send_goal {payload}")
            return None, ""

        if timeout is None:
            timeout = ros_config.ACTION_GOAL_ACCEPT_TIMEOUT

        client = self.get_client()
        if client is None:
            return None, "ROS2 节点未初始化"
        if not client.wait_for_server(
                timeout_sec=ros_config.ACTION_SERVER_WAIT_TIMEOUT):
            return None, f"{self.server_label} Action Server ({self.server_name}) 不可用"

        # 打印发出的 goal
        self._print(f"[Goal] {self.server_label} 发送请求", payload)

        goal = self._adapter.encode_goal(payload)
        fb_cb = feedback_cb if feedback_cb is not None else self._default_feedback_cb
        gh, err = self.future_result(
            client.send_goal_async(goal, feedback_callback=fb_cb), timeout)
        if err:
            return None, f"发送{self.server_label}目标失败: {err}"
        if gh is None or not gh.accepted:
            return None, f"{self.server_label}目标被拒绝"
        self._print(f"[Goal] {self.server_label} 已接受", {})
        return gh, ""

    # ---------- 后台 result 等待 ----------
    def spawn_result_waiter(self, gh, timeout=None, handler=None):
        """后台线程等 result（带超时）→ handler(result, err_msg, errored) → 清理句柄。

        handler 缺省时使用默认打印（打印最终 result 结果）。
        """
        if handler is None:
            handler = self._default_result_handler
        if timeout is None:
            timeout = ros_config.ACTION_RESULT_TIMEOUT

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

    # ---------- 取消当前 goal ----------
    def cancel_current(self):
        gh = self.current_handle
        client = self.get_client()
        if gh is not None and client is not None and client.server_is_ready():
            try:
                gh.cancel_goal_async()
                return True
            except Exception:
                return False
        return False
