"""Android-facing ROS operations using the robot_stack launch files and native APIs."""

import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
from tempfile import TemporaryDirectory
from threading import RLock, Thread
import time

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from sbkit import err_result, ok_result
from sbkit.ros import MAP_SAVE_DIR, robot_state
from sbkit.ros.core import gridmap, ros_slam
from sbkit.ros.state.state_defs import RobotMode


class StackError(RuntimeError):
    """An operation could not be completed on the current ROS session."""


class RobotStack:
    def __init__(self, *, sim=False, test_nav_yaw=None, test_pose_hint=False):
        self.sim = sim
        self.test_nav_yaw = test_nav_yaw
        self.test_pose_hint = test_pose_hint
        self.maps = Path(MAP_SAVE_DIR).resolve()
        self.maps.mkdir(parents=True, exist_ok=True)
        self.work = TemporaryDirectory(prefix=".app-stack-", dir=self.maps)
        self.work_path = Path(self.work.name)
        config = Path(get_package_share_directory("rs_bringup"), "config", "map_export.yaml")
        params = yaml.safe_load(config.read_text())
        params["lio_bridge"]["ros__parameters"]["export"]["directory"] = str(self.work_path)
        self.export_config = self.work_path / "map_export.yaml"
        self.export_config.write_text(yaml.safe_dump(params))

        self.lock = RLock()
        self.process = None
        self.mode = None
        self.map_name = None
        self.save_status = self._save_status()
        self.save_worker = None
        self.goal = None
        self.goal_result = None
        self.goal_pending = False
        self.distance_start = None
        self.distance_remaining = None
        self.progress = 0
        self.localizing = False
        self.awaiting_hint_reset = False
        self.closing = False
        self.ready = False
        self.tracking = False
        self.pose = None
        self.pose_at = 0.0
        self.grid = None

        self.context = Context()
        rclpy.init(context=self.context)
        self.node = Node("grinder_robot_stack", context=self.context, parameter_overrides=[
            Parameter("use_sim_time", value=sim),
        ])
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(Bool, "/localization/ready", self._on_ready, latched)
        self.node.create_subscription(String, "/localization/state", self._on_state, latched)
        self.node.create_subscription(PoseStamped, "/global_pose", self._on_pose, 10)
        self.node.create_subscription(OccupancyGrid, "/map", self._on_map, latched)
        self.hint = self.node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 1)
        self.save_client = self.node.create_client(Trigger, "/save_map")
        self.nav = ActionClient(self.node, NavigateToPose, "/navigate_to_pose")
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.thread = Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def _on_ready(self, msg):
        with self.lock:
            self.ready = msg.data
            if not msg.data:
                self.awaiting_hint_reset = False

    def _on_state(self, msg):
        with self.lock:
            self.tracking = msg.data == "TRACKING"

    def _on_pose(self, msg):
        if msg.header.frame_id != "map":
            return
        p = msg.pose.position
        q = msg.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        with self.lock:
            self.pose = {"x": p.x, "y": p.y, "yaw": yaw}
            self.pose_at = time.monotonic()

    def _on_map(self, msg):
        with self.lock:
            if self.mode == "mapping" and msg.header.frame_id == "map":
                self.grid = msg
                if self.sim:
                    gridmap._on_gridmap(msg)

    def _running(self):
        return self.process is not None and self.process.poll() is None

    def _stop(self):
        if self.process is not None:
            if self._running():
                try:
                    os.killpg(self.process.pid, signal.SIGINT)
                except ProcessLookupError:
                    pass
                try:
                    self.process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    try:
                        os.killpg(self.process.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
                    self.process.wait()
            self.process = None
        self.mode = self.map_name = self.pose = self.grid = None
        self.ready = self.tracking = False
        self.pose_at = 0.0
        self.awaiting_hint_reset = False

    def _launch(self, launch_file, *args):
        if self.closing:
            raise StackError("车机正在关闭")
        self._stop()
        self.process = subprocess.Popen(
            ["ros2", "launch", "rs_bringup", launch_file, *args],
            cwd=self.work_path, start_new_session=True,
        )

    def _check_idle(self):
        if (self.goal_pending or self.goal is not None or self.localizing
                or self.save_status["saving"] or robot_state.nav_active):
            raise StackError("当前有定位、导航或保存任务正在执行")
        if robot_state.is_charging:
            raise StackError("充电中无法执行该操作")

    @staticmethod
    def _wait_until(check, timeout, message):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if check():
                return
            time.sleep(0.05)
        raise StackError(message)

    @classmethod
    def _result(cls, future, timeout, description):
        cls._wait_until(future.done, timeout, description)
        return future.result()

    def slam_status(self):
        with self.lock:
            return {"available": True, "is_mapping": self.mode == "mapping" and self._running(),
                    "server_online": self.save_client.service_is_ready(), "map_save_path": str(self.maps)}

    def get_save_status(self):
        with self.lock:
            return ok_result(dict(self.save_status))

    def map_frame(self):
        with self.lock:
            msg = self.grid if self.mode == "mapping" and self._running() else None
        if msg is None:
            return None
        from sbkit.ros.utils.map_converter import encode_occupancy
        info = msg.info
        return {"available": True, "width": info.width, "height": info.height,
                "resolution": info.resolution, "origin_x": info.origin.position.x,
                "origin_y": info.origin.position.y,
                "data": encode_occupancy(bytes(value & 0xff for value in msg.data))}

    def start_mapping(self):
        with self.lock:
            self._check_idle()
            if self.mode == "mapping" and self._running():
                return ok_result(message="建图已在运行中")
            if robot_state.is_mapping:
                robot_state.set_mode(RobotMode.IDLE)
            launch_file = "sim_mapping.launch.py" if self.sim else "mapping.launch.py"
            gridmap.reset_baseline()
            args = [f"map_export_config:={self.export_config}", "rviz:=false"]
            if self.sim:
                args.extend(("x:=-2.0", "y:=-7.0"))
            self._launch(launch_file, *args)
            self.mode = "mapping"
            self.save_status = self._save_status()
            if not robot_state.set_mode(RobotMode.MAPPING):
                self._stop()
                raise StackError("当前机器人状态无法启动建图")
            return ok_result(message="建图启动指令已下发")

    def stop_mapping(self, save):
        with self.lock:
            if self.mode != "mapping":
                return ok_result(message="建图已停止")
            if not self._running():
                self._stop()
                robot_state.set_mode(RobotMode.IDLE)
                raise StackError("建图进程已退出")
            if save:
                saved = self.save_map(stop=True)
                return ok_result({"save_result": saved}, message="地图后台保存中")
            if self.save_status["saving"]:
                raise StackError("地图正在保存")
            self._stop()
            robot_state.set_mode(RobotMode.IDLE)
            return ok_result(message="建图已停止")

    @staticmethod
    def _save_status(*, name="", saving=False, saved=False, error=""):
        return {"saving": saving, "saved": saved, "failed": bool(error),
                "map_name": name, "error": error}

    def _map_directory(self, name):
        if not isinstance(name, str) or not name or Path(name).name != name or name.startswith("."):
            raise StackError("无效的地图名称")
        return self.maps / name

    def save_map(self, name=None, *, stop=False):
        with self.lock:
            if self.mode != "mapping" or not self._running() or not self.save_client.service_is_ready():
                raise StackError("建图未就绪，/save_map 当前不可用")
            if self.save_status["saving"]:
                raise StackError("地图正在保存")
            if name:
                destination = self._map_directory(name)
                if destination.exists():
                    raise StackError("同名地图已存在，覆盖规则待确认")
            self.save_status = self._save_status(name=name or "", saving=True)
            self.save_worker = Thread(target=self._save, args=(name, stop), daemon=True)
            self.save_worker.start()
            return ok_result({"map_name": name or ""}, message="地图保存指令已下发")

    def _save(self, name, stop):
        try:
            response = self._result(self.save_client.call_async(Trigger.Request()), 60, "保存地图超时")
            if not response.success:
                raise StackError(response.message)
            exported = Path(response.message).resolve()
            if exported.parent.parent != self.work_path:
                raise StackError("/save_map 返回的文件不在当前建图导出目录")
            name = name or exported.stem
            destination = self._map_directory(name)
            with TemporaryDirectory(dir=self.maps, prefix=".save-") as temp:
                staged = Path(temp, "map")
                staged.mkdir()
                for suffix in (".pgm", ".pcd"):
                    shutil.copyfile(exported.with_suffix(suffix), staged / f"map{suffix}")
                meta = yaml.safe_load(exported.read_text())
                meta["image"] = "map.pgm"
                (staged / "map.yaml").write_text(yaml.safe_dump(meta))
                if destination.exists():
                    raise StackError("同名地图已存在，覆盖规则待确认")
                staged.rename(destination)
            pgm = destination / "map.pgm"
            map_yaml = destination / "map.yaml"
            entry = ros_slam._build_map_entry(
                name, str(destination), str(pgm), str(map_yaml), map_yaml.stat().st_mtime,
                ros_slam._read_map_yaml(str(map_yaml)), {},
            )
            ros_slam._cache_add_map(str(self.maps), entry)
            with self.lock:
                if stop:
                    self._stop()
                    robot_state.set_mode(RobotMode.IDLE)
                    self._start_navigation(name, destination / "map.pcd", map_yaml)
                    robot_state.set_selected_map(name)
                self.save_status = self._save_status(name=name, saved=True)
        except Exception as exc:
            with self.lock:
                self.save_status = self._save_status(name=name or "", error=str(exc))

    def select_map(self, name):
        directory = self._map_directory(name)
        pcd, map_yaml = directory / "map.pcd", directory / "map.yaml"
        if not all(path.is_file() for path in (pcd, map_yaml, directory / "map.pgm")):
            raise StackError("此地图需要同坐标的 map.pcd、map.yaml 和 map.pgm，旧 Lightning 地图格式待确认")
        with self.lock:
            if self.mode == "mapping":
                if self._running():
                    raise StackError("请先结束建图")
                self._stop()
                robot_state.set_mode(RobotMode.IDLE)
            if self.map_name == name and self._running():
                return ok_result({"name": name})
            self._check_idle()
            self._start_navigation(name, pcd, map_yaml)
            robot_state.set_selected_map(name)
            return ok_result({"name": name})

    def _start_navigation(self, name, pcd, map_yaml):
        args = [f"pcd_path:={pcd}", f"map_yaml:={map_yaml}",
                "enable_safety:=true", "enable_collision_monitor:=true", "start_coverage:=false"]
        if self.sim:
            args.extend(("mode:=sim", "x:=-2.0", "y:=-7.0", "global_init:=true"))
        else:
            args.extend(("mode:=real", "chassis_backend:=none"))
        self._launch("system.launch.py", *args)
        self.mode = "navigation"
        self.map_name = name

    def localization_pose(self):
        with self.lock:
            if (self.mode == "navigation" and self._running() and self.ready and self.tracking
                    and not self.awaiting_hint_reset and time.monotonic() - self.pose_at < 2):
                return dict(self.pose)
        return None

    def localize(self, name, hint=None):
        if hint is not None and not self.test_pose_hint:
            return err_result("人工标原点的严格航向与里程计锚点语义待确认")
        with self.lock:
            self._check_idle()
            already_loaded = self.map_name == name and self._running()
            self.select_map(name)
            if hint is None and already_loaded:
                self._start_navigation(name, self.maps / name / "map.pcd", self.maps / name / "map.yaml")
            self.localizing = True
        try:
            if hint is not None:
                self._wait_until(lambda: self.hint.get_subscription_count() > 0, 45, "/initialpose 未就绪")
                with self.lock:
                    msg = PoseWithCovarianceStamped()
                    msg.header.frame_id = "map"
                    msg.header.stamp = self.node.get_clock().now().to_msg()
                    msg.pose.pose = self._target(*hint).pose
                    self.awaiting_hint_reset = self.ready
                    self.ready = False
                    self.pose_at = 0.0
                    self.hint.publish(msg)
            self._wait_until(lambda: self.localization_pose() is not None, 75, "定位未收敛或位姿已过期")
            pose = self.localization_pose()
            if pose is None:
                raise StackError("定位位姿已过期")
            robot_state.origin_required = False
            data = {"localized": True, "map_name": name, **pose}
            if hint is None:
                data["auto_searched"] = True
            return ok_result(data)
        finally:
            with self.lock:
                self.localizing = False
                self.awaiting_hint_reset = False

    def _target(self, x, y, yaw):
        goal = PoseStamped()
        goal.header.frame_id = "map"
        goal.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.position.x = x
        goal.pose.position.y = y
        goal.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.orientation.w = math.cos(yaw / 2)
        return goal

    def navigate(self, x, y):
        if self.test_nav_yaw is None:
            return err_result("App 只发送 x/y，Nav2 目标航向规则待确认")
        with self.lock:
            self._check_idle()
            pose = self.localization_pose()
            if pose is None or robot_state.origin_required:
                raise StackError("请先完成定位")
            if not self.nav.server_is_ready():
                raise StackError("/navigate_to_pose 尚未就绪")
            if not robot_state.update_robot_nav_start(x, y):
                raise StackError("当前机器人状态无法启动导航")
            self.goal_pending = True
            self.distance_start = None
            self.distance_remaining = math.hypot(x - pose["x"], y - pose["y"])
            self.progress = 0
        try:
            goal = NavigateToPose.Goal(pose=self._target(x, y, self.test_nav_yaw))
            request = self.nav.send_goal_async(goal, feedback_callback=self._feedback)
            try:
                handle = self._result(request, 4, "Nav2 未及时确认目标")
            except StackError:
                request.add_done_callback(self._cancel_late_goal)
                raise
            if not handle.accepted:
                raise StackError("Nav2 拒绝导航目标")
            with self.lock:
                self.goal = handle
                self.goal_result = handle.get_result_async()
                self.goal_result.add_done_callback(self._finish_goal)
            return ok_result({"message": "导航目标已下发", "goal_x": x, "goal_y": y})
        except Exception as exc:
            robot_state.update_robot_nav_err(str(exc))
            raise
        finally:
            with self.lock:
                self.goal_pending = False

    @staticmethod
    def _cancel_late_goal(future):
        handle = future.result()
        if handle and handle.accepted:
            handle.cancel_goal_async()

    def nav_status(self):
        return {"strategy": "action", "active": robot_state.nav_active,
                "stage": robot_state.nav_stage, "goal_x": robot_state.nav_goal_x,
                "goal_y": robot_state.nav_goal_y, "distance": self.distance_remaining,
                "progress": robot_state.nav_progress, "action_stage": robot_state.nav_action_stage,
                "elapsed": robot_state.nav_elapsed}

    def _feedback(self, msg):
        with self.lock:
            if self.goal is None or list(msg.goal_id.uuid) != list(self.goal.goal_id.uuid):
                return
            distance = msg.feedback.distance_remaining
            if not math.isfinite(distance) or distance < 0:
                return
            self.distance_remaining = distance
            if self.distance_start is None:
                if distance == 0:
                    return
                self.distance_start = distance
            estimate = int(100 * (1 - distance / max(self.distance_start, 0.01)))
            self.progress = max(self.progress, min(99, estimate))
            robot_state.update_robot_nav_step(self.progress, {"stage": "navigating"})

    def _finish_goal(self, future):
        with self.lock:
            if future is not self.goal_result:
                return
            self.goal = self.goal_result = None
            self.distance_remaining = None
            response = future.result()
            if response is not None and response.status == GoalStatus.STATUS_SUCCEEDED:
                robot_state.update_robot_nav_step(100, {"stage": "navigating"})
                robot_state.update_robot_nav_finish()
            elif response is not None and response.status == GoalStatus.STATUS_CANCELED:
                robot_state.update_robot_nav_cancel()
            else:
                robot_state.update_robot_nav_err("导航失败")

    def cancel_navigation(self):
        with self.lock:
            if self.goal_pending:
                raise StackError("Nav2 正在确认目标，请稍后重试")
            handle, result = self.goal, self.goal_result
        if handle is not None:
            self._result(handle.cancel_goal_async(), 4, "Nav2 取消请求超时")
            terminal = self._result(result, 8, "Nav2 尚未结束导航")
            if terminal is None or terminal.status not in (
                GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED
            ):
                raise StackError("Nav2 未返回有效终态")
            self._finish_goal(result)
        return ok_result(message="导航已结束")

    def close(self):
        with self.lock:
            self.closing = True
            self._stop()
        if self.save_worker is not None:
            self.save_worker.join()
        self.executor.shutdown()
        self.thread.join()
        self.node.destroy_node()
        self.context.try_shutdown()
        self.work.cleanup()


stack = None


def get_stack():
    if stack is None:
        raise StackError("robot_stack 未启动")
    return stack


def invoke(method, *args):
    try:
        return getattr(get_stack(), method)(*args)
    except (StackError, OSError, ValueError) as exc:
        return err_result(str(exc))


def get_slam_status():
    if stack is None:
        return {"available": False, "is_mapping": False}
    return stack.slam_status()


def select_map(name):
    return invoke("select_map", name)


def pending_contract(feature):
    return err_result(f"{feature}的 ROS 接口语义待确认")


def update_status(data):
    data["slam"] = get_slam_status()
    if stack is not None:
        pose = stack.localization_pose()
        data["map_pose"] = (
            {**pose, "available": True, "yaw_deg": round(math.degrees(pose["yaw"]), 2)}
            if pose else {"x": 0.0, "y": 0.0, "yaw": 0.0, "yaw_deg": 0.0, "available": False}
        )
        data["nav"] = stack.nav_status()
    return data
