"""定位导航栈监管：把 navigation.launch.py（FAST-LIO + lio_bridge + relocalization + map_server + Nav2 + RViz）
作为独立进程组运行，提供重启/停止/启动服务。Gazebo、底盘、twist_mux、safety_guard、goal_hold、mission_manager 不受影响。

服务（std_srvs/Trigger）：
  /system/restart_navigation   停止 → 等进程组全部退出 → 以最后有效全局位姿为初值重新启动
  /system/stop_navigation
  /system/start_navigation
话题：
  /system/navigation_state (std_msgs/String, latched)  RUNNING / STOPPING / STOPPED / DIED
"""
import os
import signal
import subprocess
import threading
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger


def yaw_of(q):
    import math
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class StackSupervisor(Node):
    def __init__(self):
        super().__init__('stack_supervisor')
        self.declare_parameter('launch_args', [''])          # ["pcd_path:=...", "use_sim_time:=true", ...]
        self.declare_parameter('autostart', True)
        self.declare_parameter('auto_restart', False)        # 子进程意外退出时自动重启
        self.declare_parameter('stop_timeout', 15.0)
        self.declare_parameter('pose_hint_max_age', 120.0)   # 最后全局位姿超过此时间（s，墙钟）不作为重启初值
        self.args = [a for a in self.get_parameter('launch_args').value if a]
        self.proc = None
        self.lock = threading.Lock()
        self.last_pose = None          # (x, y, yaw, wall_time)
        self.restarting = False
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(String, 'system/navigation_state', latched)
        self.hold_pub = self.create_publisher(Bool, 'nav_hold', latched)
        cb = ReentrantCallbackGroup()
        self.create_subscription(PoseStamped, 'global_pose', self.on_pose, 10, callback_group=cb)
        self.create_service(Trigger, 'system/restart_navigation', self.srv_restart, callback_group=cb)
        self.create_service(Trigger, 'system/stop_navigation', self.srv_stop, callback_group=cb)
        self.create_service(Trigger, 'system/start_navigation', self.srv_start, callback_group=cb)
        self.create_timer(1.0, self.watchdog, callback_group=cb)
        self.set_state('STOPPED')
        if self.get_parameter('autostart').value:
            self.start(use_hint=False)

    # ---------------- helpers ----------------
    def set_state(self, s):
        self.state = s
        self.state_pub.publish(String(data=s))
        self.get_logger().info(f'navigation stack: {s}')

    def on_pose(self, m):
        p = m.pose
        self.last_pose = (p.position.x, p.position.y, yaw_of(p.orientation), time.monotonic())

    def running(self):
        return self.proc is not None and self.proc.poll() is None

    def build_args(self, use_hint):
        args = [a for a in self.args if not a.split(':=')[0] in
                ('use_initial_pose', 'initial_x', 'initial_y', 'initial_yaw')]
        hint = None
        if use_hint and self.last_pose and time.monotonic() - self.last_pose[3] < self.get_parameter('pose_hint_max_age').value:
            hint = self.last_pose
        elif not use_hint:
            # 首次启动：沿用外部传入的初值设置
            return list(self.args), None
        if hint:
            args += ['use_initial_pose:=true', f'initial_x:={hint[0]:.3f}', f'initial_y:={hint[1]:.3f}',
                     f'initial_yaw:={hint[2]:.4f}']
        else:
            args += ['use_initial_pose:=false']   # 无可信位姿 → KISS-Matcher 全局重定位
        return args, hint

    # ---------------- process control ----------------
    def start(self, use_hint=True):
        with self.lock:
            if self.running():
                return False, 'already running'
            args, hint = self.build_args(use_hint)
            cmd = ['ros2', 'launch', 'rs_bringup', 'navigation.launch.py', *args]
            self.get_logger().info('starting: ' + ' '.join(cmd))
            # 新会话 = 新进程组，停止时整组发信号，不会残留子节点
            self.proc = subprocess.Popen(cmd, start_new_session=True)
            self.set_state('RUNNING')
            msg = 'started'
            if hint:
                msg += f' with pose hint x={hint[0]:.2f} y={hint[1]:.2f} yaw={hint[2]:.2f}'
            elif use_hint:
                msg += ' without pose hint (global relocalization)'
            return True, msg

    def stop(self):
        with self.lock:
            if not self.running():
                self.proc = None
                self.set_state('STOPPED')
                return True, 'not running'
            self.set_state('STOPPING')
            self.hold_pub.publish(Bool(data=True))          # 先锁住导航速度
            pgid = os.getpgid(self.proc.pid)
            timeout = self.get_parameter('stop_timeout').value
            for sig, wait in ((signal.SIGINT, timeout), (signal.SIGTERM, 5.0), (signal.SIGKILL, 3.0)):
                try:
                    os.killpg(pgid, sig)
                except ProcessLookupError:
                    break
                if self.wait_group(pgid, wait):
                    break
                self.get_logger().warn(f'process group {pgid} still alive after {sig.name}')
            self.proc = None
            self.set_state('STOPPED')
            return True, 'stopped'

    @staticmethod
    def wait_group(pgid, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            try:
                os.killpg(pgid, 0)
            except ProcessLookupError:
                return True
            try:
                os.waitpid(-pgid, os.WNOHANG)
            except ChildProcessError:
                pass
            time.sleep(0.2)
        return False

    def restart(self):
        if self.restarting:
            return False, 'restart already in progress'
        self.restarting = True
        try:
            self.stop()
            time.sleep(1.0)                                 # 让 DDS 清理已退出节点
            return self.start(use_hint=True)
        finally:
            self.restarting = False

    def watchdog(self):
        if self.state == 'RUNNING' and not self.running() and not self.restarting:
            code = self.proc.returncode if self.proc else None
            self.proc = None
            self.set_state('DIED')
            self.get_logger().error(f'navigation stack exited unexpectedly (code {code})')
            if self.get_parameter('auto_restart').value:
                threading.Thread(target=self.restart, daemon=True).start()

    # ---------------- services ----------------
    def srv_restart(self, _req, res):
        res.success, res.message = self.restart()
        return res

    def srv_stop(self, _req, res):
        res.success, res.message = self.stop()
        return res

    def srv_start(self, _req, res):
        res.success, res.message = self.start(use_hint=True)
        return res

    def shutdown(self):
        if self.running():
            self.stop()


def main():
    rclpy.init()
    node = StackSupervisor()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
