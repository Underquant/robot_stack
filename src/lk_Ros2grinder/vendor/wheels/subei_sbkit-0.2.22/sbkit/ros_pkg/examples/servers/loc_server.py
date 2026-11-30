"""定位 Action Server — /loc_cmd_group (完整实现, 对齐 sbRos action_loc.py + master_panel._on_reloc)

协议 (对齐 Ros1 sbRos action_loc.py 客户端):
  Goal.req_msg JSON:
    {"cmd_id":"0x1405","mode":0,"target":{"x":..,"y":..,"theta":..},"map_path":".."}  重定位开始
    {"cmd_id":"0x1406","mode":0,"target":{...}}                                       取消定位 → 关闭 run_loc_online
    {"cmd_id":"0x1407","map_name":"..","map_path":".."}                               切换地图
    {"cmd_id":"0x1408","target":{"x":..,"y":..,"theta":..}}                           补发初始位姿 (扩展指令, 不重启进程)
  map_path: 2D/3D 地图单目录, 客户端传入, 缺省回退业务 maps 目录 (lightning map_path 同步指向它)
  Feedback JSON: {"status":"running","step":"..","detail":".."}
  Result   JSON: {"status":"success"|"error","message":".."}

用法: ros2 run robot_actions loc_server
"""
import math
import os
import subprocess
import threading
import time

from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import Empty, Float32, String

from .. import paths, proc, state
from ..base import ActionNodeBase
from ..protocol import (
    CMD_LOC_CANCEL, CMD_LOC_REPUBLISH, CMD_LOC_START, CMD_LOC_SWITCH,
    LATCHED_QOS, LIGHTNING_YAML, MAPS_DIR, SERVER_LOC,
    TOPIC_CONFIDENCE, TOPIC_CONFIRM_INIT, TOPIC_INITIALPOSE, TOPIC_MAP_FILE, TOPIC_MAP_YAML,
)


# 重启 lightning 后固定等待时长: 让新进程完成 DDS 订阅(启动约需 2~3s)
_FRESH_LAUNCH_GRACE = 3.0


class LocServer(ActionNodeBase):
    node_name = "loc_server"
    server_name = SERVER_LOC

    def __init__(self):
        super().__init__()
        state.bind(self)
        # 地图路径用 TRANSIENT_LOCAL(depth=1) 发布: 车机 ROS 栈重启后, 后启动的
        # segment_planner / nav_server 也能立刻拿到最后一次下发的地图(详见 protocol.LATCHED_QOS)
        self._pub_map_file = self.create_publisher(String, TOPIC_MAP_FILE, LATCHED_QOS)
        self._pub_map_yaml = self.create_publisher(String, TOPIC_MAP_YAML, LATCHED_QOS)
        self._pub_initialpose = self.create_publisher(PoseWithCovarianceStamped, TOPIC_INITIALPOSE, 10)
        # 解除 lightning judge_only 用: 初始位姿后定位收敛(confidence≥1.8)才发 confirm_init, 否则不发 TF
        self._pub_confirm_init = self.create_publisher(Empty, TOPIC_CONFIRM_INIT, 10)
        self._min_init_conf = 1.8
        self._last_conf = 0.0
        self._last_conf_time = 0.0
        self.create_subscription(Float32, TOPIC_CONFIDENCE, self._on_conf, 10)
        # ---- 复用与守护状态 ----
        self._running_map = None        # 当前 run_loc_online 进程加载的地图名(None=未知)
        self._guard_suppress = False    # True=用户主动停定位(0x1406), 守护不拉起
        self._guard_last_launch = 0.0   # 守护最近一次拉起时间戳(防抖)
        # 进程操作锁: 守护与 0x1405 都要"杀旧起新", 多线程执行器下会并发(双起)
        self._loc_proc_lock = threading.Lock()
        # 定位进程守护: run_loc_online 意外退出(非建图态/未被用户停止)时自动拉起
        self.create_timer(5.0, self._guard_loc)
        # 开机自愈: 按 lightning yaml 记录的地图补发一次地图路径。车机 ROS 栈整体重启后
        # 无人再下发地图(旧版只在 App 切地图的 0x1407 里发), segment_planner / nav_server
        # 会永久停在"地图未加载", 切方案(0x1502)/框选全被忽略, App 上表现为"看不到路径规划"
        # (2026-09-14 现场: 23:54 全量重启后 5 次切方案全部落空)。配合 LATCHED_QOS
        # (TRANSIENT_LOCAL), 后启动的订阅者也能拿到这一帧, 不必再人工去 App 点一次地图。
        self._publish_map_from_config()

    def _on_conf(self, msg):
        self._last_conf = float(msg.data)
        self._last_conf_time = time.monotonic()

    # ---- 工具 ----
    def _update_lightning_map_path(self, map_name, maps_dir=""):
        """更新 lightning yaml map_path (目录由客户端 map_path 传入, 缺省业务 maps 目录)"""
        maps_dir = maps_dir or MAPS_DIR
        try:
            if not os.path.exists(LIGHTNING_YAML):
                self.get_logger().info(f"lightning yaml 不存在: {LIGHTNING_YAML}")
                return
            with open(LIGHTNING_YAML) as f:
                lines = f.readlines()
            if not lines:
                # 防空写: yaml 已被清空时不要覆盖成空文件 (需先恢复 yaml)
                self.get_logger().info(f"lightning yaml 为空, 跳过更新: {LIGHTNING_YAML}")
                return
            new_path = f"  map_path: {maps_dir}/{map_name}/\n"
            with open(LIGHTNING_YAML, "w") as f:
                for line in lines:
                    if line.strip().startswith("map_path:"):
                        f.write(new_path)
                    else:
                        f.write(line)
        except Exception as e:
            self.get_logger().info(f"YAML 更新失败: {e}")

    def _publish_map_files(self, map_name, maps_dir=""):
        """发布 2D 地图文件路径 (目录由客户端 map_path 传入, 缺省用业务 maps 目录; 旧版平铺兜底)"""
        maps_dir = maps_dir or MAPS_DIR
        folder = os.path.join(maps_dir, map_name)
        if os.path.isfile(os.path.join(folder, "map.pgm")):
            pgm = os.path.join(folder, "map.pgm")
            yaml = os.path.join(folder, "map.yaml")
        else:  # 旧版平铺 <name>.pgm/.yaml 兜底
            pgm = f"{maps_dir}/{map_name}.pgm"
            yaml = f"{maps_dir}/{map_name}.yaml"
        self._pub_map_file.publish(String(data=pgm))
        self._pub_map_yaml.publish(String(data=yaml))

    def _publish_map_from_config(self):
        """启动时按 lightning yaml 的 map_path 补发一次地图路径(见 __init__ 注释)"""
        try:
            map_dir = ""
            with open(LIGHTNING_YAML) as f:
                for line in f:
                    if line.strip().startswith("map_path:"):
                        map_dir = line.split("map_path:", 1)[1].strip().strip("'\"")
                        break
            map_dir = map_dir.rstrip("/")
            map_name = os.path.basename(map_dir)
            if not (map_name and os.path.isfile(os.path.join(map_dir, "map.pgm"))):
                self.get_logger().info(f"启动补发地图跳过: yaml 无有效 map_path ({map_dir or '未配置'})")
                return
            self._publish_map_files(map_name, os.path.dirname(map_dir))
            self.get_logger().info(f"启动补发地图路径: {map_name}")
        except Exception as e:
            self.get_logger().info(f"启动补发地图路径失败: {e}")

    def _publish_initialpose(self, x, y, theta):
        pose = PoseWithCovarianceStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.pose.position.x = float(x)
        pose.pose.pose.position.y = float(y)
        pose.pose.pose.orientation.z = math.sin(theta / 2.0)
        pose.pose.pose.orientation.w = math.cos(theta / 2.0)
        pose.pose.covariance[0] = 0.25   # x 方差
        pose.pose.covariance[7] = 0.25   # y 方差
        pose.pose.covariance[35] = 0.1   # yaw 方差
        self._pub_initialpose.publish(pose)

    def _loc_alive(self):
        """run_loc_online 是否有存活进程 (排除僵尸, 防误判)

        直扫 /proc 而不是 `pgrep -f` + `ps -o stat=`: 本函数挂在 5s 守护定时器上,
        空转态也每 5s 调一次, 而每次 fork/exec 两个进程在车机上要 10~25ms(约
        0.2~0.5% 一颗核), 还平白每 5s 在系统里塞两个短命进程。
        匹配语义与 `pgrep -f` 对齐 —— 它读的也是 /proc/<pid>/cmdline 的 argv 拼接串。
        僵尸 cmdline 为空、本就命中不了, 保留 stat 的 'Z' 判断只是双保险。
        """
        try:
            for pid in os.listdir("/proc"):
                if not pid.isdigit():
                    continue
                try:
                    with open(f"/proc/{pid}/cmdline", "rb") as f:
                        cmdline = f.read().replace(b"\0", b" ")
                    if b"run_loc_online" not in cmdline:
                        continue
                    with open(f"/proc/{pid}/stat") as f:
                        raw = f.read()
                    # stat 是 "pid (comm) state ...": comm 里可能有空格/括号, 故取
                    # 最后一个 ')' 之后的那个字符(state) —— 状态之后的字段不含 ')'
                    if raw[raw.rindex(")") + 2] != "Z":
                        return True
                except (OSError, ValueError, IndexError):
                    # 进程在两次读之间退出(OSError), 或 stat 内容异常 —— 跳过该 pid
                    continue
        except OSError:
            pass
        return False

    def _yaml_map_name(self):
        """读 lightning yaml 当前 map_path 的地图名 (守护拉起后跟踪加载的地图)"""
        try:
            with open(LIGHTNING_YAML) as f:
                for line in f:
                    s = line.strip()
                    if s.startswith("map_path:"):
                        p = s.split(":", 1)[1].strip().strip('"').strip("'")
                        return os.path.basename(p.rstrip("/\\")) or None
        except Exception:
            pass
        return None

    def _guard_loc(self):
        """定位进程守护: run_loc_online 意外退出 → 自动拉起

        根治"lightning 运行中死了没人管, 定位一直失败"。
        - 建图态(MODE_MAPPING)不动: 0x1301 让位杀的 run_loc_online 不会被抢拉起
        - 0x1406 用户主动停止后 _guard_suppress=True 不再拉起, 直到下次 0x1405 恢复
        """
        try:
            if self._guard_suppress:
                return
            if state.get_mode(self) == state.MODE_MAPPING:
                return
            if time.monotonic() - self._guard_last_launch < 10.0:
                return  # 防抖: 进程秒退时避免每 5s 狂拉
            # 与 0x1405 的"杀旧起新"互斥: 否则 kill 后的 0.5s 空窗会被守护判定为已退出而重复拉起
            with self._loc_proc_lock:
                if self._loc_alive():
                    return
                self.get_logger().info("run_loc_online 未运行(非建图态), 守护自动拉起 lightning")
                self._launch_locate()
                self._running_map = self._yaml_map_name()   # 守护拉起加载 yaml 当前地图
                self._guard_last_launch = time.monotonic()
        except Exception as e:
            self.get_logger().info(f"定位守护异常: {e}")

    def _launch_locate(self):
        # lightning 输出重定向到日志文件, 便于 NDT 匹配失败时诊断 (原 DEVNULL 无法排查)。
        # 目录缺失/无权限都退回 DEVNULL: 定位是常驻守护, 不能因为写不了日志就不拉起
        # (paths.log_path 负责把 logs/ 先建出来)。
        try:
            log_file = open(paths.log_path("run_loc_online.log"), "a")
        except Exception:
            log_file = subprocess.DEVNULL
        subprocess.Popen(
            ["ros2", "run", "lightning", "run_loc_online", "--config", LIGHTNING_YAML],
            start_new_session=True,
            stdout=log_file, stderr=log_file)
        if log_file is not subprocess.DEVNULL:
            log_file.close()  # 子进程已继承 fd, 父进程立即关闭避免句柄泄漏

    def _wait_initialpose_subscriber(self, timeout=10.0):
        """等待 /initialpose 出现订阅者 (run_loc_online 启动需 2~3s)

        Popen 异步启动进程后立即发布 initialpose 会因订阅未建立而丢失,
        run_loc_online 将永远等不到初始位姿 → 不初始化 → 不发布 confidence。
        """
        start = time.time()
        while time.time() - start < timeout:
            if self._pub_initialpose.get_subscription_count() > 0:
                self.get_logger().info(
                    f"/initialpose 订阅者已出现, 等待 {time.time()-start:.1f}s")
                return True
            time.sleep(0.5)
        self.get_logger().info(
            f"/initialpose 订阅者未出现, {int(timeout)}s 超时, 仍尝试发布")
        return False

    def _publish_initialpose_with_retry(self, x, y, theta, timeout=10.0, fresh_launch=False):
        """启动 run_loc_online 后发布初始位姿: 等待订阅者 + 重复发布, 防消息丢失

        fresh_launch=True: 刚 kill+重启过 run_loc_online。被 pkill 的旧进程订阅在
        DDS 发现表里仍可能存活 1~2s(残留), 立即轮询会误判"订阅者已出现"提前发布,
        而新进程还没建订阅 → initialpose 全丢 (2026-09-06 12:08 现场事故)。
        先固定等待 _FRESH_LAUNCH_GRACE, 让新进程完成订阅后再发布。
        """
        if fresh_launch:
            time.sleep(_FRESH_LAUNCH_GRACE)
        self._wait_initialpose_subscriber(timeout)
        time.sleep(0.5)  # 订阅建立后稍等, 确保消息能被接收
        self._publish_initialpose(x, y, theta)
        # volatile QoS 消息可能因时序仍丢失, 保险起见重复发布几次
        for i in range(3):
            time.sleep(0.5)
            self._publish_initialpose(x, y, theta)
            self.get_logger().info(f"initialpose 重复发布 #{i+1}")

    def _confirm_lightning(self, goal_handle, timeout=15.0):
        """初始位姿后等待 judge_only 收敛(confidence≥1.8), 再发 /lightning/confirm_init

        lightning 收到 /initialpose 只进入 judge_only(不发 TF map→base_link),
        必须再收 /lightning/confirm_init 才会正式初始化并广播 TF → odom_offset 才能发 /odom_base。
        ConfirmInit 会用当前 NDT 匹配位姿初始化; 收敛超时则不确认(位姿可能标错, 留给上层处理)。
        """
        self._fb(goal_handle, "running", "等待定位收敛")
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if self._last_conf_time > 0 and \
                    time.monotonic() - self._last_conf_time <= 5.0 and \
                    self._last_conf >= self._min_init_conf:
                self._fb(goal_handle, "running", "定位收敛", f"confidence={self._last_conf:.2f}")
                for i in range(3):
                    self._pub_confirm_init.publish(Empty())
                    self.get_logger().info(f"confirm_init 发布 #{i+1}")
                    time.sleep(0.3)
                return True
            time.sleep(0.5)
        self.get_logger().info(
            f"等待定位收敛超时({int(timeout)}s), last_conf={self._last_conf:.2f}, 未发送 confirm_init")
        return False

    # ---- 执行 ----
    def _execute(self, goal_handle):
        req = self._parse_goal(goal_handle)
        cmd_id = str(req.get("cmd_id", ""))
        map_name = str(req.get("map_name", "map") or "map")
        target = req.get("target", {}) or {}
        self.get_logger().info(
            f"收到定位指令: cmd_id={cmd_id} map_name={map_name} "
            f"target=({target.get('x', 0)}, {target.get('y', 0)}, {target.get('theta', 0)})")

        try:
            map_path = str(req.get("map_path", "") or "")
            # 建图/导航/区域作业中禁止重定位/切图 (会改 map_path / 杀 lightning 打断建图或作业)
            if cmd_id in (CMD_LOC_START, CMD_LOC_SWITCH, CMD_LOC_REPUBLISH) and \
                    state.get_mode(self) in (state.MODE_MAPPING, state.MODE_NAVIGATION,
                                             state.MODE_REGION):
                goal_handle.abort()
                return self._err("建图/导航/作业中不能重定位/切换地图")
            with state.command_lock() as locked:
                if not locked:
                    goal_handle.abort()
                    return self._err(state.LOCK_BUSY_MSG)
                if cmd_id == CMD_LOC_SWITCH:
                    self._fb(goal_handle, "running", "切换地图", map_name)
                    self._publish_map_files(map_name, map_path)
                    self._update_lightning_map_path(map_name, map_path)
                    goal_handle.succeed()
                    return self._ok(f"地图切换: {map_name}")

                if cmd_id == CMD_LOC_START:
                    x = float(target.get("x", 0)); y = float(target.get("y", 0))
                    theta = float(target.get("theta", 0))
                    # 复用优化: 进程存活 + 地图未变 → 不重启, 直接重发初始位姿
                    # (lightning 只在启动时加载 yaml map_path, 换地图必须重启才能生效;
                    #  同图重定位每次都冷启动(20~40s)且冷启动阶段最易 NDT 发散)
                    self._fb(goal_handle, "running", "检查定位进程")
                    need_restart = not self._loc_alive() or (self._running_map != map_name)
                    fresh_launch = False
                    if need_restart:
                        self._fb(goal_handle, "running", "停止旧定位进程")
                        # 杀旧起新全程持锁: 与守护互斥, 防止 kill→launch 空窗被守护插进来双起
                        with self._loc_proc_lock:
                            proc.pkill_f("run_loc_online")   # 只杀定位进程, 不误伤建图 run_slam_online
                            time.sleep(0.5)
                            # 清掉旧实例残留的置信度, 防止误确认
                            self._last_conf = 0.0
                            self._last_conf_time = 0.0
                            self._fb(goal_handle, "running", "更新 lightning 地图路径", map_name)
                            self._update_lightning_map_path(map_name, map_path)
                            self._fb(goal_handle, "running", "启动 run_loc_online")
                            self._launch_locate()
                            self._running_map = map_name
                        fresh_launch = True
                    else:
                        self._fb(goal_handle, "running", "复用运行中的 run_loc_online", f"map={map_name}")
                        self._last_conf = 0.0
                        self._last_conf_time = 0.0
                    self._fb(goal_handle, "running", "发布初始位姿", f"({x:.2f}, {y:.2f}, {theta:.2f})")
                    # 等待 run_loc_online 订阅 /initialpose 后再发布, 防止初始位姿消息丢失
                    self._publish_initialpose_with_retry(x, y, theta, fresh_launch=fresh_launch)
                    # judge_only 收敛后发 confirm_init, 解除只判断模式 → 正式定位并广播 TF
                    self._confirm_lightning(goal_handle)
                    self._guard_suppress = False   # 定位指令恢复守护(进程意外退出时自动拉起)
                    goal_handle.succeed()
                    return self._ok(f"重定位已启动: map={map_name}")

                if cmd_id == CMD_LOC_REPUBLISH:
                    # 补发初始位姿 (不重启定位进程): 后端未收到置信度时自动触发, 防 initialpose 丢失
                    x = float(target.get("x", 0)); y = float(target.get("y", 0))
                    theta = float(target.get("theta", 0))
                    fresh_launch = False
                    # 判定+拉起一并持锁: 与守护互斥, 否则守护同时判定"未运行"会双起
                    with self._loc_proc_lock:
                        if not self._loc_alive():
                            # 进程已退出(崩溃/被误杀): 补发前先按当前地图拉起, 否则 initialpose 无人接收
                            self._fb(goal_handle, "running", "定位进程已退出, 重新拉起", map_name)
                            self._update_lightning_map_path(map_name, map_path)
                            self._launch_locate()
                            self._running_map = map_name
                            fresh_launch = True
                    self._fb(goal_handle, "running", "补发初始位姿", f"({x:.2f}, {y:.2f}, {theta:.2f})")
                    self._publish_initialpose_with_retry(x, y, theta, fresh_launch=fresh_launch)
                    # 重新进入 judge_only 后同样需要 confirm_init 才会发 TF
                    self._confirm_lightning(goal_handle)
                    goal_handle.succeed()
                    return self._ok("已补发初始位姿")

                if cmd_id == CMD_LOC_CANCEL:
                    # 会话式模型: 取消/结束定位 → 关闭 run_loc_online
                    # (只杀 run_loc_online, 不误伤建图的 run_slam_online)
                    self._fb(goal_handle, "running", "停止定位进程")
                    # 先置抑制再杀并全程持锁: 否则 pkill 与置位之间守护会判定"未运行"抢拉起,
                    # 用户已取消定位却仍有 lightning 残留(白烧 CPU + 干扰后续 0x1405)
                    self._guard_suppress = True    # 用户主动停止: 守护不再自动拉起, 下次 0x1405 恢复
                    with self._loc_proc_lock:
                        proc.pkill_f("run_loc_online")
                    self._running_map = None
                    goal_handle.succeed()
                    return self._ok("已停止定位进程")

                goal_handle.abort()
                return self._err(f"未知 cmd_id: {cmd_id}")
        except Exception as e:
            self.get_logger().info(f"定位指令执行异常: {e}")
            goal_handle.abort()
            return self._err(str(e))


def main(args=None):
    ActionNodeBase.run_server(LocServer, args=args)


if __name__ == "__main__":
    main()
