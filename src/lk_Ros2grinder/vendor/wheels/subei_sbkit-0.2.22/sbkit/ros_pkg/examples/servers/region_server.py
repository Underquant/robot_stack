"""区域作业 Action Server — /region_cmd_group (框选→方案→自动作业→续打→避障)

协议 (对齐 app region.py / mapPath.py / resume.py + 主控资料 4.5/4.8/4.9/4.10/4.11):
  Goal.req_msg JSON:
    {"cmd_id":"0x1501","frame_id":"map","points":[[x,y,z],...]}    发布框选作业区域
    {"cmd_id":"0x1502","variant":0~23,"edge_sweep":true}           切换路径方案
    {"cmd_id":"0x1503","timeout":7200,"seg_from":0,"seg_to":-1}  开始自动作业(区域+方案就绪, 置信度≥80)
                                                                  seg_from/seg_to = 段范围(0-based,
                                                                  seg_to<0 = 到末尾; 都不带 = 不限)
    {"cmd_id":"0x1504"}                                            停止作业
    {"cmd_id":"0x1505","timeout":7200}                             断点续打(/resume_path → /global_path + start)
    {"cmd_id":"0x1506"}                                            清除续打进度(删 ~/map/progress.json)
    {"cmd_id":"0x1507","working_width":0.12,"robot_width":0.12}    设置作业参数
    {"cmd_id":"0x1508","mode":"stop"|"off"}                        设置停障开关(开/关)
  Feedback JSON: {"progress":0~100,"stage":"..","obstacle_detected":false,"obstacle_distance":0.0,
                  "segment_progress":"3/12 已完成 25%","full_path_pts":N}
  Result   JSON: {"status":"success","progress":100,"msg":"作业完成"}  成功
                 {"status":"error","progress":N,"msg":".."}  失败

执行 (对齐 master_panel):
  start : 置信度≥80 门槛 → mode=auto → confirm_init → cmd=start → 循环解析 /segment_progress 直到 100%
  stop  : cmd=stop → mode=manual → 回 idle
  resume: 订阅 /resume_path(TRANSIENT_LOCAL) 缓存 → 组装 Path 发 /global_path → cmd=start
  0x1501/0x1502/0x1507/0x1508 为配置类指令, 立即执行完成
  进度: 段进度文本 "N/M 已完成 P%" → progress=P; 100% 判定完成

用法: ros2 run robot_actions region_server
"""
import json
import os
import re
import threading
import time

from std_msgs.msg import Bool, Empty, Float32, Int16, Int32, String
from nav_msgs.msg import Path
from geometry_msgs.msg import Point32, PolygonStamped
from visualization_msgs.msg import Marker

from interface_package.action import CommonInterface

from .. import state
from ..base import ActionNodeBase, conf_to_percent
# warn/error 走 sb_ros_log 固定调用点 (Cython .so 下同函数 info→warn 会抛 ValueError)
from sb_ros_log.log import log_warn, log_error
from ..protocol import (
    CMD_REGION_ABORT, CMD_REGION_CLEAR_RESUME, CMD_REGION_OBSTACLE, CMD_REGION_PARAMS,
    CMD_REGION_PUBLISH, CMD_REGION_RESUME, CMD_REGION_START,
    CMD_REGION_STOP, CMD_REGION_VARIANT, LATCHED_QOS, SERVER_REGION,
    TOPIC_CONFIDENCE, TOPIC_CONFIRM_INIT, TOPIC_EDGE_SWEEP,
    TOPIC_EXEC_STATE,
    TOPIC_FULL_PATH, TOPIC_GLOBAL_PATH, TOPIC_JOB_SEG_RANGE, TOPIC_MASTER_CMD,
    TOPIC_OBSTACLE_MODE, TOPIC_OBSTACLE_STATUS, TOPIC_PATH_VARIANT,
    TOPIC_RESUME_PATH, TOPIC_ROBOT_WIDTH,
    TOPIC_SEGMENT_PROGRESS, TOPIC_SELECTED_REGION, TOPIC_SERVO_MODE,
    TOPIC_VFD_STATUS, TOPIC_WORKING_WIDTH, TOPIC_WORK_SPEED,
    TOPIC_WORK_TURN_SPEED, VFD_ON_LEAD_SEC,
)

_MAX_JOB_SEC = 7200.0   # 自动作业最长执行时间 (默认 2h, 可用 timeout 覆盖)
_LOOP_SEC = 0.2         # 进度循环周期
# 段范围(/job_seg_range)与 start 之间的让位时间: 两条都是单向话题, segment_planner 收到
# start 那一拍就会按 current_seg_idx 补发当前段, 范围报文必须**先被它处理完**才发 start,
# 否则范围要等下一拍才生效而第一段已经发出去了(实测本机同进程先后 publish 的时延 <5ms)
_SEG_RANGE_LEAD_SEC = 0.05
_MIN_CONF_PERCENT = 80  # 开始作业置信度门槛
_RESUME_PROGRESS_FILE = os.path.expanduser("~/map/progress.json")


def _parse_segment_progress(text: str):
    """解析段进度文本 → (segment, total, percent), 解析失败返回 None

    协议格式: "3/12 已完成 25%" / "0/12 已完成 0%" (见 protocol.TOPIC_SEGMENT_PROGRESS)。
    另兼容两种旧文本, 避免车机跑的是旧版 segment_planner / 主控时进度恒为 0:
      "段 3 / 12"  — 无百分比, 按 已/总 折算;
      "已完成 25%" — 只有百分比。
    """
    if not text:
        return None
    m = re.search(r"(\d+)\s*/\s*(\d+)\s*已完成\s*(\d+)\s*%", text)
    if m:
        return int(m.group(1)), int(m.group(2)), int(m.group(3))
    m = re.search(r"已完成\s*(\d+)\s*%", text)
    if m:
        return None, None, int(m.group(1))
    m = re.search(r"段\s*(\d+)\s*/\s*(\d+)", text)
    if m:
        cur, total = int(m.group(1)), int(m.group(2))
        return cur, total, min(100, int(cur * 100 / total)) if total > 0 else 0
    return None


def _parse_seg_range(req: dict):
    """解析 0x1503 的段范围入参 → (seg_from, seg_to, err)

    段号是**绝对 0-based**(与 /segment_labels 的段标签同口径, 见 TOPIC_JOB_SEG_RANGE)。
    seg_from 缺省(未带) = 整条路径从头; seg_to = -1 或缺省 = 一路到末尾。
    两者都不带 = 不限范围(与加本功能之前的行为完全一致)。
    """
    if "seg_from" not in req and "seg_to" not in req:
        return None, None, None
    try:
        seg_from = int(req.get("seg_from", 0))
        seg_to = int(req.get("seg_to", -1))
    except (TypeError, ValueError):
        return None, None, "段范围必须是整数"
    if seg_from < 0:
        return None, None, "起始段不能小于 0"
    if seg_to >= 0 and seg_to < seg_from:
        return None, None, f"结束段({seg_to})不能小于起始段({seg_from})"
    return seg_from, seg_to, None


class RegionServer(ActionNodeBase):
    node_name = "region_server"
    server_name = SERVER_REGION

    def __init__(self):
        super().__init__()
        state.bind(self)
        # 发布器
        self._pub_region = self.create_publisher(PolygonStamped, TOPIC_SELECTED_REGION, 10)
        self._pub_variant = self.create_publisher(Int32, TOPIC_PATH_VARIANT, 10)
        self._pub_edge = self.create_publisher(Bool, TOPIC_EDGE_SWEEP, 10)
        self._pub_working = self.create_publisher(Float32, TOPIC_WORKING_WIDTH, 10)
        self._pub_robot_w = self.create_publisher(Float32, TOPIC_ROBOT_WIDTH, 10)
        self._pub_work_speed = self.create_publisher(Float32, TOPIC_WORK_SPEED, 10)
        self._pub_work_turn = self.create_publisher(Float32, TOPIC_WORK_TURN_SPEED, 10)
        self._pub_obstacle = self.create_publisher(String, TOPIC_OBSTACLE_MODE, 10)
        self._pub_mode = self.create_publisher(String, TOPIC_SERVO_MODE, 10)
        self._pub_cmd = self.create_publisher(String, TOPIC_MASTER_CMD, 10)
        # 磨盘开关(1=开 0=关): 作业起止联动用, 见 _set_vfd
        self._pub_vfd = self.create_publisher(Int16, TOPIC_VFD_STATUS, 10)
        # 磨盘当前是否在开 —— 开关没有回读, 由 _set_vfd 单点维护(唯一事实来源=最后下发值)
        self._vfd_on = False
        # "磨盘是被停障关掉的、障碍解除后要恢复": 任何一次显式开关都会作废它(见 _set_vfd)
        self._vfd_paused_by_obstacle = False
        # 本次作业的段范围(第 N 段 ~ 第 M 段), 必须在 cmd=start 之前发, 见 _start_job
        self._pub_seg_range = self.create_publisher(String, TOPIC_JOB_SEG_RANGE, 10)
        self._pub_path = self.create_publisher(Path, TOPIC_GLOBAL_PATH, 10)
        self._pub_confirm = self.create_publisher(Empty, TOPIC_CONFIRM_INIT, 10)
        # 订阅器
        # 注意: **不要订阅 /odom_base**。它 200 Hz(odom_offset 的 0.005s 定时器), 订阅
        # 本身要烧一点 CPU, 而区域作业只需要段进度文本, 位姿一概不用 —— 原来是订阅了
        # 写进 _robot 再从没读过。要加位姿需求请先想清楚频率。
        #
        # 量级更正(2026-09-19, 90 车机空闲态 10s /proc 差分): 订阅的边际成本约 2.5% 核
        # (segment_planner 3.1% 含它自己的 10Hz 定时器, 不订阅 /odom_base 的 region_server
        # 0.5%), **不是** 早先记的 0.6~0.65 核 —— 前一条注释里的数字应是当时把订阅方的
        # 全部工作量(规划/进度回路)都算到了订阅头上(nav_server 今天实测同为 0.5%)。
        # 结论不变: 用不到就不要订; 但别为省 2.5% 去改协议或加节流话题。
        self._lock = threading.Lock()
        self._conf = 0.0
        self._segment_progress = ""
        self._resume_path = None      # nav_msgs/Path 缓存 (续打)
        self._full_path_pts = 0
        self._obstacle = (False, 0.0)  # 执行端 /obstacle_status: (detected, distance)
        self.create_subscription(Float32, TOPIC_CONFIDENCE, self._conf_cb, 10)
        self.create_subscription(String, TOPIC_SEGMENT_PROGRESS, self._seg_progress_cb, 10)
        # /resume_path 为 TRANSIENT_LOCAL (主控资料 4.11), 跨连接保留 —— 见 protocol.LATCHED_QOS
        self.create_subscription(Path, TOPIC_RESUME_PATH, self._resume_cb, LATCHED_QOS)
        self.create_subscription(Marker, TOPIC_FULL_PATH, self._full_path_cb, 10)
        # 执行端停障时只是零速、不发给任何人 → 作业中 App 只看到机器人不动。
        # 订阅 /obstacle_status 把它透传进 feedback。
        self.create_subscription(String, TOPIC_OBSTACLE_STATUS, self._obstacle_cb, 10)
        # 执行端作业态: 停止指令是单向话题, 丢包就停不下来 —— 靠它确认(见 base._send_stop_confirmed)
        self.create_subscription(String, TOPIC_EXEC_STATE, self._exec_state_cb, 10)

    def _cancel_cb(self, goal_handle):
        # 停止指令是单向话题, 丢包时调用方完全无感 —— 公共骨架用确认版重发并置回 idle
        # (见 base._cancel_cleanup); 取消接口给不出同步回执, 未确认只记日志。
        # 关磨盘是 region 专有收尾, 见 _cancel_hook。
        self._cancel_cleanup("作业")
        return super()._cancel_cb(goal_handle)

    def _cancel_hook(self):
        """取消时先关磨盘, 并把停障复位回开

        取消后不一定还有 _watch_job 兜底: 取消请求可能落在启动让位期(那时还没进
        _watch_job)或落在没有作业会话的指令上, 而 _watch_job 的取消分支只有在它
        自己轮询到 is_cancel_requested 时才会跑。磨盘必须在这里就关, 否则正在转的
        磨盘会一直空转到用户手动关 —— 与其余收尾分支同口径(见 _finish_job)。
        停障复位同理: 走不到 _finish_job 的取消路径也必须复位(见 _reset_obstacle_mode)。
        """
        self._set_vfd(False)
        self._reset_obstacle_mode()

    # ---- 订阅/状态 (_conf_cb / _obstacle_status / _send_stop 与 nav_server 逐字相同,
    #      已提到 ActionNodeBase; _obstacle_cb 在本类被覆写, 加了停障联动磨盘) ----
    def _obstacle_cb(self, msg):
        """停障联动磨盘: 停障 → 磨盘随停; 障碍解除 → 磨盘恢复原来的转速

        基类只把 (detected, distance) 缓存进 feedback(执行端停障只是零速, 不写这里 App 就
        只看到一个不动的机器人), 这里在它之上加磨盘联动。

        **为什么放车机侧**: 磨盘开关(0x4013)在作业期本来就只有本节点在写(见 _set_vfd),
        转速(0x4012)由 App 在开始作业前写好; 停障只关开关、不碰 0x4012, 解除时重发开关=1
        → 变频器按残留设定值转, 天然就是"原来的转速", 不必任何一方再知道 rpm。

        两道闸挡住"磨盘开着停在原地":
          * 只恢复"被停障关掉的那一次"(_vfd_paused_by_obstacle) —— 用户/收尾主动关的磨盘
            不会被停障解除重新开起来;
          * _set_vfd 的任意一次显式开关都作废该意图, 所以作业收尾(_finish_job / _cancel_hook
            关磨盘)之后再解除停障, 磨盘不会重新转起来。
        """
        super()._obstacle_cb(msg)
        detected, _distance = self._obstacle_status()
        if detected:
            if self._vfd_on:
                self._set_vfd(False)
                self._vfd_paused_by_obstacle = True
                log_warn(self, "停障: 磨盘随停（障碍解除后自动恢复原转速）")
            return
        if self._vfd_paused_by_obstacle:
            self._set_vfd(True)
            log_warn(self, "停障解除: 磨盘恢复")

    def _seg_progress_cb(self, msg):
        with self._lock:
            self._segment_progress = msg.data

    def _resume_cb(self, msg):
        with self._lock:
            self._resume_path = msg

    def _full_path_cb(self, msg):
        with self._lock:
            self._full_path_pts = len(msg.points) if hasattr(msg, "points") else 0

    def _snapshot(self):
        with self._lock:
            return (self._conf, self._segment_progress,
                    self._resume_path, self._full_path_pts)

    # ---- 指令发布 ----
    def _publish_region(self, points, frame_id="map"):
        """发布框选作业区域 → /selected_region (PolygonStamped, 对齐 region.py)"""
        poly = PolygonStamped()
        poly.header.frame_id = frame_id
        poly.header.stamp = self.get_clock().now().to_msg()
        for p in points:
            pt = Point32()
            pt.x = float(p[0]); pt.y = float(p[1])
            pt.z = float(p[2]) if len(p) >= 3 else 0.0
            poly.polygon.points.append(pt)
        self._pub_region.publish(poly)

    def _set_variant(self, variant, edge_sweep=None):
        """切换路径方案 → /path_variant(+/edge_sweep)"""
        self._pub_variant.publish(Int32(data=int(variant) % 24))
        if edge_sweep is not None:
            self._pub_edge.publish(Bool(data=bool(edge_sweep)))

    def _set_vfd(self, on: bool):
        """磨盘变频器开关: /vfd/status(Int16, 1=启动 0=停止) → 底盘节点写 Modbus 0x4013

        作业与磨盘的联动: **开始前开、结束前关**。
        - 开: 车动之前磨盘必须已经转起来, 否则路径开头一小段漏磨(VFD_ON_LEAD_SEC 让位)。
          0x1503(区域作业, 见 _start_job)与 0x1505(续打, 见 _start_resume)都在**受理
          "开始"那一拍**就开 —— 一开始作业就启动, 不等车走到作业段起点(那样等走到
          起点才转起来, 开头一段已经漏磨了);
        - 关: 车停之后磨盘若还空转, 会在原地把地面磨出坑/烧盘, 所以所有"作业收尾"分支
          都要关, 且要**先关磨盘再宣告结束**(见 _watch_job 各退出分支)。
        - 停障: 作业期间执行端停障也要随停磨盘(见 _obstacle_cb) —— 车停着而磨盘还在原地
          转, 正是上面"关"那条要避免的后果; 障碍解除后只重发开关=1 就回到原转速, 因为
          0x4012 的转速设定(App 在开始作业前写好)全程没被动过。
        幂等: 收尾有多条分支会走到这里(0x1504/0x1509 与 _watch_job 的外部停止分支会重叠),
        重复写同一寄存器值无副作用, 不做去重以免掩盖"硬件实际状态未知"这一事实
        (开关没有回读, 唯一事实来源就是最后一次下发值)。
        """
        self._pub_vfd.publish(Int16(data=1 if on else 0))
        # 开关没有回读, 下发这一拍就当作硬件的实际状态 —— 供 _obstacle_cb 判断"有没有磨盘要关"
        self._vfd_on = bool(on)
        # 任何一次显式开关都作废"停障暂停、待恢复"的意图: 收尾关磨盘(_finish_job/_cancel_hook)
        # 之后再解除停障就不该把磨盘重新开起来(作业已结束, 车不再动, 开起来就是空转烧盘)。
        # _obstacle_cb 里关磨盘后会把该标记重新置 True。
        self._vfd_paused_by_obstacle = False

    def _open_vfd_for_job(self):
        """作业起点开磨盘: 正处于停障时**不开**, 改记"障碍解除后要开"(见 _obstacle_cb)

        与 _start_job 里"先查 stop 再开磨盘"同一理由: 不在"车已经停了"的情况下把磨盘打开
        空转。这里多一层 —— 若只跳过开启而不记待恢复意图, 障碍解除时 _obstacle_cb 的下降沿
        找不到"被我关掉的磨盘", 这一段作业就从头到尾都不会有磨盘(整段漏磨)。
        """
        if self._obstacle_status()[0]:
            self._vfd_paused_by_obstacle = True
            log_warn(self, "开始作业时正处于停障，暂不开磨盘（障碍解除后自动开启）")
            return
        self._set_vfd(True)

    def _reset_obstacle_mode(self):
        """作业收尾把停障复位回「开」(stop) —— 每次作业默认开

        现场确实需要临时关停障(误检频繁时), 但「关」是本次作业的临时手段, 不该跨作业
        存活: 上一次关掉后忘了打开, 下一次作业整场不判障, 属于静默失效的安全隐患。
        故所有作业收尾分支(_finish_job / _cancel_hook)都复位回 stop, 执行端下一次收到
        0x1503 就是"停障开"。

        执行端收到后只改内存值并立刻回执一条 /obstacle_status(带 obstacle_mode), 后端
        与 App 由那条回执同步(见后端 ros_twist 的障碍回执回调) ——
        所以这里不必、也无法直接改后端状态。重复发 stop 无副作用(执行端只在变化时打印,
        但每次都回执一条状态)。
        """
        self._pub_obstacle.publish(String(data="stop"))

    def _start_job(self, seg_from=None, seg_to=None):
        """开始自动作业: 开磨盘 → auto 模式 → confirm_init → 段范围(仅显式时) → start

        **磨盘在受理这一拍就开**(见 _set_vfd): 一开始作业就启动, 不等车走到作业段
        起点 —— 走到起点才开的话, 起步/进段那一段是没磨到的。让位 VFD_ON_LEAD_SEC
        后才发车(与 _start_resume 同口径)。收尾关磨盘仍在 _finish_job。

        seg_from/seg_to = App「确定开始」对话框选的段范围(绝对 0-based, seg_to<0 表示
        到末尾)。**不带段范围时一条都不发**: 这条报文语义是"改起始段", 不发才是"按
        current_seg_idx 断点继续"(详见下方 publish 处注释)。带范围时必须在 start
        **之前**发: segment_planner 收到 start 那一拍就会按 current_seg_idx 补发当前段,
        范围晚到就来不及了, 详见 _SEG_RANGE_LEAD_SEC。

        返回 True = 已发车; False = 期间被 0x1504 停止截胡, 没发车(调用方照常进
        _watch_job, 由它走"外部停止"收尾)。
        """
        # 0x1504 停止(安全动作, 不参与指令锁竞争)可能在调用方取到指令锁之后插进来。
        # 此时若照发 /mode=auto + start, 会把刚落下的停止整个顶掉 —— 车在"已停止"之后
        # 自己走起来。直接退出, 由调用方紧接着的 _watch_job 收尾并回"作业已停止"。
        if state.get_mode(self) != state.MODE_REGION:
            log_warn(self, "开始作业时已被停止，放弃启动")
            return False
        # 先开磨盘再发车(让位见 VFD_ON_LEAD_SEC); 开之前的那次 stop 检查在上面, 是为了
        # 不在"已经停了"的情况下把磨盘打开空转 —— 当前正处于停障时同理, 见 _open_vfd_for_job
        self._open_vfd_for_job()
        time.sleep(VFD_ON_LEAD_SEC)
        # 让位期间也可能被停止截胡: 磨盘已开, 此处必须再查一次 —— 否则会照发 start,
        # 把停止顶掉(磨盘由紧接着的 _watch_job 外部停止分支关掉)
        if state.get_mode(self) != state.MODE_REGION:
            log_warn(self, "开磨盘让位期间已被停止，放弃启动")
            return False
        self._pub_mode.publish(String(data="auto"))
        self._pub_confirm.publish(Empty())
        # 只在**显式**指定了段范围时才发 /job_seg_range。segment_planner 的 from 语义是
        # "把起始段改成第 N 段"(见 _apply_seg_range), 而"继续作业"走的也是 0x1503 却不带
        # seg_from —— 原先补成 from=0 就变成"继续时把起点改回第 0 段", 还会规划一条进段
        # 把车从断点处送回路径起点(2026-09-24 现场: "起始段 3 → 0" + "进段已规划 69.26m",
        # 车倒回 56m, 作业覆盖率停在 65%)。
        # 不发才是"按断点继续": segment_planner 收到 start 那一拍会用自己的 current_seg_idx
        # 补发当前段; 新路径开始时它已把该值置 0(见 _apply_planned_points), 无需这条报文。
        if seg_from is not None or seg_to is not None:
            self._pub_seg_range.publish(String(data=json.dumps(
                {"from": 0 if seg_from is None else int(seg_from),
                 "to": int(-1 if seg_to is None else seg_to)})))
            time.sleep(_SEG_RANGE_LEAD_SEC)
        self._pub_cmd.publish(String(data="start"))
        return True

    def _start_resume(self):
        """续打: 校验缓存 → 开磨盘 → auto 模式 → /global_path → start (对齐主控资料 4.11)"""
        # 先校验再开磨盘: 没有可续的路径就直接返回, 否则磨盘被打开而车不动 —— 空转
        # (正处于停障时同样不开, 见 _open_vfd_for_job)
        resume = self._snapshot()[2]
        if resume is None or not resume.poses:
            return False
        self._open_vfd_for_job()
        time.sleep(VFD_ON_LEAD_SEC)
        if state.get_mode(self) != state.MODE_REGION:
            log_warn(self, "开磨盘让位期间续打已被停止，放弃启动")
            return False
        self._pub_mode.publish(String(data="auto"))
        path = Path()
        path.header.frame_id = resume.header.frame_id or "map"
        path.header.stamp = self.get_clock().now().to_msg()
        path.poses = list(resume.poses)
        self._pub_path.publish(path)
        self._pub_cmd.publish(String(data="start"))
        return True

    def _clear_resume(self):
        """清除续打进度: 删 ~/map/progress.json (对齐主控资料 4.11)"""
        try:
            if os.path.exists(_RESUME_PROGRESS_FILE):
                os.remove(_RESUME_PROGRESS_FILE)
        except Exception as e:
            log_warn(self, f"清除续打文件失败: {e}")
        with self._lock:
            self._resume_path = None

    # ---- 反馈 ----
    def _pub_fb(self, goal_handle, progress, stage="running",
                obstacle_detected=False, obstacle_distance=0.0, seg_text="", full_pts=0):
        goal_handle.publish_feedback(CommonInterface.Feedback(feedback_msg=json.dumps(
            {"progress": progress, "stage": stage,
             "obstacle_detected": obstacle_detected, "obstacle_distance": obstacle_distance,
             "segment_progress": seg_text, "full_path_pts": full_pts},
            ensure_ascii=False)))

    def _finish_job(self, goal_handle, msg, *, success=True, canceled=False,
                    set_idle=True, require_confirm=False):
        """作业收尾统一出口: **先关磨盘 → 再停执行端(并确认送达) → 模式回 idle → 宣告结束**

        为什么必须收敛到一处: 磨盘联动铁律是"开始前开、结束前关", 且"先关磨盘再宣告结束"
        (见 _set_vfd)。收尾分支散在 0x1504 / 0x1509 / _watch_job 四条退出路径 / 异常兜底
        共 7 处, 口径原来只靠注释维持 —— 2026-09-22 复查就发现 _cancel_cb 与续打让位期
        被截胡这两条路径没人关磨盘, 磨盘会一直空转(原地磨出坑/烧盘)。

        @param msg             收尾描述(require_confirm 时进 _stop_confirmed_result 的日志与文案)
        @param success         goal 终态: True=succeed / False=abort
        @param canceled        用 canceled() 终止(取消请求专用, 优先于 success)
        @param set_idle        是否置回 MODE_IDLE(外部停止分支已由 0x1504 置过, 不必重复)
        @param require_confirm True: 区分"执行端仍 running=true"(回 error, 让上层提示停止没生效)
                               与"无回执"(回成功但注明未确认), 见 base._stop_confirmed_result;
                               False: 只记一条日志, 不阻断结束动作本身
        @return require_confirm=True 时应回给上层的那条 Result; 其余情况(含收尾本身抛异常)为 None
        """
        result = None
        try:
            self._set_vfd(False)
            # 停障复位回「开」: 每次作业默认开, 见 _reset_obstacle_mode
            self._reset_obstacle_mode()
            if require_confirm:
                result = self._stop_confirmed_result(msg)
            elif not self._send_stop_confirmed():
                log_warn(self, f"{msg}: 停止指令未获执行端确认"
                              "(/path_follower/state 仍 running=true 或无回执)")
        except Exception as e:
            # 关磨盘/停执行端本身抛(如发布器已销毁): 只记录 —— 下面必须走到,
            # 否则 goal 没有终态, action 客户端会永久挂住
            log_error(self, f"{msg}: 收尾关磨盘/停执行端异常: {e}")
        if set_idle:
            state.set_mode(self, state.MODE_IDLE)
        if canceled:
            goal_handle.canceled()
        elif success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return result

    # ---- 作业进度监控 ----
    def _watch_job(self, goal_handle, timeout):
        """循环监控段进度文本, 直到 100% / 取消 / 外部停止 / 超时

        四个退出分支都**先关磨盘再收尾**: 作业到此为止, 车即将停住, 磨盘若继续空转
        会在原地磨出坑(而"结束"的宣告/回执是给上层的, 必须发生在关磨盘之后)。
        """
        start = time.time()
        while time.time() - start < timeout:
            if goal_handle.is_cancel_requested:
                # 收尾停车要确认送达: 丢了这条, App 显示"已取消"而车还在走
                self._finish_job(goal_handle, "作业取消(监控循环)", canceled=True)
                return self._cmd_result(0, "作业已取消", success=False)
            if state.get_mode(self) != state.MODE_REGION:
                # 0x1504 停止已发出: 模式已回 idle, 这里不必重复置
                self._finish_job(goal_handle, "作业会话收尾", success=False, set_idle=False)
                return self._cmd_result(0, "作业已停止", success=False)
            conf_percent, seg_text, _, full_pts = self._snapshot()
            parsed = _parse_segment_progress(seg_text)
            progress = parsed[2] if parsed else 0
            obs_det, obs_dist = self._obstacle_status()
            self._pub_fb(goal_handle, progress, obstacle_detected=obs_det,
                         obstacle_distance=obs_dist, seg_text=seg_text, full_pts=full_pts)
            if parsed and parsed[2] >= 100:
                # 作业跑完同样要让执行端退出作业态: 否则 path_follower 的 master_running
                # 仍为 True, 之后"重新框选作业区域/切路径方案"(segment_planner 会重发
                # /full_path 与第 0 段)会被它当成"作业进行中"直接起步 —— 2026-09-14 现场:
                # 首次作业完成后弹完成框, 再点选作业区域机器人就自己走起来了。
                # 与取消/外部停止/超时三个分支同口径: 发 stop 并确认送达。
                self._finish_job(goal_handle, "作业完成收尾", success=True)
                return self._cmd_result(100, "作业完成")
            time.sleep(_LOOP_SEC)
        # 超时
        self._finish_job(goal_handle, "作业超时收尾", success=False)
        return self._cmd_result(0, f"作业超时({timeout:.0f}s)", success=False)

    # ---- 执行 ----
    def _execute(self, goal_handle):
        req = self._parse_goal(goal_handle)
        cmd_id = str(req.get("cmd_id", ""))
        self.get_logger().info(f"收到区域作业指令: cmd_id={cmd_id}")
        timeout = float(req.get("timeout", _MAX_JOB_SEC))
        # 段范围(App「确定开始」对话框): 非法入参直接拒, 不必等到拿锁/看置信度
        seg_from, seg_to, rng_err = _parse_seg_range(req)
        if rng_err:
            goal_handle.abort()
            return self._cmd_result(0, rng_err, success=False)

        try:
            # ── 配置类指令: 立即执行完成, 不进入作业状态 ──
            if cmd_id == CMD_REGION_PUBLISH:
                points = req.get("points") or []
                if not isinstance(points, list):
                    goal_handle.abort()
                    return self._cmd_result(0, "points 必须是数组", success=False)
                if 0 < len(points) < 3:
                    goal_handle.abort()
                    return self._cmd_result(0, "points 至少需要 3 个顶点", success=False)
                self._publish_region(points, str(req.get("frame_id", "map")))
                goal_handle.succeed()
                if not points:
                    # 空多边形 = 全图模式: segment_planner 收到后按整张已探明地图出路径
                    return self._cmd_result(0, "已切换为全图覆盖模式（不框选区域）")
                return self._cmd_result(0, f"已发布框选区域 {len(points)} 顶点")

            if cmd_id == CMD_REGION_VARIANT:
                self._set_variant(int(req.get("variant", 0)),
                                  req.get("edge_sweep") if "edge_sweep" in req else None)
                goal_handle.succeed()
                return self._cmd_result(0, f"已切换路径方案 variant={int(req.get('variant', 0)) % 24}")

            if cmd_id == CMD_REGION_PARAMS:
                self._pub_working.publish(Float32(data=float(req.get("working_width", 2.0))))
                self._pub_robot_w.publish(Float32(data=float(req.get("robot_width", 2.5))))
                # 作业速度: 可选下发, 缺省不改 (App 未设置时执行端保持参数默认值)
                if "work_speed" in req:
                    self._pub_work_speed.publish(Float32(data=float(req["work_speed"])))
                if "turn_speed" in req:
                    self._pub_work_turn.publish(Float32(data=float(req["turn_speed"])))
                goal_handle.succeed()
                return self._cmd_result(0, "已设置作业参数")

            if cmd_id == CMD_REGION_OBSTACLE:
                # 停障开关 (2026-09-28): 'stop' = 停障开 / 'off' = 停障关。
                # 原先(2026-09-27)本指令锁死为「只停障、不绕障」, 只接受 'stop'; 现按现场
                # 需求放开成二值开关 —— 语义从"避障策略"变成"停障使能":
                #   stop → 执行端正常判障停车; off → 完全不判障, 车照走(见 path_follower
                #   主循环的判障门控)。App 自动页「避障」行由单个「停障」改为
                #   「停障开 / 停障关」两个可选项。
                # 'detour' 仍然拒绝: 绕障实现虽在执行端保留, 但本代机型作业不允许启用。
                mode = str(req.get("mode", "stop")).strip().lower()
                if mode not in ("stop", "off"):
                    goal_handle.abort()
                    return self._cmd_result(
                        0, "mode 只能是 'stop'(停障开) 或 'off'(停障关), 绕障已停用", success=False)
                self._pub_obstacle.publish(String(data=mode))
                goal_handle.succeed()
                return self._cmd_result(
                    0, f"已设置停障: {'开' if mode == 'stop' else '关'}")

            if cmd_id == CMD_REGION_CLEAR_RESUME:
                self._clear_resume()
                goal_handle.succeed()
                return self._cmd_result(0, "已清除续打进度")

            # ── 停止作业 ──
            if cmd_id == CMD_REGION_STOP:
                # 停止是安全动作: 一律执行, 不参与指令锁竞争。
                # 原先拿不到锁就回"已有指令执行中，请稍后再试" → 机器人在走却停不下来
                # (锁是跨进程文件锁, 别的 server 在建图/定位/导航时长持锁时就会撞上)。
                # 本分支只发 /master_panel/cmd=stop + /mode=manual 并置回 idle, 幂等无副作用。
                # 发完要确认执行端真的退出作业态: 话题丢包时这里必须让上层知道(见 base._stop_confirmed_result)
                # 磨盘一并关掉: 本分支在"没有作业会话"时(如手动开着磨盘点停止)也走得到,
                # 此时没有 _watch_job 兜底, 不在这里关就会一直空转
                result = self._finish_job(goal_handle, "作业已停止", require_confirm=True)
                return result if result is not None else self._cmd_result(0, "作业已停止")

            # ── 结束作业（彻底作废，与 0x1504 的"暂停"区分）──
            if cmd_id == CMD_REGION_ABORT:
                # 同停止: 安全动作一律执行, 不参与指令锁竞争。
                # 'stop' 让执行端 path_follower 立刻停车, 'abort' 让 segment_planner
                # 丢弃已算好的段/进度/选区(见 segment_planner._master_cmd_cb), 之后
                # 必须重新框选才能作业 —— 这正是"结束"与"停止(可续)"的差别。
                # 磨盘同 0x1504: 结束作业就是"不干了", 不能留着磨盘空转
                # abort 要尽早发出(让 segment_planner 丢段/进度/选区), 故放在收尾之前
                self._pub_cmd.publish(String(data="abort"))
                result = self._finish_job(goal_handle, "作业已结束", require_confirm=True)
                return result if result is not None else self._cmd_result(0, "作业已结束")

            # ── 开始自动作业 ──
            if cmd_id == CMD_REGION_START:
                ok, reason = state.can_start(self, state.MODE_REGION)
                if not ok:
                    goal_handle.abort()
                    return self._cmd_result(0, reason, success=False)
                # _conf 缓存的是 NDT 原始分(0~5), 必须折算成百分比再比门槛 ——
                # 此前直接拿原始分比 80, 恒为"置信度不足", 开始作业必被拒。
                conf_percent = conf_to_percent(self._snapshot()[0])
                if conf_percent < _MIN_CONF_PERCENT:
                    goal_handle.abort()
                    return self._cmd_result(0, f"置信度不足({conf_percent}%)，无法开始作业", success=False)
                with state.command_lock() as locked:
                    if not locked:
                        goal_handle.abort()
                        return self._cmd_result(0, state.LOCK_BUSY_MSG, success=False)
                    state.set_mode(self, state.MODE_REGION)
                    started = self._start_job(seg_from, seg_to)
                self._pub_fb(goal_handle, 0, stage="running")
                if started:
                    self.get_logger().info(
                        "自动作业开始" if seg_from is None else
                        f"自动作业开始 (段范围 第 {seg_from} ~ "
                        f"{'末尾' if seg_to < 0 else f'第 {seg_to}'} 段)")
                # started=False = 期间被 0x1504 停止截胡(没发车), 别记成"作业开始";
                # 交给 _watch_job 走"外部停止"分支收尾
                return self._watch_job(goal_handle, timeout)

            # ── 断点续打 ──
            if cmd_id == CMD_REGION_RESUME:
                ok, reason = state.can_start(self, state.MODE_REGION)
                if not ok:
                    goal_handle.abort()
                    return self._cmd_result(0, reason, success=False)
                conf_percent = conf_to_percent(self._snapshot()[0])
                if conf_percent < _MIN_CONF_PERCENT:
                    goal_handle.abort()
                    return self._cmd_result(0, f"置信度不足({conf_percent}%)，无法续打", success=False)
                with state.command_lock() as locked:
                    if not locked:
                        goal_handle.abort()
                        return self._cmd_result(0, state.LOCK_BUSY_MSG, success=False)
                    state.set_mode(self, state.MODE_REGION)
                    ok_resume = self._start_resume()
                if not ok_resume:
                    # 失败有两种成因, 都必须关磨盘: ①没缓存路径(那时还没开磨盘, 关掉幂等);
                    # ②让位期间被 0x1504 停止截胡 —— 此时磨盘已开, 而"外部停止"分支只把模式
                    # 置回 idle 不关磨盘, 没人兜底就会一直空转。
                    self._finish_job(goal_handle, "续打未启动收尾", success=False)
                    return self._cmd_result(0, "无续打路径(/resume_path 为空)，请先清除续打重新规划", success=False)
                self._pub_fb(goal_handle, 0, stage="resume")
                self.get_logger().info("断点续打开始")
                return self._watch_job(goal_handle, timeout)

            goal_handle.abort()
            return self._cmd_result(0, f"未知 cmd_id: {cmd_id}", success=False)
        except Exception as e:
            log_error(self, f"区域作业指令执行异常: {e}")
            # 与其余收尾分支同口径: 先关磨盘再停执行端。异常可能发生在磨盘已开之后
            # (如 _watch_job 里发布/确认抛异常), 不在这里关就会一直空转(原地磨出坑/烧盘)
            self._finish_job(goal_handle, "指令异常收尾", success=False)
            return self._cmd_result(0, str(e), success=False)


def main(args=None):
    ActionNodeBase.run_server(RegionServer, args=args)


if __name__ == "__main__":
    main()
