"""建图 Action Server — /map_cmd_group

协议 (对齐 sbRos 客户端):
  Goal.req_msg   JSON: {"cmd_id":"0x1301"} 启动建图
                       {"cmd_id":"0x1302","map_path":"...","map_name":"...","is_save":1} 停止并保存
                       {"cmd_id":"0x1302","is_save":0} 停止不保存
                       {"cmd_id":"0x1303","is_save":0}  停止不保存(超时兜底)
  map_path: 2D/3D 地图保存目录 (单目录), 客户端传入, 缺省回退默认业务目录
  Feedback       JSON: {"status":"running","step":"...","detail":"..."}
  Result         JSON: {"status":"success"|"error","message":"..."}

用法: ros2 run robot_actions mapping_server
"""
from .. import common, state
from ..base import ActionNodeBase
from ..protocol import CMD_MAP_FORCE_STOP, CMD_MAP_SAVE, CMD_MAP_START, SERVER_MAP
# error 走 sb_ros_log 固定调用点 (Cython .so 下同函数 info→error 会抛 ValueError)
from sb_ros_log.log import log_error


class MappingServer(ActionNodeBase):
    node_name = "mapping_server"
    server_name = SERVER_MAP

    def __init__(self):
        super().__init__()
        state.bind(self)

    def _cancel_cb(self, goal_handle):
        self.get_logger().info("收到取消请求, 停止建图进程")
        state.set_mode(self, state.MODE_IDLE)
        common.stop_mapping()
        return super()._cancel_cb(goal_handle)

    def _execute(self, goal_handle):
        req = self._parse_goal(goal_handle)
        cmd_id = str(req.get("cmd_id", ""))
        map_name = str(req.get("map_name", "map") or "map")
        map_path = str(req.get("map_path", "") or "")
        is_save = int(req.get("is_save", 0) or 0)
        self.get_logger().info(f"收到建图指令: cmd_id={cmd_id} map_name={map_name} is_save={is_save}")

        try:
            def fb(status, step, detail=""):
                self._fb(goal_handle, status, step, detail)

            if cmd_id == CMD_MAP_START:
                ok, reason = state.can_start(self, state.MODE_MAPPING)
                if not ok:
                    # 已在建图中/导航中: 明确拒绝, 不重启不覆盖
                    goal_handle.abort()
                    return self._err("建图已在运行中，无需重复开启"
                                     if state.get_mode(self) == state.MODE_MAPPING else reason)
                with state.command_lock() as locked:
                    if not locked:
                        goal_handle.abort()
                        return self._err(state.LOCK_BUSY_MSG)
                    state.set_mode(self, state.MODE_MAPPING)
                    try:
                        msg = common.start_mapping(fb)
                    except Exception:
                        state.set_mode(self, state.MODE_IDLE)
                        raise
                goal_handle.succeed()
                return self._ok(msg)

            # ── 停止/保存建图 ──
            if cmd_id in (CMD_MAP_SAVE, CMD_MAP_FORCE_STOP):
                # 停止是安全动作: 一律执行, 不参与指令锁竞争 (同 region_server 的 0x1504 /
                # nav_server 的 0x1404, 也同本文件的 _cancel_cb —— 它本就在锁外调 stop_mapping)。
                # 原先拿不到锁就回"已有指令执行中，请稍后再试" → 建图停不下来:
                #   * 锁是跨进程文件锁, 别的 server 长持锁时会撞上;
                #   * 0x1301 自己也要持锁最多 ~15s(ensure_fast_lio 等 /Odometry 就绪),
                #     0x1302 保存更是 2D 三连重试 + 3D + 同步, 可达 ~100s;
                #   * 后端 stop_mapping(sbRos/actions/action_slam.py) 是"先 cancel 再**无条件**
                #     补发 0x1303", 且不看 0x1303 有没有被受理就回"建图已停止" —— 这里拒收
                #     会直接变成"App 显示已停、车还在建图"。
                # 并发安全: stop_mapping 只 killpg/pkill + 置回 idle, 内部 _procs_lock 保护
                # _mapper_procs, 重复调幂等; save_map 与停止并发时最坏是保存侧报错返回,
                # 不会写坏已存在的地图(2D 每次 output_dir 直出前先校验非空白, 失败即返回 errs)。
                if is_save:
                    fb("running", "保存 2D 栅格地图", map_name)
                    msg, ok = common.save_map(map_name, fb, maps_dir=map_path)
                else:
                    fb("running", "停止建图(不保存)")
                    msg, ok = common.stop_mapping(fb), True
                if not ok:
                    # 保存失败: 保持建图模式, 便于重试/继续建图
                    goal_handle.abort()
                    return self._err(msg)
                state.set_mode(self, state.MODE_IDLE)
                goal_handle.succeed()
                return self._ok(msg)

            goal_handle.abort()
            return self._err(f"未知 cmd_id: {cmd_id}")
        except Exception as e:
            log_error(self, f"建图指令执行异常: {e}")
            state.set_mode(self, state.MODE_IDLE)
            goal_handle.abort()
            return self._err(str(e))


def main(args=None):
    ActionNodeBase.run_server(MappingServer, args=args)


if __name__ == "__main__":
    main()
