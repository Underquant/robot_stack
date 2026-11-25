"""云端协议（与 ROS 解耦）。详见 docs/mqtt_protocol.md
主题：
  上行  robots/{id}/status      状态聚合（周期，QoS0）
        robots/{id}/pose        位姿（周期，QoS0）
        robots/{id}/event       事件/告警（QoS1）
        robots/{id}/cmd/ack     指令回执（QoS1）
        robots/{id}/online      在线状态（retain + LWT）
  下行  robots/{id}/cmd         指令（QoS1）
指令信封：{"id":"uuid","ts":1700000000.0,"type":"mission.start","ttl":10,"params":{...}}
回执：    {"id":"uuid","ok":true,"code":0,"msg":"...","ts":...}
"""
import time

CMD_TYPES = {
    'mission.start', 'mission.pause', 'mission.resume', 'mission.cancel', 'nav.goto',
    'loc.relocalize', 'teleop.velocity', 'safety.estop', 'safety.release', 'system.ping',
}


class Topics:
    def __init__(self, prefix, robot_id):
        b = f'{prefix}/{robot_id}'
        self.status, self.pose, self.event = f'{b}/status', f'{b}/pose', f'{b}/event'
        self.cmd, self.ack, self.online = f'{b}/cmd', f'{b}/cmd/ack', f'{b}/online'


def validate(cmd: dict):
    for k in ('id', 'type'):
        if k not in cmd:
            return False, f'missing {k}'
    if cmd['type'] not in CMD_TYPES:
        return False, f'unknown type {cmd["type"]}'
    ttl, ts = cmd.get('ttl'), cmd.get('ts')
    if ttl and ts and time.time() - float(ts) > float(ttl):
        return False, 'expired'
    return True, ''


def ack(cmd_id, ok, msg='', code=None):
    return {'id': cmd_id, 'ok': ok, 'code': 0 if ok else (code or 1), 'msg': msg, 'ts': time.time()}


class Dedup:
    """QoS1 可能重复投递：按指令 id 去重。"""
    def __init__(self, size=256):
        self.size, self.ids = size, []

    def seen(self, i):
        if i in self.ids:
            return True
        self.ids.append(i)
        del self.ids[:-self.size]
        return False
