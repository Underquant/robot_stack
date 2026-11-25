#!/usr/bin/env python3
"""云端模拟：订阅状态，下发指令。  python3 tools/mqtt_client_demo.py --host localhost --robot robot001 goto 2 1 0"""
import argparse, json, time, uuid
import paho.mqtt.client as mqtt

ap = argparse.ArgumentParser()
ap.add_argument('--host', default='localhost'); ap.add_argument('--robot', default='robot001')
ap.add_argument('cmd', nargs='*', help='ping | goto x y yaw | start <yaml_path> | pause | resume | cancel | estop | release | reloc [x y yaw]')
a = ap.parse_args()
base = f'robots/{a.robot}'
try:
    c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION1)
except AttributeError:
    c = mqtt.Client()
c.on_message = lambda c_, u, m: print(m.topic, m.payload.decode())
c.connect(a.host); c.subscribe(base + '/#'); c.loop_start()
if a.cmd:
    k, args = a.cmd[0], a.cmd[1:]
    typ, params = {'ping': ('system.ping', {}), 'pause': ('mission.pause', {}), 'resume': ('mission.resume', {}),
                   'cancel': ('mission.cancel', {}), 'estop': ('safety.estop', {}), 'release': ('safety.release', {})}.get(k, (None, None))
    if k == 'goto':
        typ, params = 'nav.goto', dict(zip(('x', 'y', 'yaw'), map(float, args)))
    elif k == 'start':
        typ, params = 'mission.start', {'file': args[0]}
    elif k == 'reloc':
        typ, params = 'loc.relocalize', dict(zip(('x', 'y', 'yaw'), map(float, args)))
    c.publish(base + '/cmd', json.dumps({'id': str(uuid.uuid4()), 'ts': time.time(), 'ttl': 10, 'type': typ, 'params': params}), qos=1)
time.sleep(30)
