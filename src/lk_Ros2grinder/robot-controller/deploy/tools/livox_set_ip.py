#!/usr/bin/env python3
# ============================================================
# 雷达 IP 校准工具（Livox MID360 系列，纯 Python，无第三方依赖）
#
# 用途：安装/升级时把雷达拉回**车队固定地址**（默认 192.168.3.135）。
#       雷达被现场用 Livox Viewer 改过 IP（如 192.168.3.152）后，驱动只认
#       config.yaml 里的 lidar_ip，会一直报「found lidar not defined in the
#       user-defined config」，点云/IMU 话题根本不建 —— 2026-10-26 现场即此。
#
# 原理：直接讲 Livox SDK2 的 UDP 命令协议（与 SDK / Livox Viewer 同一套）：
#   1) 向 255.255.255.255:56000 广播 kCommandIDLidarSearch(0x0000)
#      → 雷达回 DetectionData（dev_type / sn / 自身 IP / cmd_port）
#   2) 向该雷达 cmd_port(56100) 发 kCommandIDLidarWorkModeControl(0x0100)，
#      payload 为 key-value：kKeyLidarIpCfg(0x0004) = ip/mask/gw（各 4 字节）
#   3) 发 kCommandIDLidarRebootDevice(0x0200) 让雷达重启，新 IP 生效
#   4) 轮询新地址，通了即成功
#   帧格式见 Livox-SDK2 的 sdk_core/comm/sdk_protocol.cpp：
#     0xAA + ver + len(2) + seq(4) + cmd_id(2) + cmd_type(1) + sender(1)
#     + rsvd(6) + crc16(2, 前 18 字节, CRC-16/CCITT-FALSE) + crc32(4, 仅 payload)
#
# 说明：这一步只在「目标地址 ping 不通」时才会被执行（见 net_lidar.sh），
#       正常车（雷达已是固定值）不会收到任何报文，也就不会有副作用。
#
# 退出码：0=成功或无需处理；2=没发现雷达；3=下发失败；4=改完仍不通
# ============================================================
import argparse
import socket
import struct
import subprocess
import sys
import time
import zlib

SOF = 0xAA
VERSION = 0
HEADER_LEN = 24          # 帧头（含 crc16/crc32）
CRC16_LEN = 18           # crc16 覆盖范围：sof..rsvd
CMD_TYPE_CMD = 0
CMD_TYPE_ACK = 1
SENDER_HOST = 0

CMD_SEARCH = 0x0000
CMD_WORK_MODE = 0x0100
CMD_REBOOT = 0x0200
KEY_LIDAR_IP = 0x0004

DETECTION_PORT = 56000   # 雷达发现（广播）
LIDAR_CMD_PORT = 56100   # 雷达侧命令端口（MID360/MID360s/MID360l）
HOST_CMD_PORT = 56101    # 车机侧命令端口（回包落在这里）


def _crc16_ccitt_false(data: bytes) -> int:
    """CRC-16/CCITT-FALSE：poly 0x1021 / init 0xFFFF / 不反转 / 不异或"""
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def _build_frame(cmd_id: int, payload: bytes, seq: int) -> bytes:
    head = struct.pack('<BBHIHBB6s', SOF, VERSION, HEADER_LEN + len(payload), seq & 0xFFFF,
                       cmd_id, CMD_TYPE_CMD, SENDER_HOST, b'\x00' * 6)
    crc16 = _crc16_ccitt_false(head[:CRC16_LEN])
    crc32 = zlib.crc32(payload) & 0xFFFFFFFF
    return head + struct.pack('<HI', crc16, crc32) + payload


def _parse_ack(data: bytes, cmd_id: int):
    """返回 (cmd_id, cmd_type, payload)；不是合法帧返回 None"""
    if len(data) < HEADER_LEN or data[0] != SOF:
        return None
    length = struct.unpack('<H', data[2:4])[0]
    cid = struct.unpack('<H', data[8:10])[0]
    ctype = data[10]
    if cmd_id is not None and cid != cmd_id:
        return None
    if length < HEADER_LEN or length > len(data):
        return None
    return cid, ctype, data[HEADER_LEN:length]


def _ping_once(ip: str, timeout: int = 1) -> bool:
    try:
        return subprocess.run(['ping', '-c', '1', '-W', str(timeout), ip],
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode == 0
    except OSError:
        return False


def discover(bind_ip: str, wait_sec: float = 2.0):
    """广播搜雷达，返回 [(ip, dev_type, sn, cmd_port)]"""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    try:
        sock.bind((bind_ip, DETECTION_PORT))
    except OSError as e:
        print(f'  无法绑定 {bind_ip}:{DETECTION_PORT}（{e}），无法搜索雷达')
        return []

    sock.settimeout(0.3)
    found = {}
    deadline = time.time() + wait_sec
    seq = 0
    next_broadcast = 0.0
    while time.time() < deadline:
        if time.time() >= next_broadcast:
            seq += 1
            sock.sendto(_build_frame(CMD_SEARCH, b'', seq), ('255.255.255.255', DETECTION_PORT))
            next_broadcast = time.time() + 0.5
        try:
            data, addr = sock.recvfrom(2048)
        except socket.timeout:
            continue
        except OSError:
            break
        parsed = _parse_ack(data, CMD_SEARCH)
        if not parsed:
            continue
        _, _, payload = parsed
        if len(payload) < 24 or payload[0] != 0:
            continue
        dev_type = payload[1]
        sn = payload[2:18].split(b'\x00')[0].decode('ascii', 'ignore')
        cmd_port = struct.unpack('<H', payload[22:24])[0] or LIDAR_CMD_PORT
        found[addr[0]] = (addr[0], dev_type, sn, cmd_port)
    sock.close()
    return list(found.values())


def send_set_ip(bind_ip: str, lidar_ip: str, cmd_port: int, target: str,
                mask: str, gw: str, timeout: float = 3.0) -> bool:
    """下发 IP 配置；返回是否收到成功应答"""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    for opt in (socket.SO_REUSEADDR, getattr(socket, 'SO_REUSEPORT', None)):
        if opt is None:
            continue
        try:
            sock.setsockopt(socket.SOL_SOCKET, opt, 1)
        except OSError:
            pass
    try:
        sock.bind((bind_ip, HOST_CMD_PORT))
    except OSError:
        sock.bind((bind_ip, 0))          # 端口被占（驱动在跑）时退回临时端口
    value = socket.inet_aton(target) + socket.inet_aton(mask) + socket.inet_aton(gw)
    payload = struct.pack('<HH', 1, 0) + struct.pack('<HH', KEY_LIDAR_IP, len(value)) + value

    def _send_wait(cmd_id: int, body: bytes) -> bool:
        pkt = _build_frame(cmd_id, body, int(time.time()) & 0xFFFF)
        sock.sendto(pkt, (lidar_ip, cmd_port))
        sock.settimeout(0.3)
        deadline = time.time() + timeout
        while time.time() < deadline:
            try:
                data, _ = sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                return False
            parsed = _parse_ack(data, cmd_id)
            if parsed and parsed[1] == CMD_TYPE_ACK:
                return len(parsed[2]) == 0 or parsed[2][0] == 0
        return False

    ok = _send_wait(CMD_WORK_MODE, payload)
    if ok:
        _send_wait(CMD_REBOOT, struct.pack('<H', 100))
    sock.close()
    return ok


def main() -> int:
    ap = argparse.ArgumentParser(description='把 Livox 雷达校准到固定 IP')
    ap.add_argument('--target', default='192.168.3.135', help='目标固定 IP（默认 192.168.3.135）')
    ap.add_argument('--mask', default='255.255.255.0', help='子网掩码')
    ap.add_argument('--gw', default='', help='网关（默认取网段 .1）')
    ap.add_argument('--bind', default='192.168.3.50', help='车机雷达网口地址')
    ap.add_argument('--wait', type=float, default=20.0, help='改完后等待新地址上线的最长秒数')
    args = ap.parse_args()

    gw = args.gw or (args.target.rsplit('.', 1)[0] + '.1')

    if _ping_once(args.target):
        print(f'  雷达已在固定地址 {args.target}，无需校准')
        return 0

    print(f'  雷达 {args.target} 不通，开始在雷达网段搜索设备...')
    lidars = discover(args.bind)
    if not lidars:
        print(f'  未发现雷达（检查上电 / 网线 / 车机 {args.bind} 是否配好）')
        return 2

    changed = False
    for ip, dev_type, sn, cmd_port in lidars:
        print(f'  发现雷达: ip={ip} sn={sn} dev_type={dev_type} cmd_port={cmd_port}')
        if ip == args.target:
            continue
        print(f'    下发固定地址: {ip} → {args.target} (mask {args.mask}, gw {gw})')
        if not send_set_ip(args.bind, ip, cmd_port, args.target, args.mask, gw):
            print('    雷达未应答（可能已掉线），跳过')
            continue
        changed = True
        print('    已下发并重启雷达，等待新地址上线...')

    if not changed:
        print(f'  没有需要校准的雷达（已发现 {len(lidars)} 台）')
        return 0 if _ping_once(args.target) else 3

    deadline = time.time() + args.wait
    while time.time() < deadline:
        if _ping_once(args.target):
            print(f'  校准成功: 雷达已固定为 {args.target}')
            return 0
        time.sleep(1)
    print(f'  已下发但 {args.target} 仍未上线（可重插雷达电源后再试一次）')
    return 4


if __name__ == '__main__':
    sys.exit(main())
