#!/usr/bin/env python3
"""测量 Modbus 读/写一次各占用多长时间，用于算出 poll_rate/write_rate 的串口预算。
用法: 先 scripts/robot.sh stop chassis   （避免和正式节点抢串口）
     python3 tools/calib/serial_timing.py [--port /dev/ttyS3] [--baud 19200]
"""
import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] /
                      'src/grinder_remote/grinder_remote'))
from grinder_remote import pack_frame, crc16, REG_LWHEEL, REG_L_SPD_FB  # noqa: E402

import serial


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', default='/dev/ttyS3')
    ap.add_argument('--baud', type=int, default=19200)
    ap.add_argument('--slave', type=int, default=1)
    ap.add_argument('--n', type=int, default=30)
    a = ap.parse_args()
    ser = serial.Serial(a.port, a.baud, timeout=0.02)

    def read_until(n, deadline_s=0.05):
        """轮询 in_waiting，不整块阻塞在 ser.read()——用来分辨"设备慢"还是"读调用本身粒度粗"。"""
        t0 = time.monotonic()
        buf = b''
        first_byte_t = None
        while len(buf) < n and time.monotonic() - t0 < deadline_s:
            k = ser.in_waiting
            if k:
                if first_byte_t is None:
                    first_byte_t = time.monotonic()
                buf += ser.read(min(k, n - len(buf)))
            else:
                time.sleep(0.0003)
        return buf, (first_byte_t - t0) if first_byte_t else None

    def one_write():
        req = pack_frame(a.slave, 0x06, REG_LWHEEL, 0)
        t0 = time.monotonic()
        ser.reset_input_buffer()
        time.sleep(0.004)
        ser.write(req)
        resp, first = read_until(8)
        return time.monotonic() - t0, len(resp), first

    def one_read():
        req = pack_frame(a.slave, 0x03, REG_L_SPD_FB, count=1)
        t0 = time.monotonic()
        ser.reset_input_buffer()
        time.sleep(0.004)
        ser.write(req)
        resp, first = read_until(7)
        return time.monotonic() - t0, len(resp), first

    for label, fn in (('写(06H)', one_write), ('读(03H)', one_read)):
        times, firsts, ok = [], [], 0
        for _ in range(a.n):
            dt, n, first = fn()
            times.append(dt)
            if first is not None:
                firsts.append(first)
            ok += n > 0
            time.sleep(0.01)
        times.sort()
        fmsg = (f'  首字节到达 均值 {sum(firsts)/len(firsts)*1000:.1f}ms 最大 {max(firsts)*1000:.1f}ms'
                if firsts else '  未抓到首字节时间')
        print(f'{label}: 成功 {ok}/{a.n}  总耗时 均值 {sum(times)/len(times)*1000:.1f}ms '
              f'中位数 {times[len(times)//2]*1000:.1f}ms 最大 {max(times)*1000:.1f}ms{fmsg}')

    print(f'\n串口预算参考（19200bps 理论每帧 ~{8/a.baud*1000*8:.1f}ms + 驱动器响应延迟）')
    print('write_rate/poll_rate 应满足: write_rate*写耗时 + poll_rate*(读耗时*寄存器数) < 0.8 (留 20% 余量)')


if __name__ == '__main__':
    main()
