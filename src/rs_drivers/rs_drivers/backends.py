import struct
from .chassis_base import ChassisBackend, WheelFeedback, register


@register('mock')
class MockBackend(ChassisBackend):
    """理想底盘，用于台架/无硬件联调。"""
    def open(self):
        self._l = self._r = 0.0

    def write_wheel_speed(self, l, r):
        self._l, self._r = l, r

    def read(self):
        return WheelFeedback(self._l, self._r)


@register('serial_v1')
class SerialV1Backend(ChassisBackend):
    """示例串口协议（按实际底盘协议修改）：
    下发: 0xAA 0x55 | int16 left_mrad_s | int16 right_mrad_s | uint8 xor
    上报: 0xAA 0x56 | int16 l | int16 r | uint8 batt% | uint16 mV | uint8 flags | uint8 xor
    """
    FRAME = 12

    def open(self):
        import serial
        self.ser = serial.Serial(self.p.get('port', '/dev/ttyUSB0'), self.p.get('baud', 115200), timeout=0.01)
        self._buf = b''
        self._last = WheelFeedback()

    @staticmethod
    def _xor(b):
        x = 0
        for c in b:
            x ^= c
        return x

    def write_wheel_speed(self, l, r):
        frame = b'\xAA\x55' + struct.pack('<hh', int(l * 1000), int(r * 1000))
        self.ser.write(frame + bytes([self._xor(frame)]))

    def read(self):
        self._buf += self.ser.read(256)
        while True:
            i = self._buf.find(b'\xAA\x56')
            if i < 0:
                self._buf = self._buf[-1:]
                break
            if len(self._buf) - i < self.FRAME:
                self._buf = self._buf[i:]
                break
            f = self._buf[i:i + self.FRAME]
            self._buf = self._buf[i + self.FRAME:]
            if self._xor(f[:11]) != f[11]:
                continue
            l, r, batt, mv, flags = struct.unpack('<hhBHB', f[2:11])
            self._last = WheelFeedback(l / 1000.0, r / 1000.0, float(batt), mv / 1000.0,
                                       bool(flags & 1), bool(flags & 2), flags >> 2)
        return self._last

    def close(self):
        self.write_wheel_speed(0, 0)
        self.ser.close()
