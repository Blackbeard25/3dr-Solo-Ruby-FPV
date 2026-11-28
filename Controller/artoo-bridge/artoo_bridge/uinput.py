"""Expose the Solo controller as a Linux joystick via /dev/uinput.

RubyFPV's controller software (and anything else that reads /dev/input/js*)
can then use the Solo sticks/buttons as if they were a USB gamepad and send
RC over its own link.
"""

import fcntl
import os
import struct
import time

UI_SET_EVBIT = 0x40045564
UI_SET_KEYBIT = 0x40045565
UI_SET_ABSBIT = 0x40045567
UI_DEV_CREATE = 0x5501
UI_DEV_DESTROY = 0x5502

EV_SYN, EV_KEY, EV_ABS = 0x00, 0x01, 0x03
SYN_REPORT = 0
BUS_VIRTUAL = 0x06
ABS_CNT = 64

# channel index (0-based, artoo RcOutput layout) -> ABS axis code
AXES = {
    1: 0x00,   # roll        -> ABS_X
    2: 0x01,   # pitch       -> ABS_Y
    0: 0x02,   # throttle    -> ABS_Z
    3: 0x03,   # yaw         -> ABS_RX
    5: 0x04,   # gimbal tilt -> ABS_RY
    7: 0x05,   # tilt paddle -> ABS_RZ
    4: 0x06,   # ch5         -> ABS_THROTTLE
    6: 0x07,   # ch7         -> ABS_RUDDER
}
# channels 9..16 (index 8..15) -> BTN_TRIGGER(0x120) ...
BUTTON_BASE = 0x120


class Joystick:
    def __init__(self, name: str = "3DR Solo Controller", path: str = "/dev/uinput"):
        self.fd = os.open(path, os.O_WRONLY | os.O_NONBLOCK)
        fcntl.ioctl(self.fd, UI_SET_EVBIT, EV_KEY)
        fcntl.ioctl(self.fd, UI_SET_EVBIT, EV_ABS)
        for code in AXES.values():
            fcntl.ioctl(self.fd, UI_SET_ABSBIT, code)
        for i in range(8):
            fcntl.ioctl(self.fd, UI_SET_KEYBIT, BUTTON_BASE + i)

        absmax = [0] * ABS_CNT
        absmin = [0] * ABS_CNT
        absflat = [0] * ABS_CNT
        for code in AXES.values():
            absmin[code], absmax[code] = 1000, 2000
        # legacy struct uinput_user_dev: works on every kernel
        dev = struct.pack("80sHHHHi", name.encode()[:79], BUS_VIRTUAL, 0x3d52, 0x5010, 1, 0)
        dev += struct.pack("%di" % ABS_CNT, *absmax)
        dev += struct.pack("%di" % ABS_CNT, *absmin)
        dev += struct.pack("%di" % ABS_CNT, *([0] * ABS_CNT))
        dev += struct.pack("%di" % ABS_CNT, *absflat)
        os.write(self.fd, dev)
        fcntl.ioctl(self.fd, UI_DEV_CREATE)
        self.last = {}

    def _ev(self, etype, code, value):
        t = time.time()
        sec = int(t)
        usec = int((t - sec) * 1e6)
        return struct.pack("@llHHi", sec, usec, etype, code, value)

    def send(self, channels):
        out = b""
        for idx, code in AXES.items():
            if idx < len(channels):
                v = int(channels[idx])
                if self.last.get(("a", code)) != v:
                    self.last[("a", code)] = v
                    out += self._ev(EV_ABS, code, v)
        for i in range(8):
            idx = 8 + i
            if idx < len(channels):
                v = 1 if channels[idx] > 1500 else 0
                if self.last.get(("b", i)) != v:
                    self.last[("b", i)] = v
                    out += self._ev(EV_KEY, BUTTON_BASE + i, v)
        if out:
            out += self._ev(EV_SYN, SYN_REPORT, 0)
            try:
                os.write(self.fd, out)
            except BlockingIOError:
                pass

    def close(self):
        try:
            fcntl.ioctl(self.fd, UI_DEV_DESTROY)
        finally:
            os.close(self.fd)
