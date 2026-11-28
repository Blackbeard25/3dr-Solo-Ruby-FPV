#!/usr/bin/env python3
"""Simulated artoo STM32 for testing artoo-bridge without hardware.

Creates a pseudo terminal, prints its path, and behaves like the controller
MCU: answers SysInfo / HostExtCaps, streams 50 Hz stick data (slow sine
sweep on roll/pitch), and logs the MAVLink the bridge sends for the screen.

    python3 tools/artoo_sim.py            # then point [stm32] device at the printed pty
"""

import math
import os
import pty
import select
import struct
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from artoo_bridge import slip                                   # noqa: E402
from artoo_bridge.hostproto import MsgID, Caps                  # noqa: E402
from artoo_bridge.mavlink_lite import Parser                    # noqa: E402


class SimStm32:
    def __init__(self, fd, ext=True, verbose=True):
        self.fd = fd
        self.ext = ext
        self.ext_enabled = False
        self.verbose = verbose
        self.dec = slip.Decoder()
        self.mav = Parser()
        self.rx_msgs = []           # (msgid, payload) received from host
        self.mav_frames = []        # MAVLink frames received for the display
        self.t0 = time.monotonic()

    def send(self, mid, payload=b""):
        os.write(self.fd, slip.encode(bytes([mid]) + payload))

    def channels(self):
        t = time.monotonic() - self.t0
        roll = 1500 + int(400 * math.sin(t))
        pitch = 1500 + int(400 * math.cos(t))
        dsm = [1000, roll, pitch, 1500, 1000, 1500, 1000, 1500]
        return dsm

    def tick(self):
        dsm = self.channels()
        self.send(MsgID.DSM_CHANNELS, struct.pack("<8H", *dsm))
        self.send(MsgID.INPUT_REPORT, struct.pack("<3H", 1500, 1500, 87))
        if self.ext and self.ext_enabled:
            self.send(MsgID.RC_CHANNELS_EXT, struct.pack("<16H", *(dsm + [1000] * 8)))

    def poll(self, timeout):
        r, _, _ = select.select([self.fd], [], [], timeout)
        if not r:
            return
        try:
            data = os.read(self.fd, 4096)
        except OSError:
            return
        for f in self.dec.feed(data):
            self.handle(f[0], f[1:])

    def handle(self, mid, p):
        self.rx_msgs.append((mid, p))
        if mid == MsgID.SYS_INFO:
            self.send(MsgID.SYS_INFO, b"\x01" * 12 + struct.pack("<H", 3) + b"sim-1.0\0")
        elif mid == MsgID.HOST_EXT_CAPS and self.ext:
            self.send(MsgID.HOST_EXT_CAPS, struct.pack("<I", Caps.RC_CHANNELS_EXT))
        elif mid == MsgID.RC_CHANNELS_EXT and p:
            self.ext_enabled = bool(p[0])
        elif mid == MsgID.MAVLINK:
            for fr in self.mav.feed(p):
                self.mav_frames.append(fr)
                if self.verbose:
                    print("display <- mavlink v%d sys %d comp %d msg %d" %
                          (fr.version, fr.sysid, fr.compid, fr.msgid))
        elif self.verbose:
            try:
                print("host ->", MsgID(mid).name, p)
            except ValueError:
                print("host -> id", mid, p)

    def press(self, button, event, mask):
        self.send(MsgID.BUTTON_EVENT, struct.pack("<BBH", button, event, mask))


def main():
    master, slave = pty.openpty()
    print("simulated artoo STM32 on", os.ttyname(slave), flush=True)
    sim = SimStm32(master)
    nxt = time.monotonic()
    while True:
        now = time.monotonic()
        if now >= nxt:
            sim.tick()
            nxt += 0.02
        sim.poll(max(0, nxt - time.monotonic()))


if __name__ == "__main__":
    main()
