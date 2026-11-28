#!/usr/bin/env python3
"""Maintenance tool for the artoo STM32 (stop artoo-bridge first).

    artoo_tool.py -d /dev/ttyS2 info              # UID, hw rev, firmware version, ext caps
    artoo_tool.py -d /dev/ttyS2 monitor           # print decoded messages (sticks, buttons...)
    artoo_tool.py -d /dev/ttyS2 backup params.bin # save the stored params (stick cal etc.)
    artoo_tool.py -d /dev/ttyS2 restore-cal params.bin
    artoo_tool.py -d /dev/ttyS2 stick-cal         # interactive stick calibration

Python 3 port of artoo/tools/stick-cal.py, plus backup/restore so the stick
calibration survives an STM32 reflash that has to mass-erase the flash.
"""

import argparse
import os
import select
import struct
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from artoo_bridge import hostproto, slip                         # noqa: E402
from artoo_bridge.hostproto import MsgID                         # noqa: E402
from artoo_bridge.serialport import open_serial                  # noqa: E402

CAL_LEN = 6 * 3 * 2          # 6 sticks x (min, trim, max) x uint16


class Link:
    def __init__(self, dev, baud=115200):
        self.fd = open_serial(dev, baud)
        self.dec = slip.Decoder()
        self.queue = []

    def send(self, mid, payload=b""):
        os.write(self.fd, hostproto.pack(mid, payload))

    def recv(self, timeout=1.0):
        end = time.monotonic() + timeout
        while not self.queue:
            left = end - time.monotonic()
            if left <= 0:
                return None
            r, _, _ = select.select([self.fd], [], [], left)
            if r:
                try:
                    self.queue += self.dec.feed(os.read(self.fd, 4096))
                except BlockingIOError:
                    pass
        return self.queue.pop(0)

    def request(self, mid, payload=b"", timeout=3.0):
        end = time.monotonic() + timeout
        self.send(mid, payload)
        last = time.monotonic()
        while time.monotonic() < end:
            f = self.recv(0.3)
            if f and f[0] == mid:
                return f[1:]
            if time.monotonic() - last > 0.5:
                self.send(mid, payload)
                last = time.monotonic()
        raise TimeoutError("no %s reply from STM32" % MsgID(mid).name)


def cmd_info(link, args):
    m = hostproto.decode(bytes([MsgID.SYS_INFO]) + link.request(MsgID.SYS_INFO))
    print("uid      %s\nhw rev   %d\nfirmware %s" % (m.unique_id.hex(), m.hw_version, m.fw_version))
    try:
        caps = struct.unpack("<I", link.request(MsgID.HOST_EXT_CAPS, timeout=1.5)[:4])[0]
        print("ext caps %r" % hostproto.Caps(caps))
    except TimeoutError:
        print("ext caps none (stock 3DR/OpenSolo firmware)")


def cmd_monitor(link, args):
    link.send(MsgID.SYS_INFO)
    link.send(MsgID.RC_CHANNELS_EXT, b"\x01")
    while True:
        f = link.recv(1.0)
        if f:
            m = hostproto.decode(f)
            if not isinstance(m, hostproto.MavlinkData):
                print(m)


def cmd_backup(link, args):
    blob = link.request(MsgID.PARAM_STORED_VALS)
    with open(args.file, "wb") as f:
        f.write(blob)
    sticks = struct.unpack_from("<18H", blob)
    print("saved %d bytes to %s" % (len(blob), args.file))
    for i in range(6):
        print("  stick %d: min %4d trim %4d max %4d" % (i, *sticks[i * 3:i * 3 + 3]))


def cmd_restore_cal(link, args):
    blob = open(args.file, "rb").read()
    if len(blob) < CAL_LEN:
        sys.exit("file too short")
    link.request(MsgID.SYS_INFO)               # make sure the link is up
    link.send(MsgID.CALIBRATE, blob[:CAL_LEN])
    time.sleep(0.5)
    now = link.request(MsgID.PARAM_STORED_VALS)
    print("calibration restored" if now[:CAL_LEN] == blob[:CAL_LEN] else "WARNING: readback differs (armed?)")


def cmd_stick_cal(link, args):
    cmd_info(link, args)
    mins, maxs, cur = [65535] * 6, [0] * 6, [0] * 6
    link.send(MsgID.SET_RAW_IO, b"\x01")
    print("Move both sticks and both gimbal controls to all extremes, then let the\n"
          "sticks centre (throttle centred too) and press Ctrl-C.")
    try:
        while True:
            f = link.recv(1.0)
            if not f or f[0] != MsgID.RAW_IO_REPORT:
                continue
            vals = struct.unpack_from("<6H", f, 1)
            for i, v in enumerate(vals):
                mins[i], maxs[i], cur[i] = min(mins[i], v), max(maxs[i], v), v
            sys.stdout.write("  ".join("%d:%04d/%04d/%04d" % (i, mins[i], cur[i], maxs[i])
                                       for i in range(6)) + "\r")
            sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    link.send(MsgID.SET_RAW_IO, b"\x00")
    vals = []
    for i in range(6):
        vals += [mins[i], cur[i], maxs[i]]
    link.send(MsgID.CALIBRATE, struct.pack("<18H", *vals))
    print("\nstored. verifying...")
    time.sleep(0.5)
    now = link.request(MsgID.PARAM_STORED_VALS)
    print("ok" if struct.unpack_from("<18H", now) == tuple(vals) else "WARNING: not stored (vehicle armed?)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-d", "--device", default="/dev/ttyS2")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("info")
    sub.add_parser("monitor")
    sub.add_parser("stick-cal")
    b = sub.add_parser("backup")
    b.add_argument("file")
    r = sub.add_parser("restore-cal")
    r.add_argument("file")
    args = ap.parse_args()
    link = Link(args.device)
    {"info": cmd_info, "monitor": cmd_monitor, "backup": cmd_backup,
     "restore-cal": cmd_restore_cal, "stick-cal": cmd_stick_cal}[args.cmd](link, args)


if __name__ == "__main__":
    main()
