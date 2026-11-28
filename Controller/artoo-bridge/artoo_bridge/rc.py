"""RC output backends: where the Solo stick/button values go."""

import logging
import os
import socket
import struct
import time

from . import crsf
from .serialport import open_serial

log = logging.getLogger("rc")


class Backend:
    name = "?"

    def send(self, channels):
        """channels: list of PWM microseconds, already in output order."""
        raise NotImplementedError

    def close(self):
        pass


class MavlinkOverride(Backend):
    """RC_CHANNELS_OVERRIDE over the MAVLink link (works with any link that
    carries MAVLink: RubyFPV, OpenIPC/wfb-ng, SiK, ...).

    ArduPilot accepts overrides only from SYSID_MYGCS (default 255) and
    falls back to RC failsafe RC_OVERRIDE_TIME seconds after they stop.
    """
    name = "mavlink"

    def __init__(self, router, count: int = 16):
        self.router = router
        self.count = count

    def send(self, channels):
        ch = list(channels[:self.count])
        self.router.send_rc_override(ch)


class SoloLinkUdp(Backend):
    """The stock SoloLink RC datagram (26 bytes, UDP 5005) understood by the
    `pixrc` daemon on a stock Solo iMX6, which turns it into DSM for the
    Pixhawk. Use this when the drone keeps its iMX6 and runs wfb-ng."""
    name = "sololink_udp"

    def __init__(self, host: str, port: int = 5005):
        self.addr = (host, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        # SoloLink sent RC with TOS 0xff-ish priority; low delay is what matters
        try:
            self.sock.setsockopt(socket.IPPROTO_IP, socket.IP_TOS, 0xB8)
        except OSError:
            pass
        self.seq = 0

    @staticmethod
    def packet(seq: int, channels, ts_us: int = None) -> bytes:
        ts_us = int(time.time() * 1e6) if ts_us is None else ts_us
        ch = (list(channels[:8]) + [1500] * 8)[:8]
        return struct.pack("<QH8H", ts_us, seq & 0xFFFF, *ch)

    def send(self, channels):
        try:
            self.sock.sendto(self.packet(self.seq, channels), self.addr)
        except OSError as e:
            log.debug("sololink_udp: %s", e)
        self.seq = (self.seq + 1) & 0xFFFF

    def close(self):
        self.sock.close()


class CrsfSerial(Backend):
    """CRSF frames to an ELRS/Crossfire TX module wired to an SBC UART.

    (For RC that survives a Linux crash, prefer the CRSF output built into
    the STM32 firmware instead: make CRSF_OUT=1.)
    """
    name = "crsf"

    def __init__(self, device: str, baud: int = 400000):
        self.fd = open_serial(device, baud)

    def send(self, channels):
        try:
            os.write(self.fd, crsf.rc_frame(channels))
        except (BlockingIOError, OSError):
            pass

    def close(self):
        os.close(self.fd)


class Uinput(Backend):
    """Virtual joystick for RubyFPV (or anything reading /dev/input/js*)."""
    name = "uinput"

    def __init__(self, name: str):
        from .uinput import Joystick
        self.js = Joystick(name)

    def send(self, channels):
        self.js.send(channels)

    def close(self):
        self.js.close()


class Udp16(Backend):
    """Plain 16 x uint16 LE datagram - trivial to consume from custom code
    (e.g. a script feeding RubyFPV's or another link's RC input)."""
    name = "udp16"

    def __init__(self, host: str, port: int):
        self.addr = (host, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)

    def send(self, channels):
        ch = (list(channels) + [1500] * 16)[:16]
        try:
            self.sock.sendto(struct.pack("<16H", *ch), self.addr)
        except OSError:
            pass


def reorder(channels, order):
    """order: 1-based source channel per output position.

    0 outputs the value 0, which in RC_CHANNELS_OVERRIDE means "release this
    channel to the real RC receiver" (e.g. pilot on ELRS, gimbal on artoo).
    """
    return [0 if i == 0 else (channels[i - 1] if i <= len(channels) else 1500) for i in order]
