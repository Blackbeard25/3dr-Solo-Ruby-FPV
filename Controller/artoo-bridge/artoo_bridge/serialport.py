"""Raw, non-blocking serial ports without pyserial.

Supports the standard termios rates plus arbitrary rates (e.g. 400000 /
420000 for CRSF) through the Linux termios2 / BOTHER interface.
"""

import array
import fcntl
import os
import struct
import termios

_STD = {getattr(termios, "B%d" % r): r for r in (
    50, 75, 110, 134, 150, 200, 300, 600, 1200, 1800, 2400, 4800, 9600, 19200,
    38400, 57600, 115200, 230400, 460800, 500000, 576000, 921600, 1000000,
    1152000, 1500000, 2000000) if hasattr(termios, "B%d" % r)}
_RATE = {v: k for k, v in _STD.items()}

# asm-generic ioctl numbers (arm, arm64, x86, riscv): _IOR('T', 0x2A, termios2)
TCGETS2 = 0x802C542A
TCSETS2 = 0x402C542B
BOTHER = 0o010000
CBAUD = 0o010017


def open_serial(path: str, baud: int) -> int:
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        attrs = termios.tcgetattr(fd)
        iflag, oflag, cflag, lflag = 0, 0, termios.CS8 | termios.CREAD | termios.CLOCAL, 0
        speed = _RATE.get(baud, termios.B38400)
        attrs[0:6] = [iflag, oflag, cflag | speed, lflag, speed, speed]
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        if baud not in _RATE:
            _set_custom_baud(fd, baud)
        termios.tcflush(fd, termios.TCIOFLUSH)
    except termios.error:
        # not a tty (e.g. a FIFO in tests) - fine, just use it raw
        pass
    return fd


def _set_custom_baud(fd: int, baud: int):
    # struct termios2 { tcflag_t c_iflag, c_oflag, c_cflag, c_lflag; cc_t c_line;
    #                   cc_t c_cc[19]; speed_t c_ispeed, c_ospeed; }  -> 44 bytes
    buf = array.array("B", [0] * 44)
    fcntl.ioctl(fd, TCGETS2, buf, True)
    iflag, oflag, cflag, lflag = struct.unpack_from("<4I", buf, 0)
    cflag = (cflag & ~CBAUD) | BOTHER
    struct.pack_into("<4I", buf, 0, iflag, oflag, cflag, lflag)
    struct.pack_into("<2I", buf, 36, baud, baud)
    fcntl.ioctl(fd, TCSETS2, buf)
