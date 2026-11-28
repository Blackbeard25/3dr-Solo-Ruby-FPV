"""RFC 1055 SLIP framing, as used on the artoo STM32 <-> host UART."""

END = 0xC0
ESC = 0xDB
ESC_END = 0xDC
ESC_ESC = 0xDD


def encode(payload: bytes) -> bytes:
    """Frame one packet. Like artoo, a delimiter is sent before and after."""
    out = bytearray([END])
    for b in payload:
        if b == END:
            out += bytes((ESC, ESC_END))
        elif b == ESC:
            out += bytes((ESC, ESC_ESC))
        else:
            out.append(b)
    out.append(END)
    return bytes(out)


class Decoder:
    """Incremental SLIP decoder.

    Mirrors HostProtocol::task() in the firmware: bytes are discarded until
    the first END (sync), empty frames are ignored, and a bad escape is kept
    verbatim (RFC 1055 behaviour).
    """

    def __init__(self, max_len: int = 1024):
        self.max_len = max_len
        self.synced = False
        self.esc = False
        self.buf = bytearray()
        self.malformed = 0
        self.overflows = 0

    def reset(self):
        self.synced = False
        self.esc = False
        self.buf.clear()

    def feed(self, data: bytes):
        frames = []
        for b in data:
            if not self.synced:
                if b == END:
                    self.synced = True
                    self.esc = False
                    self.buf.clear()
                continue
            if self.esc:
                self.esc = False
                if b == ESC_END:
                    b = END
                elif b == ESC_ESC:
                    b = ESC
                else:
                    self.malformed += 1
                self._append(b)
                continue
            if b == END:
                if self.buf:
                    frames.append(bytes(self.buf))
                    self.buf.clear()
            elif b == ESC:
                self.esc = True
            else:
                self._append(b)
        return frames

    def _append(self, b):
        if len(self.buf) < self.max_len:
            self.buf.append(b)
        else:
            self.overflows += 1
