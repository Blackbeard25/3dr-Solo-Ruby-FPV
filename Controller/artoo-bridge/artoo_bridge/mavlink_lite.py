"""Tiny dependency-free MAVLink v1/v2 framing helpers.

Only what the bridge needs: split a byte stream into frames, verify CRCs for
messages we know, build a handful of messages, and down-convert v2 frames to
v1 for the artoo STM32 (whose 2015 MAVLink library only understands v1).
"""

import struct
from dataclasses import dataclass
from typing import Dict, Optional, Tuple

STX_V1 = 0xFE
STX_V2 = 0xFD

# msgid: (crc_extra, v1 payload length, full v2 length incl. extensions)
# v1 lengths for the messages artoo parses were taken from the MAVLink
# headers bundled with the firmware (firmware/artoo/src/mavlink/c_library).
MSGS: Dict[int, Tuple[int, int, int]] = {
    0: (50, 9, 9),          # HEARTBEAT
    1: (124, 31, 43),       # SYS_STATUS
    11: (89, 6, 6),         # SET_MODE
    24: (24, 30, 52),       # GPS_RAW_INT
    33: (104, 28, 28),      # GLOBAL_POSITION_INT
    39: (254, 37, 38),      # MISSION_ITEM
    40: (230, 4, 5),        # MISSION_REQUEST
    66: (148, 6, 6),        # REQUEST_DATA_STREAM
    70: (124, 18, 38),      # RC_CHANNELS_OVERRIDE
    74: (20, 20, 20),       # VFR_HUD
    76: (152, 33, 33),      # COMMAND_LONG
    77: (143, 3, 10),       # COMMAND_ACK
    109: (185, 9, 9),       # RADIO_STATUS
    158: (134, 14, 15),     # MOUNT_STATUS
    193: (71, 22, 26),      # EKF_STATUS_REPORT
    252: (44, 18, 18),      # NAMED_VALUE_INT
    253: (83, 51, 54),      # STATUSTEXT
}

# messages the artoo display firmware actually consumes
ARTOO_WANTS = {0, 1, 11, 24, 33, 39, 74, 77, 109, 158, 193, 252, 253}

MAV_TYPE_GCS = 6
MAV_AUTOPILOT_INVALID = 8
MAV_STATE_ACTIVE = 4


def x25(data: bytes, crc: int = 0xFFFF) -> int:
    for b in data:
        tmp = b ^ (crc & 0xFF)
        tmp = (tmp ^ (tmp << 4)) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


@dataclass
class Frame:
    raw: bytes
    version: int
    seq: int
    sysid: int
    compid: int
    msgid: int
    payload: bytes
    crc_ok: Optional[bool]       # None if msgid unknown (not verifiable)

    @property
    def is_from_autopilot(self) -> bool:
        return self.compid == 1


class Parser:
    """Stream splitter. Feed bytes, get Frames. Resyncs on garbage."""

    def __init__(self):
        self.buf = bytearray()
        self.bad_crc = 0
        self.skipped = 0

    def feed(self, data: bytes):
        self.buf += data
        out = []
        while True:
            f = self._next()
            if f is None:
                break
            out.append(f)
        return out

    def _next(self) -> Optional[Frame]:
        buf = self.buf
        while buf:
            # find a start byte
            i = 0
            while i < len(buf) and buf[i] not in (STX_V1, STX_V2):
                i += 1
            if i:
                self.skipped += i
                del buf[:i]
            if not buf:
                return None
            stx = buf[0]
            if len(buf) < 2:
                return None
            plen = buf[1]
            if stx == STX_V1:
                total = 6 + plen + 2
            else:
                if len(buf) < 3:
                    return None
                signed = buf[2] & 0x01
                total = 10 + plen + 2 + (13 if signed else 0)
            if len(buf) < total:
                return None
            raw = bytes(buf[:total])
            if stx == STX_V1:
                seq, sysid, compid, msgid = raw[2], raw[3], raw[4], raw[5]
                payload = raw[6:6 + plen]
                crc_region = raw[1:6 + plen]
                crc_rx = raw[6 + plen] | (raw[7 + plen] << 8)
                version = 1
            else:
                seq, sysid, compid = raw[4], raw[5], raw[6]
                msgid = raw[7] | (raw[8] << 8) | (raw[9] << 16)
                payload = raw[10:10 + plen]
                crc_region = raw[1:10 + plen]
                crc_rx = raw[10 + plen] | (raw[11 + plen] << 8)
                version = 2
            info = MSGS.get(msgid)
            crc_ok = None
            if info is not None:
                crc_ok = x25(bytes([info[0]]), x25(crc_region)) == crc_rx
                if not crc_ok:
                    # false start byte or corruption: skip one byte, resync
                    self.bad_crc += 1
                    del buf[:1]
                    continue
            del buf[:total]
            return Frame(raw, version, seq, sysid, compid, msgid, payload, crc_ok)
        return None


class Packer:
    """Builds outgoing frames with our own sequence counter."""

    def __init__(self, sysid: int = 255, compid: int = MAV_TYPE_GCS, version: int = 2):
        self.sysid = sysid
        self.compid = compid
        self.version = version
        self.seq = 0

    def pack(self, msgid: int, payload: bytes, version: Optional[int] = None,
             sysid: Optional[int] = None, compid: Optional[int] = None) -> bytes:
        version = version or self.version
        sysid = self.sysid if sysid is None else sysid
        compid = self.compid if compid is None else compid
        crc_extra = MSGS[msgid][0]
        seq = self.seq
        self.seq = (self.seq + 1) & 0xFF
        if version == 1:
            if msgid > 255:
                raise ValueError("msgid needs MAVLink 2")
            hdr = bytes((STX_V1, len(payload), seq, sysid, compid, msgid))
        else:
            # v2 truncates trailing zero bytes (keep at least one)
            p = payload.rstrip(b"\0") or payload[:1]
            payload = p
            hdr = bytes((STX_V2, len(payload), 0, 0, seq, sysid, compid,
                         msgid & 0xFF, (msgid >> 8) & 0xFF, msgid >> 16))
        crc = x25(bytes([crc_extra]), x25(hdr[1:] + payload))
        return hdr + payload + struct.pack("<H", crc)

    # ---- message builders
    def heartbeat(self) -> bytes:
        p = struct.pack("<IBBBBB", 0, MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID, 0, MAV_STATE_ACTIVE, 3)
        return self.pack(0, p)

    def rc_override(self, channels, target_sys: int = 1, target_comp: int = 1) -> bytes:
        """RC_CHANNELS_OVERRIDE. 0 = "release this channel" in MAVLink;
        v2 carries up to 18 channels, v1 only 8."""
        ch = [int(c) & 0xFFFF for c in channels]
        n = 8 if self.version == 1 else 18
        ch = (ch + [0] * n)[:n]
        p = struct.pack("<8HBB", *ch[:8], target_sys, target_comp)
        if n > 8:
            p += struct.pack("<10H", *ch[8:18])
        return self.pack(70, p)

    def radio_status(self, rssi_dbm: int, remrssi_dbm: int, noise: int = 0,
                     rxerrors: int = 0, fixed: int = 0, txbuf: int = 100) -> bytes:
        """RADIO_STATUS as the SoloLink RSSI sender (sysid 10, compid 0) made it.

        artoo shows remrssi, interpreted as int8 dBm, as its signal bars.
        Always MAVLink v1 since its only consumer is the artoo STM32.
        """
        p = struct.pack("<HHBBBBB", rxerrors & 0xFFFF, fixed & 0xFFFF, rssi_dbm & 0xFF,
                        remrssi_dbm & 0xFF, txbuf & 0xFF, noise & 0xFF, 0)
        return self.pack(109, p, version=1, sysid=10, compid=0)

    def request_data_stream(self, rate_hz: int, target_sys: int = 1, target_comp: int = 1,
                            stream_id: int = 0, start: bool = True) -> bytes:
        p = struct.pack("<HBBBB", rate_hz, target_sys, target_comp, stream_id, 1 if start else 0)
        return self.pack(66, p)


def to_v1(frame: Frame, sysid: Optional[int] = None,
          compid: Optional[int] = None) -> Optional[bytes]:
    """Re-encode a frame as MAVLink v1 (keeps seq; sysid/compid optionally
    rewritten, e.g. because artoo only listens to sysid 1).

    Returns None if the message cannot be represented (msgid > 255 or unknown
    length). v2 payload truncation is undone by zero padding to the v1 length;
    v2 extension fields are dropped, which is exactly what a v1 parser expects.
    """
    sysid = frame.sysid if sysid is None else sysid
    compid = frame.compid if compid is None else compid
    if frame.version == 1 and sysid == frame.sysid and compid == frame.compid:
        return frame.raw
    info = MSGS.get(frame.msgid)
    if info is None or frame.msgid > 255:
        return None
    crc_extra, v1len, _ = info
    payload = (frame.payload + b"\0" * v1len)[:v1len]
    hdr = bytes((STX_V1, v1len, frame.seq, sysid, compid, frame.msgid))
    crc = x25(bytes([crc_extra]), x25(hdr[1:] + payload))
    return hdr + payload + struct.pack("<H", crc)
