"""Artoo STM32 host protocol (see docs/02-artoo-host-protocol.md).

Every packet is SLIP framed; the first byte is the message ID below and the
rest is a little-endian payload. IDs 0..26 are the stock 3DR protocol
(artoo/src/hostprotocol.h, sololink/flightcode/stm32/packetTypes.h); 27/28
are extensions added by the firmware in this repository.
"""

import enum
import struct
from dataclasses import dataclass
from typing import List, Optional

from . import slip


class MsgID(enum.IntEnum):
    NOP = 0
    DSM_CHANNELS = 1
    CALIBRATE = 2
    SYS_INFO = 3
    MAVLINK = 4
    SET_RAW_IO = 5
    RAW_IO_REPORT = 6
    PAIR_REQUEST = 7
    PAIR_CONFIRM = 8
    PAIR_RESULT = 9
    SHUTDOWN_REQUEST = 10
    PARAM_STORED_VALS = 11
    OUTPUT_TEST = 12
    BUTTON_EVENT = 13
    INPUT_REPORT = 14
    CONFIG_STICK_AXES = 15
    BUTTON_FUNCTION_CFG = 16
    SET_SHOT_INFO = 17
    UPDATER = 18
    LOCKOUT_STATE = 19
    SELF_TEST = 20
    CONFIG_SWEEP_TIME = 21
    GPIO_TEST = 22
    TEST_EVENT = 23
    SET_TELEM_UNITS = 24
    INVALID_STICK_INPUTS = 25
    SOLO_APP_CONNECTION = 26
    # --- extensions (firmware/artoo in this repo) ---
    RC_CHANNELS_EXT = 27
    HOST_EXT_CAPS = 28


class Button(enum.IntEnum):
    """Io::ButtonID - also the bit index in ButtonEvent.mask."""
    POWER = 0
    FLY = 1
    RTL = 2
    PAUSE = 3      # "Loiter" in firmware
    A = 4
    B = 5
    PRESET1 = 6
    PRESET2 = 7
    CAMERA = 8


class ButtonEvt(enum.IntEnum):
    """Button::Event"""
    PRESS = 0
    RELEASE = 1
    CLICK_RELEASE = 2
    SHORT_HOLD = 3
    HOLD = 4
    LONG_HOLD = 5
    DOUBLE_CLICK = 6
    HOLD_RELEASE = 7
    LONG_HOLD_RELEASE = 8


class Caps(enum.IntFlag):
    RC_CHANNELS_EXT = 1 << 0
    CRSF_OUT = 1 << 1
    BUTTON_SLIP_FIX = 1 << 2


class Telemunits(enum.IntEnum):
    METRIC = 0
    IMPERIAL = 1


# ---------------------------------------------------------------- decoded msgs

@dataclass
class DsmChannels:
    channels: List[int]          # 8 x PWM us: thr, roll, pitch, yaw, ch5, tilt, ch7, tilt-rate


@dataclass
class RcChannelsExt:
    channels: List[int]          # 16 x PWM us, see firmware/artoo/src/rcoutput.h


@dataclass
class InputReport:
    gimbal_y: int
    gimbal_rate: int
    battery: int                 # artoo battery level, percent


@dataclass
class ButtonEvent:
    button: int
    event: int
    mask: int

    def pressed(self, b: Button) -> bool:
        return bool(self.mask & (1 << b))


@dataclass
class SysInfo:
    unique_id: bytes
    hw_version: int
    fw_version: str


@dataclass
class HostExtCaps:
    caps: Caps


@dataclass
class MavlinkData:
    data: bytes


@dataclass
class ShutdownRequest:
    pass


@dataclass
class PairConfirm:
    device_id: str


@dataclass
class InvalidStickInputs:
    raw_id: int
    value: int
    trim: int
    min: int
    max: int


@dataclass
class Unknown:
    msg_id: int
    payload: bytes


def _cstr(b: bytes) -> str:
    return b.split(b"\0", 1)[0].decode("ascii", "replace")


def decode(frame: bytes):
    """Decode one de-SLIPed frame from the STM32."""
    if not frame:
        return None
    mid, p = frame[0], frame[1:]
    try:
        if mid == MsgID.DSM_CHANNELS and len(p) >= 16:
            return DsmChannels(list(struct.unpack_from("<8H", p)))
        if mid == MsgID.RC_CHANNELS_EXT and len(p) >= 32:
            return RcChannelsExt(list(struct.unpack_from("<16H", p)))
        if mid == MsgID.INPUT_REPORT and len(p) >= 6:
            return InputReport(*struct.unpack_from("<3H", p))
        if mid == MsgID.BUTTON_EVENT and len(p) >= 4:
            return ButtonEvent(*struct.unpack_from("<BBH", p))
        if mid == MsgID.MAVLINK:
            return MavlinkData(p)
        if mid == MsgID.SYS_INFO and len(p) >= 14:
            hw, = struct.unpack_from("<H", p, 12)
            return SysInfo(p[:12], hw, _cstr(p[14:]))
        if mid == MsgID.HOST_EXT_CAPS and len(p) >= 4:
            return HostExtCaps(Caps(struct.unpack_from("<I", p)[0]))
        if mid == MsgID.SHUTDOWN_REQUEST:
            return ShutdownRequest()
        if mid == MsgID.PAIR_CONFIRM:
            return PairConfirm(_cstr(p))
        if mid == MsgID.INVALID_STICK_INPUTS and len(p) >= 9:
            # Io::AdcID is a 1 byte enum (arm-none-eabi short enums)
            return InvalidStickInputs(*struct.unpack_from("<B4H", p))
    except struct.error:
        pass
    return Unknown(mid, p)


# ---------------------------------------------------------------- host -> stm32

def pack(mid: int, payload: bytes = b"") -> bytes:
    return slip.encode(bytes([mid]) + payload)


def mavlink(data: bytes) -> bytes:
    return pack(MsgID.MAVLINK, data)


def request_sysinfo() -> bytes:
    return pack(MsgID.SYS_INFO)


def request_ext_caps() -> bytes:
    return pack(MsgID.HOST_EXT_CAPS)


def enable_rc_ext(enable: bool = True) -> bytes:
    return pack(MsgID.RC_CHANNELS_EXT, bytes([1 if enable else 0]))


def set_telem_units(units: Telemunits) -> bytes:
    return pack(MsgID.SET_TELEM_UNITS, bytes([int(units)]))


def set_lockout(locked: bool) -> bytes:
    return pack(MsgID.LOCKOUT_STATE, bytes([1 if locked else 0]))


def set_app_connected(connected: bool) -> bytes:
    return pack(MsgID.SOLO_APP_CONNECTION, bytes([1 if connected else 0]))


def set_shot_info(text: str) -> bytes:
    return pack(MsgID.SET_SHOT_INFO, text.encode("ascii", "replace")[:31] + b"\0")


def pair_request(device_id: str) -> bytes:
    return pack(MsgID.PAIR_REQUEST, device_id.encode()[:31] + b"\0")


def pair_result(device_id: Optional[str]) -> bytes:
    return pack(MsgID.PAIR_RESULT, (device_id or "").encode()[:31] + b"\0")
