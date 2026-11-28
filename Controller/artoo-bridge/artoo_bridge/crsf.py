"""CRSF RC channel frames (ExpressLRS / TBS Crossfire TX modules).

Same algorithm as firmware/artoo/src/crsf.cpp; tests check both agree.
"""

ADDR_MODULE = 0xEE
TYPE_RC_CHANNELS = 0x16


def crc8(data: bytes) -> int:
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0xD5) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def pwm_to_crsf(us: int) -> int:
    v = int((us - 1500) * 8 / 5) + 992
    return max(172, min(1811, v))


def rc_frame(pwm) -> bytes:
    """16 channels of PWM microseconds -> 26 byte CRSF frame."""
    vals = [pwm_to_crsf(pwm[i] if i < len(pwm) else 1500) for i in range(16)]
    bits = 0
    for i, v in enumerate(vals):
        bits |= (v & 0x7FF) << (11 * i)
    payload = bits.to_bytes(22, "little")
    body = bytes([TYPE_RC_CHANNELS]) + payload
    return bytes([ADDR_MODULE, len(body) + 1]) + body + bytes([crc8(body)])
