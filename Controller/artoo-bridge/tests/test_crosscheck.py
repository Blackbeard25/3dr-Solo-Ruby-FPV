"""Cross-implementation checks: firmware C++ vs Python, Python vs pymavlink."""

import os
import random
import shutil
import struct
import subprocess
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from artoo_bridge import crsf                                        # noqa: E402
from artoo_bridge.mavlink_lite import MSGS, Packer, Parser, to_v1   # noqa: E402

FW = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..", "firmware", "artoo", "src"))

HARNESS = r"""
#include "crsf.h"
#include <stdio.h>
int main() {
    unsigned n; uint16_t pwm[16]; uint8_t out[32];
    while (scanf("%u", &n) == 1) {
        for (unsigned i = 0; i < 16; ++i) scanf("%hu", &pwm[i]);
        unsigned len = Crsf::packRcFrame(out, pwm, n);
        for (unsigned i = 0; i < len; ++i) printf("%02x", out[i]);
        printf("\n");
    }
}
"""


@unittest.skipUnless(shutil.which("g++") and os.path.isdir(FW), "needs g++ and firmware tree")
class FirmwareCrsfMatchesPython(unittest.TestCase):
    def test_random_frames(self):
        with tempfile.TemporaryDirectory() as d:
            src = os.path.join(d, "h.cpp")
            exe = os.path.join(d, "h")
            open(src, "w").write(HARNESS)
            # crsf.cpp's pure helpers build on the host; the STM32 parts are
            # behind ARTOO_CRSF_OUT, which stays 0 here.
            subprocess.check_call(["g++", "-std=gnu++11", "-I" + FW, "-I" + os.path.join(FW, "stm32"),
                                   "-DARTOO_CRSF_OUT=0", src, os.path.join(FW, "crsf.cpp"), "-o", exe])
            rnd = random.Random(1)
            cases = [[1500] * 16, [1000] * 16, [2000] * 16, [800, 2200] * 8]
            cases += [[rnd.randint(900, 2100) for _ in range(16)] for _ in range(200)]
            stdin = "".join("16 " + " ".join(map(str, c)) + "\n" for c in cases)
            out = subprocess.run([exe], input=stdin, capture_output=True, text=True, check=True).stdout
            for c, line in zip(cases, out.split()):
                self.assertEqual(bytes.fromhex(line), crsf.rc_frame(c), c)


try:
    from pymavlink.dialects.v10 import ardupilotmega as mav1
    from pymavlink.dialects.v20 import ardupilotmega as mav2
except ImportError:              # pragma: no cover
    mav1 = mav2 = None


class _Sink:
    def write(self, b):
        pass


@unittest.skipUnless(mav2, "pymavlink not installed")
class MavlinkAgainstPymavlink(unittest.TestCase):
    def decode(self, dialect, data):
        m = dialect.MAVLink(_Sink())
        m.robust_parsing = True
        msgs = m.parse_buffer(data)
        self.assertTrue(msgs, "pymavlink could not decode %s" % data.hex())
        return msgs[0]

    def test_table_matches_pymavlink(self):
        for mid, (crc, v1len, full) in MSGS.items():
            cls = mav2.mavlink_map[mid]
            self.assertEqual(crc, cls.crc_extra, cls.__name__)
            self.assertEqual(full, cls.unpacker.size, cls.__name__)
            self.assertEqual(v1len, mav1.mavlink_map[mid].unpacker.size, cls.__name__)

    def test_rc_override_v2_16ch(self):
        p = Packer(255, 6, 2)
        ch = list(range(1001, 1017))
        m = self.decode(mav2, p.rc_override(ch, 1, 1))
        self.assertEqual(m.get_type(), "RC_CHANNELS_OVERRIDE")
        self.assertEqual([getattr(m, "chan%d_raw" % i) for i in range(1, 17)], ch)
        self.assertEqual((m.get_srcSystem(), m.target_system), (255, 1))

    def test_rc_override_v1(self):
        m = self.decode(mav1, Packer(255, 6, 1).rc_override([1100] * 16))
        self.assertEqual(m.chan8_raw, 1100)

    def test_heartbeat_and_radio_status(self):
        p = Packer(255, 6, 2)
        self.assertEqual(self.decode(mav2, p.heartbeat()).get_type(), "HEARTBEAT")
        m = self.decode(mav1, p.radio_status(-60, -61))
        self.assertEqual((m.get_srcSystem(), m.get_srcComponent()), (10, 0))
        self.assertEqual(struct.unpack("b", bytes([m.remrssi]))[0], -61)

    def test_v2_to_v1_downconvert(self):
        src = mav2.MAVLink(_Sink(), srcSystem=1, srcComponent=1)
        src.WIRE_PROTOCOL_VERSION = "2.0"
        msgs = [
            src.sys_status_encode(1, 2, 3, 500, 12000, -1, 87, 0, 0, 0, 0, 0, 0),
            src.heartbeat_encode(2, 3, 81, 5, 4),
            src.statustext_encode(4, b"PreArm: hello"),
            src.vfr_hud_encode(0.0, 0.0, 90, 0, 0.0, 0.0),           # all-zero tail
            src.gps_raw_int_encode(0, 3, 1, 2, 3, 100, 100, 0, 0, 9),
        ]
        stream = b"".join(m.pack(src) for m in msgs)
        frames = Parser().feed(b"\x00junk" + stream)
        self.assertEqual(len(frames), len(msgs))
        for orig, f in zip(msgs, frames):
            self.assertEqual(f.version, 2)
            v1 = to_v1(f)
            self.assertEqual(v1[0], 0xFE)
            d = self.decode(mav1, v1)
            self.assertEqual(d.get_type(), orig.get_type())
            for field in mav1.mavlink_map[orig.get_msgId()].fieldnames:
                self.assertEqual(getattr(d, field), getattr(orig, field), (orig.get_type(), field))

    def test_parser_rejects_corrupt_crc(self):
        good = Packer().heartbeat()
        bad = bytearray(good)
        bad[-1] ^= 0xFF
        frames = Parser().feed(bytes(bad) + good)
        self.assertEqual(len(frames), 1)


if __name__ == "__main__":
    unittest.main()
