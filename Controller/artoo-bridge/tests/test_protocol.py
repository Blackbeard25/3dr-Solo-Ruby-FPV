import os
import struct
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from artoo_bridge import crsf, hostproto, rc, slip            # noqa: E402
from artoo_bridge.hostproto import Button, ButtonEvt, MsgID   # noqa: E402


class SlipTest(unittest.TestCase):
    def test_roundtrip_with_specials(self):
        payload = bytes([1, 0xC0, 2, 0xDB, 3, 0xC0, 0xDB])
        enc = slip.encode(payload)
        self.assertEqual(enc[0], slip.END)
        self.assertEqual(enc[-1], slip.END)
        self.assertNotIn(0xC0, enc[1:-1])
        self.assertEqual(slip.Decoder().feed(enc), [payload])

    def test_needs_sync_and_splits(self):
        d = slip.Decoder()
        # garbage before the first END is discarded (firmware behaviour)
        self.assertEqual(d.feed(b"\x05\x06" + slip.encode(b"\x01\x02")[1:]), [])
        self.assertEqual(d.feed(slip.encode(b"\x03")), [b"\x03"])
        stream = slip.encode(b"\x0a\x0b") + slip.encode(b"\x0c")
        out = []
        for b in stream:                       # byte-at-a-time
            out += d.feed(bytes([b]))
        self.assertEqual(out, [b"\x0a\x0b", b"\x0c"])


class HostProtoTest(unittest.TestCase):
    def test_button_event_both_presets(self):
        # mask 0x00c0 contains an END byte: the firmware fix SLIP-escapes it
        mask = (1 << Button.PRESET1) | (1 << Button.PRESET2)
        raw = bytes([MsgID.BUTTON_EVENT]) + struct.pack("<BBH", Button.PRESET2, ButtonEvt.PRESS, mask)
        frames = slip.Decoder().feed(slip.encode(raw))
        m = hostproto.decode(frames[0])
        self.assertIsInstance(m, hostproto.ButtonEvent)
        self.assertTrue(m.pressed(Button.PRESET1) and m.pressed(Button.PRESET2))

    def test_channels(self):
        dsm = [1000, 1100, 1200, 1300, 1400, 1500, 1600, 1700]
        m = hostproto.decode(bytes([MsgID.DSM_CHANNELS]) + struct.pack("<8H", *dsm))
        self.assertEqual(m.channels, dsm)
        ext = list(range(1000, 1016))
        m = hostproto.decode(bytes([MsgID.RC_CHANNELS_EXT]) + struct.pack("<16H", *ext))
        self.assertEqual(m.channels, ext)

    def test_sysinfo(self):
        p = bytes([MsgID.SYS_INFO]) + bytes(range(12)) + struct.pack("<H", 3) + b"v1.2.3"
        m = hostproto.decode(p)
        self.assertEqual((m.hw_version, m.fw_version), (3, "v1.2.3"))

    def test_ids_match_firmware_header(self):
        # keep MsgID in lock-step with firmware/artoo/src/hostprotocol.h
        here = os.path.dirname(__file__)
        hdr = os.path.join(here, "..", "..", "..", "firmware", "artoo", "src", "hostprotocol.h")
        if not os.path.exists(hdr):
            self.skipTest("firmware tree not present")
        txt = open(hdr).read()
        body = txt[txt.index("enum MsgID {") + 12:txt.index("};", txt.index("enum MsgID {"))]
        names = []
        for line in body.splitlines():
            line = line.split("//")[0].strip().rstrip(",")
            if line:
                names.append(line)
        self.assertEqual(len(names), len(MsgID))
        for i, n in enumerate(names):
            self.assertEqual(MsgID(i).name.replace("_", ""), n.upper(), (i, n))


class RcTest(unittest.TestCase):
    def test_reorder_aetr(self):
        taer = [1100, 1200, 1300, 1400] + [1500] * 12
        self.assertEqual(rc.reorder(taer, [2, 3, 1, 4])[:4], [1200, 1300, 1100, 1400])

    def test_reorder_release(self):
        ch = list(range(1001, 1017))
        self.assertEqual(rc.reorder(ch, [0, 0, 0, 0, 0, 6]), [0, 0, 0, 0, 0, 1006])

    def test_sololink_packet(self):
        pkt = rc.SoloLinkUdp.packet(7, [1000, 1500, 1500, 1500, 1000, 1500, 1000, 1500], ts_us=42)
        self.assertEqual(len(pkt), 26)                       # pixrc checks this
        ts, seq, *ch = struct.unpack("<QH8H", pkt)
        self.assertEqual((ts, seq, ch[0], ch[1]), (42, 7, 1000, 1500))


class CrsfTest(unittest.TestCase):
    def test_known_values(self):
        self.assertEqual(crsf.pwm_to_crsf(1500), 992)
        self.assertEqual(crsf.pwm_to_crsf(987), 172)   # 172 ticks == 987.5us
        self.assertEqual(crsf.pwm_to_crsf(2012), 1811)
        self.assertEqual(crsf.pwm_to_crsf(800), 172)

    def test_frame_layout_and_crc(self):
        f = crsf.rc_frame([1500] * 16)
        self.assertEqual(len(f), 26)
        self.assertEqual(f[:3], bytes([0xEE, 24, 0x16]))
        self.assertEqual(crsf.crc8(f[2:-1]), f[-1])
        # 992 = 0x3E0 in every 11-bit slot
        bits = int.from_bytes(f[3:25], "little")
        self.assertTrue(all(((bits >> (11 * i)) & 0x7FF) == 992 for i in range(16)))


if __name__ == "__main__":
    unittest.main()
