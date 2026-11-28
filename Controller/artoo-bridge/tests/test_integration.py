"""End to end: simulated STM32 on a pty <-> Bridge <-> UDP vehicle + GCS."""

import asyncio
import os
import pty
import socket
import struct
import sys
import tty
import unittest

HERE = os.path.dirname(__file__)
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(HERE, "..", "tools"))
from artoo_bridge.bridge import Bridge                       # noqa: E402
from artoo_bridge.config import Config                       # noqa: E402
from artoo_bridge.hostproto import Button, ButtonEvt, MsgID  # noqa: E402
from artoo_bridge.mavlink_lite import Packer, Parser         # noqa: E402
from artoo_sim import SimStm32                               # noqa: E402


def free_udp_port():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


class Integration(unittest.TestCase):
    def run_scenario(self, ext):
        return asyncio.run(self._scenario(ext))

    async def _scenario(self, ext):
        master, slave = pty.openpty()
        tty.setraw(master)
        vport, gport = free_udp_port(), free_udp_port()
        cfg = Config(
            stm32_device=os.ttyname(slave),
            rc_backends=["mavlink"],
            vehicle=["udp-server:127.0.0.1:%d" % vport],
            gcs=["udp-server:127.0.0.1:%d" % gport],
            shutdown_cmd="",
            buttons={"a.click_release": "mode:5"},
        )
        bridge = Bridge(cfg)
        task = asyncio.create_task(bridge.run())
        sim = SimStm32(master, ext=ext, verbose=False)

        vehicle = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        vehicle.setblocking(False)
        gcs = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        gcs.setblocking(False)
        ap = Packer(sysid=1, compid=1, version=2)
        gcs_pk = Packer(sysid=200, compid=190, version=2)
        loop = asyncio.get_running_loop()
        vrx, grx = Parser(), Parser()
        vframes, gframes = [], []

        for i in range(60):                     # ~1.2 s
            sim.tick()
            sim.poll(0)
            if i == 30:
                sim.press(Button.A, ButtonEvt.CLICK_RELEASE, 0)
            # autopilot heartbeat (v2) -> should reach GCS raw and artoo as v1
            vehicle.sendto(ap.heartbeat(), ("127.0.0.1", vport))
            gcs.sendto(gcs_pk.heartbeat(), ("127.0.0.1", gport))
            await asyncio.sleep(0.02)
            for sock, parser, out in ((vehicle, vrx, vframes), (gcs, grx, gframes)):
                try:
                    while True:
                        out += parser.feed(sock.recv(4096))
                except BlockingIOError:
                    pass
            sim.poll(0)

        task.cancel()
        try:
            await task
        except asyncio.CancelledError:
            pass
        os.close(master)
        return sim, vframes, gframes

    def check_common(self, sim, vframes, gframes):
        ids = [m for m, _ in sim.rx_msgs]
        self.assertIn(MsgID.SYS_INFO, ids)
        self.assertIn(MsgID.HOST_EXT_CAPS, ids)
        # artoo got the autopilot heartbeat, down-converted to v1
        hb = [f for f in sim.mav_frames if f.msgid == 0]
        self.assertTrue(hb)
        self.assertTrue(all(f.version == 1 and f.sysid == 1 and f.compid == 1 for f in hb))
        # vehicle got RC overrides with the simulated sticks, from sysid 255
        rcs = [f for f in vframes if f.msgid == 70 and f.sysid == 255]
        self.assertGreater(len(rcs), 20)
        chans = struct.unpack_from("<8H", rcs[-1].payload.ljust(18, b"\0"))
        self.assertEqual(chans[0], 1000)                  # throttle
        self.assertTrue(1100 <= chans[1] <= 1900)          # roll sweep
        # GCS heartbeats are routed to the vehicle; bridge heartbeat too
        self.assertTrue(any(f.msgid == 0 and f.sysid == 200 for f in vframes))
        self.assertTrue(any(f.msgid == 0 and f.sysid == 255 for f in vframes))
        # autopilot traffic reaches the GCS
        self.assertTrue(any(f.msgid == 0 and f.sysid == 1 for f in gframes))
        # button action: A click -> SET_MODE 5
        modes = [f for f in vframes if f.msgid == 11]
        self.assertTrue(modes)
        self.assertEqual(struct.unpack_from("<I", modes[0].payload.ljust(6, b"\0"))[0], 5)

    def test_extended_firmware(self):
        sim, vframes, gframes = self.run_scenario(ext=True)
        self.assertTrue(sim.ext_enabled)
        self.check_common(sim, vframes, gframes)

    def test_stock_firmware(self):
        sim, vframes, gframes = self.run_scenario(ext=False)
        self.assertFalse(sim.ext_enabled)
        self.check_common(sim, vframes, gframes)


if __name__ == "__main__":
    unittest.main()
