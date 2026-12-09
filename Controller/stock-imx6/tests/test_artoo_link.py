"""artoo_link (C) against the simulated STM32 on a pty, with UDP/TCP/RTSP checks.

    python3 -m unittest discover -s Controller/stock-imx6/tests
"""

import os
import pty
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import time
import tty
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "..", "artoo_link.c")
BRIDGE = os.path.join(HERE, "..", "..", "artoo-bridge")
sys.path.insert(0, BRIDGE)
sys.path.insert(0, os.path.join(BRIDGE, "tools"))
from artoo_bridge.hostproto import Button, ButtonEvt, MsgID   # noqa: E402
from artoo_bridge.mavlink_lite import Packer, Parser          # noqa: E402
from artoo_sim import SimStm32                                # noqa: E402


def free_port(kind=socket.SOCK_DGRAM):
    s = socket.socket(socket.AF_INET, kind)
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


def udp(port=0):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", port))
    s.setblocking(False)
    return s


def drain(sock):
    out = []
    try:
        while True:
            out.append(sock.recv(65536))
    except (BlockingIOError, OSError):
        pass
    return out


@unittest.skipUnless(shutil.which("cc") or shutil.which("gcc"), "no C compiler")
class ArtooLink(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.mkdtemp()
        cls.exe = os.path.join(cls.tmp, "artoo_link")
        subprocess.check_call([shutil.which("cc") or "gcc", "-O2", "-Wall", "-Werror", SRC, "-o", cls.exe])

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.tmp, ignore_errors=True)

    def test_end_to_end(self):
        master, slave = pty.openpty()
        tty.setraw(master)
        tty.setraw(slave)
        rc = udp()                 # stands in for wfb_tx RC stream input
        veh_tx = udp()             # stands in for wfb_tx MAVLink uplink input
        hdmi = udp()               # stands in for app_streamer :5550
        gcs = udp()                # a QGC instance
        rtp_client = udp()         # RTSP client's RTP port
        mav_in, vid_in = free_port(), free_port()
        gcs_port = free_port()
        tcp_port, rtsp_port = free_port(socket.SOCK_STREAM), free_port(socket.SOCK_STREAM)

        proc = subprocess.Popen(
            [self.exe, "--stm32", os.ttyname(slave),
             "--rc", "127.0.0.1:%d" % rc.getsockname()[1],
             "--mav-in", str(mav_in), "--mav-out", "127.0.0.1:%d" % veh_tx.getsockname()[1],
             "--gcs-port", str(gcs_port), "--tcp", str(tcp_port),
             "--video-in", str(vid_in), "--video-fwd", "127.0.0.1:%d" % hdmi.getsockname()[1],
             "--video-gcs-port", "0", "--rtsp", str(rtsp_port),
             "--shutdown", "", "--button", "a.click_release=mode:5", "--stats-stdin"],
            stdin=subprocess.PIPE, stderr=subprocess.PIPE)
        try:
            self._run(proc, master, rc, veh_tx, hdmi, gcs, rtp_client, mav_in, vid_in, gcs_port,
                      tcp_port, rtsp_port)
        finally:
            proc.kill()
            err = proc.communicate()[1].decode(errors="replace")
            os.close(master)
            os.close(slave)
            if self._outcome.errors if hasattr(self._outcome, "errors") else False:
                print(err)

    def _run(self, proc, master, rc, veh_tx, hdmi, gcs, rtp_client, mav_in, vid_in, gcs_port,
             tcp_port, rtsp_port):
        sim = SimStm32(master, ext=False, verbose=False)
        ap = Packer(sysid=1, compid=1, version=2)
        gimbal = Packer(sysid=1, compid=154, version=2)
        gcs_pk = Packer(sysid=200, compid=190, version=2)
        veh_feed = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        time.sleep(0.3)

        tcp = socket.create_connection(("127.0.0.1", tcp_port))
        tcp.setblocking(False)

        # RTSP handshake
        rt = socket.create_connection(("127.0.0.1", rtsp_port), timeout=2)
        url = "rtsp://127.0.0.1:%d/solo" % rtsp_port

        def rtsp(req):
            rt.sendall(req.encode())
            data = b""
            while b"\r\n\r\n" not in data:
                data += rt.recv(4096)
            head, _, body = data.partition(b"\r\n\r\n")
            for line in head.split(b"\r\n"):
                if line.lower().startswith(b"content-length:"):
                    n = int(line.split(b":")[1])
                    while len(body) < n:
                        body += rt.recv(4096)
            return head.decode(), body.decode()

        h, _ = rtsp("OPTIONS %s RTSP/1.0\r\nCSeq: 1\r\n\r\n" % url)
        self.assertIn("200 OK", h)
        self.assertIn("CSeq: 1", h)
        h, sdp = rtsp("DESCRIBE %s RTSP/1.0\r\nCSeq: 2\r\nAccept: application/sdp\r\n\r\n" % url)
        self.assertIn("H264/90000", sdp)
        cport = rtp_client.getsockname()[1]
        h, _ = rtsp("SETUP %s/track0 RTSP/1.0\r\nCSeq: 3\r\nTransport: RTP/AVP;unicast;client_port=%d-%d\r\n\r\n"
                    % (url, cport, cport + 1))
        self.assertIn("client_port=%d" % cport, h)
        session = [l for l in h.split("\r\n") if l.startswith("Session:")][0].split(":")[1].strip()
        h, _ = rtsp("PLAY %s RTSP/1.0\r\nCSeq: 4\r\nSession: %s\r\n\r\n" % (url, session))
        self.assertIn("200 OK", h)

        rc_pkts, vframes, gframes, tframes = [], [], [], []
        vrx, grx, trx = Parser(), Parser(), Parser()
        hdmi_pkts, rtp_pkts = [], []
        for i in range(90):
            sim.tick()
            sim.poll(0)
            if i == 30:
                sim.press(Button.A, ButtonEvt.CLICK_RELEASE, 0)
                # one second of wfb_rx stats
                # idle video receiver (no camera) + live MAVLink receiver, as solo-wfb-gs.sh pipes them
                proc.stdin.write(b"1000\tPKT\t0:0:0:0:0:0:0:0:0:0:0:0:0\n"
                                 b"1000\tRX_ANT\t2437:1:20\t0\t50:-70:-62:-55:10:20:30\n"
                                 b"1000\tPKT\t50:50:0:1:50:50:2:3:0:0:0:0:0\n")
                proc.stdin.flush()
            veh_feed.sendto(ap.heartbeat(), ("127.0.0.1", mav_in))
            veh_feed.sendto(gimbal.heartbeat(), ("127.0.0.1", mav_in))
            gcs.sendto(gcs_pk.heartbeat(), ("127.0.0.1", gcs_port))
            veh_feed.sendto(b"\x80\x60" + bytes([0, i]) + b"x" * 100, ("127.0.0.1", vid_in))
            time.sleep(0.02)
            rc_pkts += drain(rc)
            for d in drain(veh_tx):
                vframes += vrx.feed(d)
            for d in drain(gcs):
                gframes += grx.feed(d)
            try:
                while True:
                    d = tcp.recv(65536)
                    if not d:
                        break
                    tframes += trx.feed(d)
            except BlockingIOError:
                pass
            hdmi_pkts += drain(hdmi)
            rtp_pkts += drain(rtp_client)
            sim.poll(0)
        rt.close()
        tcp.close()

        ids = [m for m, _ in sim.rx_msgs]
        self.assertIn(MsgID.SYS_INFO, ids)
        self.assertIn(MsgID.SET_SHOT_INFO, ids)
        self.assertIn(MsgID.SOLO_APP_CONNECTION, ids)

        # RC: stock SoloLink 26-byte packets, sticks from the sim
        self.assertGreater(len(rc_pkts), 30)
        self.assertTrue(all(len(p) == 26 for p in rc_pkts))
        seqs = [struct.unpack_from("<H", p, 8)[0] for p in rc_pkts]
        self.assertEqual(seqs, list(range(seqs[0], seqs[0] + len(seqs))))
        ch = struct.unpack_from("<8H", rc_pkts[-1], 10)
        self.assertEqual(ch[0], 1000)
        self.assertTrue(1100 <= ch[1] <= 1900)
        ts = struct.unpack_from("<Q", rc_pkts[-1])[0]
        self.assertLess(abs(ts / 1e6 - time.time()), 5)

        # artoo display gets the autopilot + gimbal as v1 sysid 1, and RADIO_STATUS from sysid 10
        hb = [f for f in sim.mav_frames if f.msgid == 0]
        self.assertTrue(hb)
        self.assertTrue(all(f.version == 1 and f.sysid == 1 for f in hb))
        self.assertTrue(any(f.compid == 1 for f in hb))
        self.assertTrue(any(f.compid == 154 for f in hb))
        rs = [f for f in sim.mav_frames if f.msgid == 109]
        self.assertTrue(rs)
        self.assertEqual((rs[0].sysid, rs[0].compid), (10, 0))
        self.assertIn(-62, [struct.unpack_from("<b", f.payload, 4)[0] for f in rs])

        # uplink: GCS heartbeat (UDP) + our own heartbeat + SET_MODE from button A
        self.assertTrue(any(f.msgid == 0 and f.sysid == 200 for f in vframes))
        self.assertTrue(any(f.msgid == 0 and f.sysid == 255 for f in vframes))
        modes = [f for f in vframes if f.msgid == 11]
        self.assertTrue(modes)
        self.assertEqual(struct.unpack_from("<I", modes[0].payload)[0], 5)

        # downlink to UDP and TCP ground stations, raw (v2 kept)
        for frames in (gframes, tframes):
            self.assertTrue(any(f.msgid == 0 and f.sysid == 1 and f.version == 2 for f in frames))
        self.assertTrue(any(f.msgid == 109 and f.sysid == 3 for f in gframes))

        # video: forwarded to the HDMI pipeline and to the RTSP client, unchanged
        self.assertGreater(len(hdmi_pkts), 30)
        self.assertGreater(len(rtp_pkts), 20)
        self.assertEqual(rtp_pkts[-1][:2], b"\x80\x60")
        self.assertEqual(len(rtp_pkts[-1]), 104)


    def test_requests_streams_without_gcs(self):
        """With no GCS connected, artoo_link asks the autopilot for telemetry streams."""
        veh_tx = udp()
        mav_in = free_port()
        proc = subprocess.Popen(
            [self.exe, "--stm32", "/nonexistent", "--mav-in", str(mav_in),
             "--mav-out", "127.0.0.1:%d" % veh_tx.getsockname()[1], "--gcs-port", "0", "--tcp", "0",
             "--video-in", "0", "--rtsp", "0", "--rc", "127.0.0.1:9", "--shutdown", ""],
            stderr=subprocess.DEVNULL)
        try:
            ap = Packer(sysid=1, compid=1, version=2)
            feed = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            frames, rx = [], Parser()
            for _ in range(25):
                feed.sendto(ap.heartbeat(), ("127.0.0.1", mav_in))
                time.sleep(0.1)
                for d in drain(veh_tx):
                    frames += rx.feed(d)
            feed.close()
        finally:
            proc.kill()
            proc.wait()
            veh_tx.close()
        reqs = [f for f in frames if f.msgid == 66]
        streams = sorted(f.payload[4] for f in reqs)
        self.assertEqual(streams, [2, 6, 10, 11, 12])
        self.assertTrue(all(struct.unpack_from("<H", f.payload)[0] == 4 for f in reqs))


    def test_own_broadcast_is_not_a_gcs(self):
        """artoo_link must not learn its own looped-back discovery broadcast as a GCS."""
        import fcntl
        bcast = None
        probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        for name in sorted(os.listdir("/sys/class/net")):
            if name == "lo":
                continue
            try:
                b = fcntl.ioctl(probe.fileno(), 0x8919, struct.pack("256s", name.encode()))  # SIOCGIFBRDADDR
            except OSError:
                continue
            addr = socket.inet_ntoa(b[20:24])
            if addr != "0.0.0.0":
                bcast = addr
                break
        probe.close()
        if not bcast:
            self.skipTest("no interface with a broadcast address")
        veh_tx = udp()
        mav_in, gcs_port = free_port(), free_port()
        proc = subprocess.Popen(
            [self.exe, "--stm32", "/nonexistent", "--mav-in", str(mav_in),
             "--mav-out", "127.0.0.1:%d" % veh_tx.getsockname()[1], "--gcs-port", str(gcs_port),
             "--gcs-bcast", "%s:%d" % (bcast, gcs_port), "--tcp", "0", "--video-in", "0", "--rtsp", "0",
             "--rc", "127.0.0.1:9", "--shutdown", ""],
            stderr=subprocess.PIPE)
        try:
            ap = Packer(sysid=1, compid=1, version=2)
            feed = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            frames, rx = [], Parser()
            for _ in range(20):
                feed.sendto(ap.heartbeat(), ("127.0.0.1", mav_in))
                time.sleep(0.1)
                for d in drain(veh_tx):
                    frames += rx.feed(d)
            feed.close()
        finally:
            proc.kill()
            err = proc.communicate()[1].decode(errors="replace")
            veh_tx.close()
        self.assertNotIn("gcs peer", err)
        # nothing from the vehicle is echoed back to it, and streams are requested (no GCS)
        self.assertFalse([f for f in frames if f.sysid == 1])
        self.assertTrue([f for f in frames if f.msgid == 66])


if __name__ == "__main__":
    unittest.main()
