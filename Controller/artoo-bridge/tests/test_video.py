import asyncio
import os
import socket
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from artoo_bridge.video import VideoFanout   # noqa: E402


def sock():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    s.setblocking(False)
    return s


class VideoTest(unittest.TestCase):
    def test_fanout_to_forward_and_peers(self):
        async def run():
            fwd, peer = sock(), sock()
            listen = sock()
            laddr = listen.getsockname()
            listen.close()
            # peer_source returns the GCS IP; the GCS video port is the peer socket's port
            v = VideoFanout(laddr, [fwd.getsockname()], lambda: ["127.0.0.1"], peer.getsockname()[1])
            await v.start()
            # a destination equal to our own listen address must never be used (loop)
            self.assertNotIn(laddr, v.destinations())
            tx = sock()
            for i in range(5):
                tx.sendto(b"rtp%d" % i, laddr)
            await asyncio.sleep(0.1)
            got_f = [fwd.recv(100) for _ in range(5)]
            got_p = [peer.recv(100) for _ in range(5)]
            v.transport.close()
            return got_f, got_p

        f, p = asyncio.run(run())
        self.assertEqual(f, [b"rtp%d" % i for i in range(5)])
        self.assertEqual(p, f)


if __name__ == "__main__":
    unittest.main()
