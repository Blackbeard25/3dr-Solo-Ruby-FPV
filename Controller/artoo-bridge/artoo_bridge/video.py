"""RTP video fan-out.

Receives the link's RTP/H.264 stream (wfb-ng/OpenIPC: 127.0.0.1:5600) and
re-sends every datagram to
  - fixed destinations (e.g. the local HDMI player on 127.0.0.1:5601), and
  - every ground station currently talking MAVLink to us, on UDP 5600:
    QGroundControl's default "UDP h.264 video stream" port, so a phone or PC
    on the controller's WiFi hotspot / USB tether gets video automatically.
"""

import asyncio
import logging

log = logging.getLogger("video")


class VideoFanout(asyncio.DatagramProtocol):
    def __init__(self, listen, forwards, peer_source=None, gcs_port=5600):
        self.listen = listen
        self.forwards = list(forwards)
        self.peer_source = peer_source      # callable -> iterable of peer IPs
        self.gcs_port = gcs_port
        self.transport = None
        self.packets = 0
        self._dests = []
        self._refresh = 0

    async def start(self):
        loop = asyncio.get_running_loop()
        self.transport, _ = await loop.create_datagram_endpoint(lambda: self, local_addr=self.listen)
        log.info("video: %s:%d -> %s (+ GCS peers on :%d)", *self.listen,
                 ", ".join("%s:%d" % f for f in self.forwards) or "-", self.gcs_port)

    def destinations(self):
        dests = list(self.forwards)
        if self.peer_source:
            for ip in sorted(set(self.peer_source())):
                d = (ip, self.gcs_port)
                if d not in dests and d != self.listen:
                    dests.append(d)
        return [d for d in dests if d != self.listen]

    def datagram_received(self, data, addr):
        self.packets += 1
        if self._refresh <= 0:              # peer list changes slowly
            self._dests = self.destinations()
            self._refresh = 100
        self._refresh -= 1
        for d in self._dests:
            self.transport.sendto(data, d)

    def error_received(self, exc):
        log.debug("video: %s", exc)
