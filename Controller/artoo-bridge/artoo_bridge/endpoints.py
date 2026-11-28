"""asyncio byte-stream endpoints used by the MAVLink router.

Spec strings (used in the config file):
    udp-server:ADDR:PORT    bind, reply to every peer that has sent to us
    udp-client:HOST:PORT    send to HOST:PORT (broadcast allowed), accept replies
    tcp-server:ADDR:PORT    accept any number of TCP clients (e.g. Mission Planner)
    tcp-client:HOST:PORT    connect out, reconnect forever
    serial:DEVICE:BAUD      e.g. serial:/dev/ttyGS0:115200 (USB gadget to a phone/PC)
"""

import asyncio
import logging
import os
import socket
import time

from .serialport import open_serial

log = logging.getLogger("endpoint")

UDP_PEER_TIMEOUT = 10.0


class Endpoint:
    """Base: subclasses call self.on_data(bytes) and implement write()."""

    def __init__(self, name: str):
        self.name = name
        self.on_data = lambda data, ep: None
        self.rx_bytes = 0
        self.tx_bytes = 0

    async def start(self):
        raise NotImplementedError

    def write(self, data: bytes):
        raise NotImplementedError

    def close(self):
        pass

    def _rx(self, data: bytes):
        self.rx_bytes += len(data)
        self.on_data(data, self)


class _UdpProto(asyncio.DatagramProtocol):
    def __init__(self, ep):
        self.ep = ep

    def datagram_received(self, data, addr):
        self.ep._datagram(data, addr)

    def error_received(self, exc):
        log.debug("%s: %s", self.ep.name, exc)


class UdpServer(Endpoint):
    def __init__(self, name, addr, port):
        super().__init__(name)
        self.addr, self.port = addr, port
        self.peers = {}
        self.transport = None

    async def start(self):
        loop = asyncio.get_running_loop()
        self.transport, _ = await loop.create_datagram_endpoint(
            lambda: _UdpProto(self), local_addr=(self.addr, self.port), reuse_port=False)
        log.info("%s: listening udp %s:%d", self.name, self.addr, self.port)

    def _datagram(self, data, addr):
        if addr not in self.peers:
            log.info("%s: new peer %s:%d", self.name, *addr[:2])
        self.peers[addr] = time.monotonic()
        self._rx(data)

    def write(self, data):
        if not self.transport:
            return
        now = time.monotonic()
        for addr, seen in list(self.peers.items()):
            if now - seen > UDP_PEER_TIMEOUT:
                log.info("%s: peer %s:%d timed out", self.name, *addr[:2])
                del self.peers[addr]
                continue
            self.transport.sendto(data, addr)
            self.tx_bytes += len(data)

    def close(self):
        if self.transport:
            self.transport.close()


class UdpClient(Endpoint):
    def __init__(self, name, host, port):
        super().__init__(name)
        self.host, self.port = host, port
        self.transport = None

    async def start(self):
        loop = asyncio.get_running_loop()
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        sock.bind(("0.0.0.0", 0))
        sock.setblocking(False)
        self.transport, _ = await loop.create_datagram_endpoint(lambda: _UdpProto(self), sock=sock)
        log.info("%s: sending udp to %s:%d", self.name, self.host, self.port)

    def _datagram(self, data, addr):
        self._rx(data)

    def write(self, data):
        if self.transport:
            self.transport.sendto(data, (self.host, self.port))
            self.tx_bytes += len(data)

    def close(self):
        if self.transport:
            self.transport.close()


class TcpServer(Endpoint):
    def __init__(self, name, addr, port):
        super().__init__(name)
        self.addr, self.port = addr, port
        self.clients = set()
        self.server = None

    async def start(self):
        self.server = await asyncio.start_server(self._client, self.addr, self.port)
        log.info("%s: listening tcp %s:%d", self.name, self.addr, self.port)

    async def _client(self, reader, writer):
        peer = writer.get_extra_info("peername")
        log.info("%s: client %s connected", self.name, peer)
        self.clients.add(writer)
        try:
            while True:
                data = await reader.read(4096)
                if not data:
                    break
                self._rx(data)
        except (ConnectionError, OSError):
            pass
        finally:
            self.clients.discard(writer)
            writer.close()
            log.info("%s: client %s gone", self.name, peer)

    def write(self, data):
        for w in list(self.clients):
            if w.transport.get_write_buffer_size() > 65536:
                continue        # slow client: drop rather than buffer forever
            w.write(data)
            self.tx_bytes += len(data)

    def close(self):
        if self.server:
            self.server.close()


class TcpClient(Endpoint):
    def __init__(self, name, host, port):
        super().__init__(name)
        self.host, self.port = host, port
        self.writer = None

    async def start(self):
        asyncio.get_running_loop().create_task(self._run())

    async def _run(self):
        while True:
            try:
                reader, self.writer = await asyncio.open_connection(self.host, self.port)
                log.info("%s: connected to %s:%d", self.name, self.host, self.port)
                while True:
                    data = await reader.read(4096)
                    if not data:
                        break
                    self._rx(data)
            except (ConnectionError, OSError) as e:
                log.debug("%s: %s", self.name, e)
            self.writer = None
            await asyncio.sleep(1.0)

    def write(self, data):
        if self.writer:
            self.writer.write(data)
            self.tx_bytes += len(data)


class Serial(Endpoint):
    def __init__(self, name, device, baud):
        super().__init__(name)
        self.device, self.baud = device, baud
        self.fd = None
        self.txbuf = bytearray()

    async def start(self):
        asyncio.get_running_loop().create_task(self._run())

    async def _run(self):
        loop = asyncio.get_running_loop()
        while True:
            try:
                self.fd = open_serial(self.device, self.baud)
                log.info("%s: opened %s @ %d", self.name, self.device, self.baud)
                closed = loop.create_future()

                def readable():
                    try:
                        data = os.read(self.fd, 4096)
                        if data:
                            self._rx(data)
                    except BlockingIOError:
                        pass
                    except OSError as e:
                        if not closed.done():
                            closed.set_result(e)

                loop.add_reader(self.fd, readable)
                err = await closed
                log.warning("%s: %s", self.name, err)
            except OSError as e:
                log.debug("%s: %s", self.name, e)
            self._close_fd()
            await asyncio.sleep(1.0)

    def _close_fd(self):
        if self.fd is not None:
            loop = asyncio.get_running_loop()
            loop.remove_reader(self.fd)
            loop.remove_writer(self.fd)
            os.close(self.fd)
            self.fd = None
            self.txbuf.clear()

    def write(self, data):
        if self.fd is None:
            return
        if len(self.txbuf) > 16384:
            return              # link can't keep up; drop
        was_empty = not self.txbuf
        self.txbuf += data
        self.tx_bytes += len(data)
        if was_empty:
            self._flush()

    def _flush(self):
        loop = asyncio.get_running_loop()
        try:
            n = os.write(self.fd, self.txbuf)
            del self.txbuf[:n]
        except BlockingIOError:
            pass
        except OSError:
            self.txbuf.clear()
            return
        if self.txbuf:
            loop.add_writer(self.fd, self._on_writable)
        else:
            loop.remove_writer(self.fd)

    def _on_writable(self):
        if self.fd is not None:
            self._flush()

    def close(self):
        if self.fd is not None:
            self._close_fd()


def parse(spec: str, name: str = None) -> Endpoint:
    spec = spec.strip()
    kind, _, rest = spec.partition(":")
    name = name or spec
    if kind == "serial":
        dev, _, baud = rest.rpartition(":")
        return Serial(name, dev, int(baud))
    host, _, port = rest.rpartition(":")
    port = int(port)
    cls = {"udp-server": UdpServer, "udp-client": UdpClient,
           "tcp-server": TcpServer, "tcp-client": TcpClient}.get(kind)
    if cls is None:
        raise ValueError("unknown endpoint type in %r" % spec)
    return cls(name, host, port)
