"""artoo-bridge main application.

    STM32 (sticks, buttons, LCD) <--SLIP/UART--> artoo-bridge <--> RC backends
                                                      |
                                    vehicle MAVLink <-+-> GCS (QGC / Mission Planner)
"""

import argparse
import asyncio
import logging
import shlex
import struct
import time

from . import __version__, endpoints, hostproto, rc, slip
from .config import Config, load
from .hostproto import Button, ButtonEvt, Caps, MsgID
from .mavlink_lite import ARTOO_WANTS, Packer, Parser, to_v1
from .video import VideoFanout

log = logging.getLogger("bridge")

STM32_SILENCE_REINIT = 2.0      # s without STM32 traffic -> redo host handshake
RC_STALE = 0.5                  # s without RC frames -> report RC lost
APP_CONN_TIMEOUT = 5.0
GIMBAL_COMPID = 154
ARTOO_SOLO_SYSID = 1            # artoo only accepts autopilot msgs from sysid 1


class Bridge:
    def __init__(self, cfg: Config):
        self.cfg = cfg
        self.packer = Packer(cfg.sysid, cfg.compid, cfg.mavlink_version)
        self.stm32 = endpoints.Serial("stm32", cfg.stm32_device, cfg.stm32_baud)
        self.stm32.on_data = self._on_stm32_bytes
        self.slip = slip.Decoder()
        self.stm32_mav = Parser()

        self.vehicle = [endpoints.parse(s, "vehicle:" + s) for s in cfg.vehicle]
        self.gcs = [endpoints.parse(s, "gcs:" + s) for s in cfg.gcs]
        self.parsers = {}
        for ep in self.vehicle:
            ep.on_data = self._on_vehicle_bytes
        for ep in self.gcs:
            ep.on_data = self._on_gcs_bytes

        self.video = None
        if cfg.video_listen:
            self.video = VideoFanout(cfg.video_listen, cfg.video_forward,
                                     self._gcs_peer_ips if cfg.video_to_gcs else None,
                                     cfg.video_gcs_port)

        self.backends = []
        self.caps = Caps(0)
        self.rc_ext = False
        self.button_mask = 0
        self.last_stm32_rx = 0.0
        self.last_rc = 0.0
        self.rc_lost_reported = True
        self.last_gcs_rx = 0.0
        self.app_conn = None
        self.last_vehicle_hb = 0.0
        self.last_sys_status = 0.0
        self.sysinfo = None
        self.rc_frames = 0

    # ------------------------------------------------------------ setup
    def _make_backends(self):
        c = self.cfg
        for name in c.rc_backends:
            try:
                if name == "mavlink":
                    b = rc.MavlinkOverride(self, c.mavlink_rc_channels)
                elif name == "sololink_udp":
                    b = rc.SoloLinkUdp(*c.sololink_udp)
                elif name == "crsf":
                    b = rc.CrsfSerial(c.crsf_device, c.crsf_baud)
                elif name == "uinput":
                    b = rc.Uinput(c.uinput_name)
                elif name == "udp16":
                    b = rc.Udp16(*c.udp16)
                elif name in ("none", ""):
                    continue
                else:
                    raise ValueError("unknown rc backend %r" % name)
                self.backends.append(b)
                log.info("rc backend: %s", b.name)
            except Exception as e:      # keep the rest of the bridge alive
                log.error("rc backend %s failed: %s", name, e)

    async def run(self):
        self._make_backends()
        await self.stm32.start()
        for ep in self.vehicle + self.gcs:
            await ep.start()
        if self.video:
            await self.video.start()
        await self._housekeeping()

    def _gcs_peer_ips(self):
        """IPs of ground stations currently connected to a GCS endpoint."""
        for ep in self.gcs:
            for addr in getattr(ep, "peers", {}):
                yield addr[0]
            for w in getattr(ep, "clients", ()):
                peer = w.get_extra_info("peername")
                if peer:
                    yield peer[0]

    # ------------------------------------------------------------ STM32
    def _stm32_send(self, pkt: bytes):
        self.stm32.write(pkt)

    def _stm32_handshake(self):
        log.info("stm32: host handshake")
        units = (hostproto.Telemunits.IMPERIAL if self.cfg.units.startswith("imp")
                 else hostproto.Telemunits.METRIC)
        self._stm32_send(hostproto.request_sysinfo())
        self._stm32_send(hostproto.request_ext_caps())
        self._stm32_send(hostproto.set_telem_units(units))
        self._stm32_send(hostproto.set_lockout(False))
        if self.cfg.shot_text:
            self._stm32_send(hostproto.set_shot_info(self.cfg.shot_text))
        self.app_conn = None

    def _on_stm32_bytes(self, data, ep):
        self.last_stm32_rx = time.monotonic()
        for frame in self.slip.feed(data):
            self._on_stm32_msg(hostproto.decode(frame))

    def _on_stm32_msg(self, m):
        if isinstance(m, hostproto.RcChannelsExt):
            self.rc_ext = True
            self._emit_rc(m.channels)
        elif isinstance(m, hostproto.DsmChannels):
            if not self.rc_ext:
                self._emit_rc(self._synth_ext(m.channels))
        elif isinstance(m, hostproto.ButtonEvent):
            self.button_mask = m.mask
            self._on_button(m)
        elif isinstance(m, hostproto.MavlinkData):
            for f in self.stm32_mav.feed(m.data):
                self._to_vehicle(f.raw)
        elif isinstance(m, hostproto.HostExtCaps):
            self.caps = m.caps
            log.info("stm32: extension caps %s", m.caps)
            if m.caps & Caps.RC_CHANNELS_EXT:
                self._stm32_send(hostproto.enable_rc_ext(True))
        elif isinstance(m, hostproto.SysInfo):
            if self.sysinfo != m:
                log.info("stm32: hw %d fw %s id %s", m.hw_version, m.fw_version, m.unique_id.hex())
            self.sysinfo = m
        elif isinstance(m, hostproto.ShutdownRequest):
            self._on_shutdown()
        elif isinstance(m, hostproto.InvalidStickInputs):
            log.warning("stm32: invalid stick input %s", m)
        elif isinstance(m, hostproto.PairConfirm):
            log.info("stm32: pair confirm %r (ignored, no SoloLink pairing)", m.device_id)

    def _synth_ext(self, dsm):
        """Old (stock 3DR) firmware: rebuild the 16 ch layout from the 8 DSM
        channels plus the latest button mask (see rcoutput.h)."""
        order = (Button.A, Button.B, Button.PAUSE, Button.PRESET1,
                 Button.PRESET2, Button.CAMERA, Button.FLY, Button.RTL)
        return list(dsm[:8]) + [2000 if self.button_mask & (1 << b) else 1000 for b in order]

    def _emit_rc(self, channels):
        self.last_rc = time.monotonic()
        self.rc_frames += 1
        if self.rc_lost_reported:
            log.info("rc: receiving stick data")
            self.rc_lost_reported = False
        out = rc.reorder(channels, self.cfg.rc_order)
        for b in self.backends:
            b.send(out)

    def _on_button(self, ev):
        try:
            key = "%s.%s" % (Button(ev.button).name.lower(), ButtonEvt(ev.event).name.lower())
        except ValueError:
            return
        log.debug("button %s mask=0x%03x", key, ev.mask)
        action = self.cfg.buttons.get(key)
        if action:
            log.info("button %s -> %s", key, action)
            self._run_action(action)

    def _run_action(self, action: str):
        kind, _, arg = action.partition(":")
        if kind == "exec":
            asyncio.get_running_loop().create_task(self._exec(arg))
        elif kind == "cmd":
            # cmd:COMMAND_ID:p1,p2,...,p7  -> COMMAND_LONG to the autopilot
            cid, _, params = arg.partition(":")
            p = [float(x) for x in params.split(",") if x.strip()] if params else []
            p = (p + [0.0] * 7)[:7]
            payload = struct.pack("<7fHBBB", *p, int(cid), self.cfg.target_sysid,
                                  self.cfg.target_compid, 0)
            self._to_vehicle(self.packer.pack(76, payload))
        elif kind == "mode":
            # ArduPilot custom mode number, e.g. mode:5 (LOITER) / mode:6 (RTL)
            payload = struct.pack("<IBB", int(arg), self.cfg.target_sysid, 1)
            self._to_vehicle(self.packer.pack(11, payload))
        else:
            log.error("unknown button action %r", action)

    async def _exec(self, cmd):
        try:
            proc = await asyncio.create_subprocess_exec(*shlex.split(cmd))
            await proc.wait()
        except OSError as e:
            log.error("exec %r: %s", cmd, e)

    def _on_shutdown(self):
        log.warning("stm32: power button shutdown request")
        if self.cfg.shutdown_cmd:
            asyncio.get_running_loop().create_task(self._exec(self.cfg.shutdown_cmd))

    # ------------------------------------------------------------ MAVLink routing
    def _parser(self, ep):
        p = self.parsers.get(ep)
        if p is None:
            p = self.parsers[ep] = Parser()
        return p

    def _to_vehicle(self, frame_bytes: bytes):
        for ep in self.vehicle:
            ep.write(frame_bytes)

    def send_rc_override(self, channels):
        self._to_vehicle(self.packer.rc_override(channels, self.cfg.target_sysid,
                                                 self.cfg.target_compid))

    def _on_vehicle_bytes(self, data, ep):
        # single source -> raw pass-through to the GCSs keeps latency minimal
        for g in self.gcs:
            g.write(data)
        for f in self._parser(ep).feed(data):
            self._vehicle_frame(f)

    def _vehicle_frame(self, f):
        now = time.monotonic()
        from_ap = f.sysid == self.cfg.target_sysid and f.compid == self.cfg.target_compid
        if from_ap and f.msgid == 0:
            self.last_vehicle_hb = now
        if from_ap and f.msgid == 1:
            self.last_sys_status = now

        if f.msgid == 109 and not from_ap:
            # link-generated RADIO_STATUS (wfb-ng injects these, so do SiK
            # radios) -> SoloLink style signal bars on the artoo screen
            self._radio_status_to_artoo(f)
            return

        if f.msgid not in ARTOO_WANTS:
            return
        if from_ap:
            v1 = to_v1(f, sysid=ARTOO_SOLO_SYSID, compid=1)
        elif f.sysid == self.cfg.target_sysid and f.compid == GIMBAL_COMPID:
            v1 = to_v1(f, sysid=ARTOO_SOLO_SYSID)
        else:
            return
        if v1:
            self._stm32_send(hostproto.mavlink(v1))

    def _radio_status_to_artoo(self, f):
        if len(f.payload) < 6:
            return
        rssi, remrssi = f.payload[4], f.payload[5]
        self._send_rssi(_to_dbm(remrssi or rssi))

    def _send_rssi(self, dbm: int):
        self._stm32_send(hostproto.mavlink(self.packer.radio_status(dbm, dbm)))

    def _on_gcs_bytes(self, data, ep):
        self.last_gcs_rx = time.monotonic()
        for f in self._parser(ep).feed(data):
            self._to_vehicle(f.raw)

    # ------------------------------------------------------------ periodic
    async def _housekeeping(self):
        tick = 0
        while True:
            now = time.monotonic()
            if now - self.last_stm32_rx > STM32_SILENCE_REINIT and tick % 2 == 0:
                self._stm32_handshake()

            if not self.rc_lost_reported and now - self.last_rc > RC_STALE:
                log.warning("rc: no stick data (sticks invalid or STM32 silent) - "
                            "far side failsafe will engage")
                self.rc_lost_reported = True

            app = now - self.last_gcs_rx < APP_CONN_TIMEOUT
            if app != self.app_conn:
                self.app_conn = app
                self._stm32_send(hostproto.set_app_connected(app))

            if tick % 2 == 0:       # 1 Hz
                if self.cfg.heartbeat:
                    self._to_vehicle(self.packer.heartbeat())
                if (self.cfg.request_streams_hz and now - self.last_vehicle_hb < 3
                        and now - self.last_sys_status > 3):
                    self._to_vehicle(self.packer.request_data_stream(
                        self.cfg.request_streams_hz, self.cfg.target_sysid, self.cfg.target_compid))
                if self.cfg.rssi_cmd:
                    asyncio.get_running_loop().create_task(self._poll_rssi())

            if tick % 60 == 0 and tick:
                log.info("stats: rc_frames=%d stm32 rx=%d tx=%d slip_bad=%d", self.rc_frames,
                         self.stm32.rx_bytes, self.stm32.tx_bytes, self.slip.malformed)
            tick += 1
            await asyncio.sleep(0.5)

    async def _poll_rssi(self):
        try:
            proc = await asyncio.create_subprocess_shell(
                self.cfg.rssi_cmd, stdout=asyncio.subprocess.PIPE)
            out, _ = await asyncio.wait_for(proc.communicate(), 2)
            self._send_rssi(int(float(out.decode().split()[0])))
        except Exception as e:
            log.debug("rssi_cmd: %s", e)


def _to_dbm(v: int) -> int:
    """RADIO_STATUS rssi fields are uint8. SoloLink/wfb-ng put signed dBm in
    them (values >= 128 once cast); SiK radios use 0..254 'RSSI units'."""
    if v >= 128:
        return v - 256
    return int(v / 1.9 - 127)


def main(argv=None):
    ap = argparse.ArgumentParser(description="3DR Solo controller (artoo) bridge v" + __version__)
    ap.add_argument("-c", "--config", default="/etc/artoo-bridge.conf")
    ap.add_argument("-v", "--verbose", action="store_true")
    args = ap.parse_args(argv)
    logging.basicConfig(level=logging.DEBUG if args.verbose else logging.INFO,
                        format="%(asctime)s %(name)s %(levelname)s %(message)s")
    cfg = load(args.config)
    try:
        asyncio.run(Bridge(cfg).run())
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
