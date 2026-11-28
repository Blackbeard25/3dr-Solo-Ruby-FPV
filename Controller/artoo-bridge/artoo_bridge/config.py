"""Configuration (INI file, see artoo-bridge.conf.example)."""

import configparser
from dataclasses import dataclass, field
from typing import Dict, List, Optional


def _list(s: str) -> List[str]:
    return [x.strip() for x in s.replace("\n", ",").split(",") if x.strip()]


def _addr(s: str, default_port: int):
    host, _, port = s.rpartition(":")
    if not host:
        return s, default_port
    return host, int(port)


@dataclass
class Config:
    # [stm32]
    stm32_device: str = "/dev/ttyS2"
    stm32_baud: int = 115200
    units: str = "metric"
    shot_text: str = "RubyFPV"
    shutdown_cmd: str = "systemctl poweroff"
    # [rc]
    rc_backends: List[str] = field(default_factory=lambda: ["mavlink"])
    rc_order: List[int] = field(default_factory=lambda: list(range(1, 17)))
    mavlink_rc_channels: int = 16
    sololink_udp: tuple = ("127.0.0.1", 5005)
    udp16: tuple = ("127.0.0.1", 5100)
    crsf_device: str = "/dev/ttyS3"
    crsf_baud: int = 400000
    uinput_name: str = "3DR Solo Controller"
    # [mavlink]
    vehicle: List[str] = field(default_factory=lambda: ["udp-server:127.0.0.1:14560"])
    gcs: List[str] = field(default_factory=lambda: ["udp-server:0.0.0.0:14550",
                                                    "tcp-server:0.0.0.0:5760"])
    sysid: int = 255
    compid: int = 6
    target_sysid: int = 1
    target_compid: int = 1
    mavlink_version: int = 2
    heartbeat: bool = True
    request_streams_hz: int = 0
    rssi_cmd: Optional[str] = None
    # [video]
    video_listen: Optional[tuple] = None
    video_forward: List[tuple] = field(default_factory=list)
    video_to_gcs: bool = True
    video_gcs_port: int = 5600
    # [buttons]
    buttons: Dict[str, str] = field(default_factory=dict)


def load(path: Optional[str]) -> Config:
    c = Config()
    if not path:
        return c
    p = configparser.ConfigParser(interpolation=None, inline_comment_prefixes=(";", "#"))
    p.optionxform = str
    if not p.read(path):
        raise FileNotFoundError(path)

    s = p["stm32"] if p.has_section("stm32") else {}
    c.stm32_device = s.get("device", c.stm32_device)
    c.stm32_baud = int(s.get("baud", c.stm32_baud))
    c.units = s.get("units", c.units)
    c.shot_text = s.get("shot_text", c.shot_text)
    c.shutdown_cmd = s.get("shutdown_cmd", c.shutdown_cmd)

    r = p["rc"] if p.has_section("rc") else {}
    if "backends" in r:
        c.rc_backends = _list(r["backends"])
    if "order" in r:
        c.rc_order = [int(x) for x in _list(r["order"])]
    c.mavlink_rc_channels = int(r.get("mavlink_channels", c.mavlink_rc_channels))
    if "sololink_udp" in r:
        c.sololink_udp = _addr(r["sololink_udp"], 5005)
    if "udp16" in r:
        c.udp16 = _addr(r["udp16"], 5100)
    c.crsf_device = r.get("crsf_device", c.crsf_device)
    c.crsf_baud = int(r.get("crsf_baud", c.crsf_baud))
    c.uinput_name = r.get("uinput_name", c.uinput_name)

    m = p["mavlink"] if p.has_section("mavlink") else {}
    if "vehicle" in m:
        c.vehicle = _list(m["vehicle"])
    if "gcs" in m:
        c.gcs = _list(m["gcs"])
    c.sysid = int(m.get("sysid", c.sysid))
    c.compid = int(m.get("compid", c.compid))
    c.target_sysid = int(m.get("target_sysid", c.target_sysid))
    c.target_compid = int(m.get("target_compid", c.target_compid))
    c.mavlink_version = int(m.get("version", c.mavlink_version))
    c.heartbeat = str(m.get("heartbeat", c.heartbeat)).lower() in ("1", "true", "yes", "on")
    c.request_streams_hz = int(m.get("request_streams_hz", c.request_streams_hz))
    c.rssi_cmd = m.get("rssi_cmd", c.rssi_cmd) or None

    v = p["video"] if p.has_section("video") else {}
    if v.get("listen"):
        c.video_listen = _addr(v["listen"], 5600)
    if "forward" in v:
        c.video_forward = [_addr(x, 5600) for x in _list(v["forward"])]
    c.video_to_gcs = str(v.get("to_gcs", c.video_to_gcs)).lower() in ("1", "true", "yes", "on")
    c.video_gcs_port = int(v.get("gcs_port", c.video_gcs_port))

    if p.has_section("buttons"):
        c.buttons = dict(p["buttons"])
    return c
