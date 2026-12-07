# Conversion architecture: RubyFPV / OpenIPC / wfb-ng

The goal is HD video through the Solo controller, the controller as the primary flight control,
and the controller as a MAVLink hub for QGroundControl / Mission Planner on Android or a PC.

All three link stacks share one idea: put the WiFi card in monitor mode and inject raw frames
with FEC, so there is no association, no ACK/retry stalls, and the link degrades gracefully.
They differ in where they run and how much they bring with them.

| | **wfb-ng** | **OpenIPC** | **RubyFPV** |
|---|---|---|---|
| What it is | the raw link (wfb_tx/wfb_rx + Python service) | camera firmware + wfb-ng + GS images | complete system (link, OSD, RC, menus, recording) |
| Runs on the Solo's stock iMX6 + ath9k | **yes** (static build, this repo) | no (needs an OpenIPC camera SoC) | no (RPi/Radxa images) |
| Typical air hardware | anything Linux + injection card | SSC338Q/SSC30KQ camera + RTL8812AU/EU / 8733BU | RPi Zero 2W / Radxa + RTL8812AU/EU |
| Ground | any Linux (Radxa Zero 3W is common) | Radxa Zero 3W + PixelPilot | RPi / Radxa Ruby image |
| MAVLink | built-in stream, injects RADIO_STATUS | via wfb-ng | built-in telemetry link and forwarding |
| RC | over MAVLink or a custom stream | over MAVLink | own RC link (USB gamepad in, SBUS/CRSF/MAVLink out) **(verify per Ruby version)** |
| Fit with the Solo controller | **artoo-bridge** does the MAVLink, RC and video fan-out | same as wfb-ng | artoo-bridge `uinput` backend makes the Solo sticks a gamepad Ruby can read |

## The controller is the same in every option

```
   ┌──────────────────────────────── Solo controller shell ─────────────────────────────────┐
   │                                                                                         │
   │  STM32 (new artoo firmware)  ──USART1 PA9/PA10──►  SBC UART  (Radxa Zero 3W / RPi)       │
   │   sticks, buttons, LCD             115200 SLIP        │                                   │
   │   [optional] UART4 PC10 ─CRSF─► ELRS TX module        │ artoo-bridge                      │
   │                                                       │  ├─ RC  → mavlink | sololink_udp │
   │                                                       │  │        | crsf | uinput (Ruby) │
   │                                                       │  ├─ MAVLink router ⇄ link        │
   │                                                       │  │    ⇄ UDP 14550 / TCP 5760 /   │
   │                                                       │  │      USB serial → QGC / MP    │
   │                                                       │  └─ video fan-out 5600 → GCS     │
   │                                                       │                                   │
   │  HDMI out (controller port) ◄── SBC HDMI ◄── decoder  │  wfb-ng GS / OpenIPC GS / Ruby    │
   │  WiFi hotspot / USB OTG ──► phone or PC (QGC / Mission Planner)                          │
   │  RTL8812AU/EU (USB) ◄─ u.FL ─► controller antennas                                       │
   └─────────────────────────────────────────────────────────────────────────────────────────┘
```

Replacing the controller's iMX6 with an SBC is recommended for paths B and C (path A can keep it, see below). The Python 3
bridge, modern GStreamer and wfb-ng services don't run on the 2016 Yocto image, and a USB
injection card needs a USB host. The STM32 stays, with the firmware from this repo, so the
sticks, buttons, screen, battery management and power button all keep working.

## Path A: keep the Solo's iMX6, run wfb-ng on it (no new air hardware)

* **Drone:** stock iMX6 and ath9k radio. [`Drone/stock-imx6`](../Drone/stock-imx6) has a static
  ARMv7 wfb-ng build, a `serial_udp` forwarder and `solo-wfb-air.sh`. It keeps `vidlaunch`
  (HDMI → H.264) and `pixrc` (RC → DSM → Pixhawk, with its 0.4 s failsafe). It replaces the WiFi
  client and `telem_forwarder`.
* **Controller, option A0 (all stock hardware):** the controller's own iMX6 and ath9k run
  [`Controller/stock-imx6`](../Controller/stock-imx6): static `wfb_tx`/`wfb_rx`, plus `artoo_link`
  (C, replaces `stm32`/`telem_ctrl`/`app_server`). wfb-ng uses a monitor interface beside the tablet
  AP. Video goes to the controller HDMI port through the stock `app_streamer`/`hdmiout`, to RTSP
  `rtsp://10.1.1.1:8554/solo`, and to UDP 5600. MAVLink is on UDP 14550 / TCP 5760. No soldering.
* **Controller, option A1:** SBC + RTL8812AU on **2.4 GHz** (the Solo's RF front end and antennas are
  2.4 GHz), wfb-ng GS with [`Controller/wfb-ng/wifibroadcast.cfg`](../Controller/wfb-ng/wifibroadcast.cfg),
  and artoo-bridge with `rc backends = sololink_udp`.
* **Data flow:** `vidlaunch → 10.1.1.1:5550 (lo alias) → wfb_tx 0x00 ⇒ wfb_rx → 127.0.0.1:5600 → bridge fan-out → HDMI player + QGC`.
  `Pixhawk ⇄ serial_udp ⇄ wfb 0x10/0x90 ⇄ bridge ⇄ QGC/MP + artoo LCD`.
  `sticks → STM32 → bridge → 127.0.0.1:5005 → wfb 0x95 ⇒ wfb_rx → 127.0.0.1:5005 → pixrc → DSM → Pixhawk`.
* **Limits:** 2.4 GHz only. The H.264 encoder stays at about 720p / 1.8 Mbit/s with the iMX6
  VPU's latency. The ath9k has no LDPC, so stick to MCS 0–2. It's the cheapest way to get
  long-range, graceful-degradation video out of a stock Solo.

## Path B: OpenIPC air unit (best latency per dollar)

* **Drone:** an OpenIPC camera (e.g. SSC338Q + IMX415) with RTL8812AU/EU at 5.8 GHz, mounted on
  the gimbal or in place of the GoPro. Its UART goes to a free Pixhawk TELEM port (ArduPilot
  `SERIALx_PROTOCOL=2`, 115200). The Solo's iMX6 can stay unpowered, or be removed if you supply
  the Pixhawk RC another way. The 5.8 GHz antennas are new.
* **Controller:** Radxa Zero 3W, OpenIPC GS image (wfb-ng + PixelPilot for HDMI), artoo-bridge
  with `vehicle = udp-server:127.0.0.1:14560`, `[gs_mavlink] peer = 'connect://127.0.0.1:14560'`
  and `rc backends = mavlink`.
* **RC:** RC_CHANNELS_OVERRIDE at 50 Hz over the MAVLink stream (see
  [05](05-ardupilot-setup.md) for `SYSID_MYGCS`, `RC_OVERRIDE_TIME` and failsafe), or a separate
  ELRS link from the STM32's CRSF output.

## Path C: RubyFPV

* **Drone:** RPi Zero 2W / Radxa + camera + RTL8812AU/EU running the Ruby vehicle image, with a
  Ruby telemetry UART to the Pixhawk.
* **Controller:** Ruby controller image on the SBC. artoo-bridge runs alongside:
  * `rc backends = uinput`. The Solo sticks show up as `/dev/input/js*` ("3DR Solo Controller").
    Select it in Ruby's RC/joystick menu and let Ruby send RC over its link and output
    SBUS/CRSF/MAVLink to the FC **(verify the menu names on your Ruby version)**.
  * MAVLink: point `[mavlink] vehicle` at wherever Ruby's controller forwards vehicle telemetry
    (a UDP port, or a UART looped to another UART), so the artoo LCD and external GCSs get
    telemetry. Leave `[video] listen` empty, because Ruby drives HDMI itself.
* Ruby's own on-screen menus can be driven by mapping artoo buttons to `exec:` actions, or
  through the uinput gamepad buttons.

## The split-operator setup from the README

The goal there is a gimbal operator on the Solo controller and a pilot on ELRS:

* Pilot: an ELRS radio straight to an ELRS receiver on the Pixhawk (RCIN / SERIALx_PROTOCOL=23).
* Solo controller: telemetry, HD video, gimbal and camera. Set `rc backends =` (none), or
  `mavlink` with `mavlink_channels` and `order` chosen so that only the gimbal channels are
  overridden (MAVLink channel value 0 = "don't override"). ArduPilot then takes the flight
  channels from the ELRS receiver and the gimbal channel from the controller (RCx_OPTION /
  MNT1_RC_IN_TILT).

## Which one should you build?

* You want it working this weekend with no new air hardware: **Path A**.
* You want the best image and lowest latency, and you're happy to mount a small camera: **Path B**.
* You want an integrated OSD and menus and don't mind Ruby's ecosystem: **Path C**.

All three use the same controller hardware mod and the same STM32 firmware, so you can start
with A and move to B or C later.
