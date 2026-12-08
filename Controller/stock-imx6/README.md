# Stock Solo controller → wfb-ng ground station

This keeps **all of the original hardware**: the controller iMX6, its ath9k radio and antennas,
the STM32 and HDMI port, plus the drone's iMX6, radio, Pixhawk and camera path. The SoloLink WiFi
association is replaced by wfb-ng packet injection on both ends. Controls, video and MAVLink
all go over the wfb-ng link. Drone side: [`Drone/stock-imx6`](../../Drone/stock-imx6).

| File | What it does |
|---|---|
| `artoo_link.c` | One static C daemon that replaces `stm32`, `telem_ctrl`, `app_server` and `pair_server`. The stock controller has no Python 3, so it doesn't use artoo-bridge |
| `solo-wfb-gs.sh` | Adds a monitor interface next to the tablet AP, starts `wfb_tx`/`wfb_rx` and `artoo_link` |
| `inittab.patch.txt` | Which stock services to turn off and which to keep |
| `tests/test_artoo_link.py` | Builds `artoo_link` and tests it against the simulated STM32 (RC, MAVLink both ways, buttons, RSSI, HDMI copy, RTSP) |

## What goes where

| Data | Path |
|---|---|
| Sticks | STM32 → `artoo_link` → stock 26-byte SoloLink RC packet → `wfb_tx` stream 0x95 ⇒ drone `wfb_rx` → stock `pixrc` → DSM → Pixhawk. `pixrc` keeps its 0.4 s failsafe |
| Telemetry | Pixhawk ⇄ `serial_udp` ⇄ wfb 0x10/0x90 ⇄ `artoo_link`. From there: artoo LCD (down-converted to v1, sysid 1), **UDP 14550** (QGC finds it by broadcast on 10.1.1.255), **TCP 5760** (Mission Planner) |
| Fly / RTL / pause | STM32 MAVLink → `artoo_link` → vehicle, the same as stock |
| Video | `vidlaunch` → wfb 0x00 ⇒ `wfb_rx` → `artoo_link`. From there: **HDMI** (copied to the stock `app_streamer` → `hdmiout`), **RTSP** `rtsp://10.1.1.1:8554/solo`, and UDP RTP to port 5600 of every connected GCS (QGC's default video) |
| Link quality | `wfb_rx -l 1000` stats → `artoo_link` → RADIO_STATUS. Shown as the signal bars on the artoo LCD and as the radio in the GCS |
| Power button | `ShutdownRequest` → `poweroff` |

## Build

```bash
Drone/stock-imx6/build-wfb-ng-armhf.sh out    # wfb_tx wfb_rx wfb_keygen serial_udp artoo_link
```

```bash
python3 -m unittest discover -s Controller/stock-imx6/tests    # host test
```

## Install

Full walkthrough: [docs/06-stock-hardware-wfb-guide.md](../../docs/06-stock-hardware-wfb-guide.md).

1. Back up the controller and drone (`/etc` at least). Generate one key pair and keep it **out of git**:
   `wfb_keygen` gives `gs.key` (controller, `/etc/wfb/gs.key`) and `drone.key` (drone, `/etc/wfb/drone.key`).
2. Copy `wfb_tx wfb_rx artoo_link solo-wfb-gs.sh` to the controller's `/etc/wfb/`. `/` is a read-only squashfs; only `/etc` (the RWFS overlay) and `/log` are writable.
3. Run `solo-wfb-gs.sh start` by hand while `stm32` is stopped, and watch `/log/wfb-gs.log`.
   Once it works, apply `inittab.patch.txt`.
4. Tablet: join the controller's normal WiFi.
   * QGroundControl connects automatically on UDP 14550.
   * For RTSP, set Video Source to *RTSP* `rtsp://10.1.1.1:8554/solo`. Or leave it on *UDP h.264* port 5600.
   * Mission Planner: TCP, 10.1.1.1, port 5760.

Options go in the environment of `solo-wfb-gs.sh`: `CHANNEL`, `MCS`, `AP_MODE=off` (no tablet,
HDMI only, all airtime for wfb), `HDMI_FWD=` (turns the HDMI copy off), `UNITS=imperial`,
`LINK_OPTS="--button a.click_release=mode:5 --button b.click_release=mode:6"`.
`artoo_link --help` lists everything.

## Things to verify on real hardware

* **AP and monitor on one ath9k.** mac80211 allows a monitor interface next to an AP, and it
  follows the AP's channel. Check that `iw dev mon0 info` shows channel 6 and that the drone
  receives injected frames. Tablet WiFi and wfb share airtime, so keep the tablet traffic light.
  If it doesn't work, use `AP_MODE=off` and HDMI only.
* **Interface name and hostapd config path**: `wlan0-ap` on `phy0`, `/etc/hostapd.conf` and `iw` are
  confirmed by the init scripts in the drone image, which the controller shares. `configinit` restores
  `hostapd.conf` at boot unless `hostapd.conf.md5` matches, so `solo-wfb-gs.sh` rewrites the `.md5`
  whenever it changes the channel.
* **`app_streamer` → `hdmiout`.** If HDMI stays black, check what `app_streamer` listens on in
  `/etc/sololink.conf`, then set `HDMI_FWD`.
* **Late RTSP joiners need SPS/PPS.** If the picture only appears after a while, make `vidlaunch`
  send SPS/PPS more often (the GOP / keyframe interval in `sololink.conf`).
