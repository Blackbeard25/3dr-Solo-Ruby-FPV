# How the stock 3DR SoloLink works

Everything here comes from reading the open-source 3DR/OpenSolo code:
[OpenSolo/OpenSolo](https://github.com/OpenSolo/OpenSolo) (`sololink/`, `meta-3dr/`, `stm32loader/`)
and [OpenSolo/artoo](https://github.com/OpenSolo/artoo) (controller STM32 firmware, upstream commit
`bd20185c`, vendored in [`firmware/artoo`](../firmware/artoo)). File references point into those trees.
Anything that still has to be checked on real hardware is marked **(verify)**.

## 1. The big picture

```
 ┌──────────────────────── Solo (drone) ──────────────────────────┐        ┌──────────────────── Artoo (controller) ────────────────────┐
 │                                                                │        │                                                             │
 │  Pixhawk 2 (green/black cube, ArduCopter)                      │        │   STM32F103 ("artoo" firmware)                              │
 │     TELEM  ── /dev/ttymxc1 921600 RTS/CTS ──┐                  │        │    sticks, buttons, LCD, LEDs, buzzer, vibe, battery,       │
 │     RC IN  ── /dev/ttymxc2 115200 (DSM) ──┐ │                  │        │    power switching of the iMX6                              │
 │                                           │ │                  │        │        │ USART1 115200, SLIP framed "host protocol"         │
 │  iMX6 Solo SoM (3DR Yocto, kernel 3.10.17)│ │                  │        │        ▼                                                    │
 │    pixrc ─────────────────────────────────┘ │  UDP 5005 ◄──────┼── RC ──┼── stm32 daemon (/dev/ttymxc1)                               │
 │    telem_forwarder ─────────────────────────┘  UDP 14550 ──────┼─ MAV ─►┼── telem_ctrl / app_server / tlog                           │
 │    vidlaunch  HDMI ► IPU ► VPU H.264 ► RTP ─► UDP 5550 ────────┼─ video►┼── app_streamer ─► UDP 5600 ─► Solo app / hdmiout (HDMI)    │
 │    shotmanager (smart shots), rssi_send, pair_solo.py          │        │    pair_server.py, hostapd (AP "SoloLink_xxxx")             │
 │    ath9k mini-PCIe 2.4 GHz ── WiFi client (wpa_supplicant) ════╪═ WiFi ═╪═ ath9k mini-PCIe ── WiFi AP, 10.1.1.1                    │
 │    10.1.1.10                                                   │        │    phone/tablet joins the same AP                           │
 └────────────────────────────────────────────────────────────────┘        └─────────────────────────────────────────────────────────────┘
```

SoloLink is **ordinary 802.11n WiFi** (hostapd on the controller, wpa_supplicant on the drone,
`hw_mode=g`, 2.4 GHz) carrying UDP. There is no special radio protocol. That is good news: the
radios are standard Linux `ath9k` devices.

## 2. Hardware

| Part | What it is | Source |
|---|---|---|
| Controller MCU | **STM32F103, high density, 256 KB flash / 48 KB RAM**. It uses GPIOF/GPIOG, so it is the 144-pin package (STM32F103ZC class) **(verify the marking)** | `src/ldscript.ld`, `src/board_dvt.h` |
| Controller display | ILI9341 320×240, 16-bit parallel on the FSMC bus | `src/ili9341parallel.cpp` |
| Both iMX6 boards | Freescale i.MX6 Solo SoM, 3DR Yocto, Linux **3.10.17** | `meta-3dr/recipes-kernel/linux-imx_3.10.17.bb` |
| Both radios | **Atheros mini-PCIe on the `ath9k` driver** (compat-wireless 2015-09-03, `CPTCFG_ATH9K_PCI=y`). They are dual-antenna and run at 2.4 GHz (`hw_mode=g`) | `meta-3dr/recipes-kernel/compat-wireless/*/defconfig`, `hostapd.conf` |
| Video in (drone) | HDMI from the gimbal/GoPro, captured through `mfw_v4lsrc`, then encoded on the iMX6 VPU (`vpuenc`, H.264) | `sololink/flightcode/video/vid/vidlaunch.cpp` |
| Flight controller | Pixhawk 2 running ArduCopter (Solo build) | `meta-3dr/recipes-firmware/pixhawk` |

**Why ath9k matters.** `ath9k` supports monitor mode and packet injection, and wfb-ng supports it.
So the stock Solo radio can, in principle, run wfb-ng with no new hardware (path A in
[03](03-conversion-architecture.md)). RubyFPV and OpenIPC are tuned for RTL8812AU/EU USB cards
instead.

### Controller STM32 pin map (DVT / production board, `src/board_dvt.h`)

| Function | Pin(s) |
|---|---|
| Host UART to the iMX6 (USART1) | **PA9 TX → iMX6**, **PA10 RX ← iMX6**, 115200 8N1, TX on DMA1 ch4 |
| iMX6 power enable / keep-alive | PC14 `PWR_IMX6`, PC15 `PWR_KEEP_ON` |
| Sticks (ADC) | PC3 (ch13, "THRO"), PC0 (ch10, "ROLL"), PC1 (ch11, "PITCH"), PC2 (ch12, "YAW"); the mapping is remappable in params |
| Gimbal paddle / rate wheel | PC4 (ch14), PC5 (ch15) |
| Buttons | Power PA0, Fly PF7, RTL PE1, Pause PE2, A PE3, B PE4, Preset1 PE5, Preset2 PE6, Camera PC13 |
| Battery | cell bottom/top PA1/PA2, thermistor PB1, cell ID PA3, charger detect PF10, charge enable PA11, shunts PF11/PF12 |
| LEDs / buzzer / vibe | blue PG2..5/10/11, white PG6..9/12/13, buzzer TIM2 PB10, vibe PA8, backlight TIM3 PC9 |
| LCD | FSMC D0..D15 on PD/PE, NOE PD4, NWE PD5, CS PD7, DC PF0, RST PF1, TE PF8 |
| **Unused by the firmware** | **UART4: PC10 (TX) / PC11 (RX)**. The new firmware's optional CRSF output uses these. **(verify a pad you can solder to)** |

The iMX6 flashes the STM32 through the STM32 ROM bootloader on the same UART. It drives
**BOOT0 with iMX6 GPIO 45** and **NRST with GPIO 46** (`stm32loader/stm32loader.py`), and runs
`stm32loader.py -vw -s 127 -p /dev/ttymxc1 artoo.bin`. That erases only pages 0–126, because
**page 127 (0x0803F800, 2 KB) holds the stick calibration and settings** (`updateArtoo.sh`).

## 3. Network and processes

Addresses: controller `10.1.1.1` (AP `wlan0-ap`), Solo `10.1.1.10`, phone on DHCP in 10.1.1.x.

| Port | Direction | Producer → consumer | Content |
|---|---|---|---|
| UDP **5005** | ctrl → solo | `stm32` → `pixrc` | RC: 26-byte packet, see §4 |
| UDP **5550** | solo → ctrl | `vidlaunch` → `app_streamer` | RTP H.264, PT 96, 720p, 24–30 fps, 0.8–1.8 Mbit/s |
| UDP **5600** | ctrl → app/HDMI | `app_streamer` → Solo app, `hdmiout` | same RTP stream |
| UDP **14550** | solo ↔ ctrl/app | `telem_forwarder` ↔ controller/app | MAVLink. **Downlink to the controller is wrapped in a 56-byte `LinkPacket` header** (timestamps and seq, `util/link_packet.h`); local clients get raw MAVLink. `telem_forwarder` listens on UDP 14560 |
| UDP 5012–5019 | ctrl internal | `stm32` daemon ↔ Python services | sysinfo, pair req/res, mavlink, button events, button config, shot info, updater |
| UDP 5501/5502 | | pairing / app server | |
| TCP 5507 | app ↔ solo | `shotmanager` | smart shots |

Drone runlevel 4 ("paired") services (`meta-3dr/.../imx6solo-3dr-1080p/inittab`): `pixrc`,
`vidlaunch`, `telem_forwarder`, `run_shotmanager.sh`, `rssi_send`, `dataflash_logger`, with
`pair_solo.py` managing WiFi and runlevels. The controller runs `stm32`, `pair_server.py`,
`app_server.py`, `app_streamer`, `hdmiout`, `telem_ctrl` and `tlog`.

Config lives in `/etc/sololink.conf` (`sololink/config/sololink.orig`). Key entries:
`rcDestPort=5005`, `telemDestPort=14550`, `stm32Dev=/dev/ttymxc1`, `telemDev=/dev/ttymxc1`
(drone), `telemBaud=921600`, `telemFlow=True`, `rcDsmDev=/dev/ttymxc2`, `rcDsmBaud=115200`,
`rcSourceIps=10.1.1.1,127.0.0.1`, `rcTimeoutUS=400000`, `pwmOutMaxThrottle=1900`.

## 4. The RC path, end to end

1. **The STM32** samples the sticks over ADC with DMA. At 50 Hz it sends `DsmChannels` (8 × uint16
   PWM µs, little endian) to the iMX6 (`src/dsm.cpp`). The channels are:

   | ch | meaning |
   |---|---|
   | 1–4 | throttle, roll, pitch, yaw (stick order remappable by `ConfigStickAxes`) |
   | 5 | constant 1000 |
   | 6 | gimbal tilt target from the paddle and presets (`CameraControl`) |
   | 7 | Pause button toggle: long-hold sets 2000, hold-release sets 1000 (OpenSolo mod) |
   | 8 | gimbal paddle as a rate |

   If any flight stick reads out of range, **no `DsmChannels` packet is sent**, so the vehicle's RC
   failsafe takes over (`Inputs::producePacket`).
2. **The `stm32` daemon** on the controller (`flightcode/stm32/RC.cpp`) prepends
   `uint64 timestamp_us, uint16 seq` and sends the resulting **26-byte** datagram to `soloIp:5005`.
3. **`pixrc`** on the drone (`flightcode/pixrc/pixrc.cpp`) accepts datagrams only from
   `rcSourceIps`. It converts PWM to Spektrum DSM2 frames: a `0x00 0xAB` header followed by 7
   channels per frame, each `(ch<<11) | dsm11`, with throttle rescaled so that 1000–2000 in becomes
   1000–1900 out. It writes them to **/dev/ttymxc2 at 115200**, which is wired to the Pixhawk RC
   input. **Failsafe:** if no RC arrives for `rcTimeoutUS` (0.4 s), pixrc sends throttle 900 with
   roll/pitch/yaw centred, which trips ArduPilot's throttle failsafe.

## 5. The video path

`vidlaunch`: `mfw_v4lsrc ! capsfilter ! mfw_ipucsc ! capsfilter(I420) ! vpuenc codec=6(H.264) seqheader-method=3 ! rtph264pay pt=96 config-interval=1 ! udpsink host=10.1.1.1 port=5550 qos-dscp=32`.
It **hard-codes** the destination `10.1.1.1:5550`. It lowers the frame rate
(30→24→15→10→5) when the ath9k debugfs `xmit` retry counter climbs. On the controller,
`app_streamer` relays 5550 to the app (5600) and to `hdmiout` (`mfw_isink` on the controller's
HDMI port).

## 6. Telemetry and the controller screen

The Pixhawk talks MAVLink to `telem_forwarder` at 921600 baud with flow control. The forwarder
fans it out to the controller (with the LinkPacket wrapper) and to apps. The controller's `stm32`
daemon passes MAVLink **byte-for-byte to the STM32** inside `Mavlink` host-protocol packets. The
STM32 firmware parses it with a **2015 MAVLink v1-only C library** and keeps only:

* messages from **sysid 1 / compid 1** (autopilot): HEARTBEAT, SYS_STATUS, GPS_RAW_INT,
  GLOBAL_POSITION_INT, VFR_HUD, COMMAND_ACK, STATUSTEXT, NAMED_VALUE_INT, MOUNT_STATUS,
  EKF_STATUS_REPORT, MISSION_ITEM (home)
* **sysid 10 / compid 0** RADIO_STATUS (from SoloLink's `rssi_send`): `remrssi` read as int8 dBm
  drives the signal bars
* **sysid 1 / compid 154** (the Solo gimbal)

The "Waiting for Solo" screen goes away on the first autopilot HEARTBEAT. Fly, RTL, Pause and arm
are handled **inside the STM32** (`flightmanager.cpp`), which sends COMMAND_LONG / SET_MODE /
MISSION_REQUEST as **sysid 255, compid 6 (MAV_TYPE_GCS)**. Those messages travel back up the same
host link to the vehicle.

## 7. Things found while reading the code

* **SLIP bug in the stock firmware:** `ButtonManager::producePacket` appends the button event
  without SLIP escaping. With both shoulder buttons held, `allButtonsMask = 0x00C0` puts a raw
  END byte (0xC0) in the frame and splits it. This is fixed in the new firmware.
* The STM32 cannot decode MAVLink 2, and modern ArduPilot uses MAVLink 2 by default. Any
  replacement host must down-convert. `artoo-bridge` does this.
* `Io::AdcID` and the other enums are **1 byte** on the wire (`arm-none-eabi` short enums,
  `Tag_ABI_enum_size: small`).
* The STM32 considers the host "connected" as soon as it receives **any** valid packet. Until
  then it stays on the splash screen and won't complete a normal power-down handshake.
* Lockout defaults to unlocked. Pairing is purely a UI flow (`PairRequest` / `PairConfirm` /
  `PairResult`), so a new host can ignore it.
