# Controller setup

The Solo controller keeps its STM32 (sticks, buttons, LCD, battery, power button) running the
firmware from [`../firmware/artoo`](../firmware/artoo). Its iMX6 is replaced by a Linux SBC
(Radxa Zero 3W or Raspberry Pi) plus a USB injection-capable WiFi card.

* [`artoo-bridge/`](artoo-bridge): the daemon that connects the STM32 to the video link and to
  ground station apps.
* [`stock-imx6/`](stock-imx6): keep the controller's own iMX6 and radio and run wfb-ng on it
  (no SBC, no soldering). `artoo_link` handles the sticks, MAVLink for QGC/MP and the LCD, and video
  to HDMI and RTSP.
* [`wfb-ng/wifibroadcast.cfg`](wfb-ng/wifibroadcast.cfg): wfb-ng ground config for a Solo that
  keeps its stock iMX6 (path A).
* Wiring and flashing: [`../docs/04-hardware-and-flashing.md`](../docs/04-hardware-and-flashing.md).

## Bring-up checklist

1. Back up the STM32 params with `artoo_tool.py backup`, then flash `artoo.bin` (works with the
   stock iMX6 too).
2. Trace PA9/PA10/BOOT0/NRST/power to the SoM connector. Record the pinout here.
3. Fit the SBC, the RTL8812AU/EU and the antenna pigtails. Enable the SBC UART.
4. Install the link software: wfb-ng GS, the OpenIPC GS image, or Ruby controller.
5. Install artoo-bridge and set `[stm32] device`, `[rc] backends` and `[mavlink] vehicle` for
   your link.
6. Bench test with props off: sticks in QGC's RC calibration screen, artoo LCD telemetry,
   failsafe when the SBC is powered off.

## Measured pinout (fill in)

| Signal | SoM connector pin | Notes |
|---|---|---|
| STM32 PA9 (TX) | | |
| STM32 PA10 (RX) | | |
| BOOT0 | | |
| NRST | | |
| Host power rail | | voltage / current |
| HDMI | | |
