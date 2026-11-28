# IMX6 notes

Both stock Solo boards (drone and controller) are Freescale i.MX6 Solo SoMs running 3DR's Yocto
build with Linux **3.10.17**. Each has an **Atheros mini-PCIe radio on the `ath9k` driver**
(compat-wireless 2015-09-03).

What that means for this project:

* **wfb-ng works on them.** ath9k supports monitor mode and injection. Use the static ARMv7
  build in [`../Drone/stock-imx6`](../Drone/stock-imx6). The old kernel has no
  `PACKET_QDISC_BYPASS`, so always pass `-Q` to `wfb_tx` (the script does this).
* **RubyFPV / OpenIPC don't target this hardware.** They expect RTL8812AU/EU USB cards and
  newer userlands. For those, replace the iMX6 with an RPi or Radxa (see
  [`../docs/03-conversion-architecture.md`](../docs/03-conversion-architecture.md)).
* The drone's H.264 encoder is the iMX6 VPU, driven by `vidlaunch` (GStreamer 0.10 `mfw_*`
  plugins). Keeping `vidlaunch` gives HDMI-in video for free on path A.
* UART map (`/etc/sololink.conf`). Drone: `/dev/ttymxc1` = Pixhawk TELEM at 921600 with
  RTS/CTS, `/dev/ttymxc2` = DSM to the Pixhawk RC input at 115200. Controller:
  `/dev/ttymxc1` = artoo STM32 at 115200. Controller iMX6 GPIO 45 = STM32 BOOT0 and
  GPIO 46 = STM32 NRST.
* USB console: both boards run a getty on `ttyGS0` (USB gadget serial). That's your way back in
  once the WiFi has been repurposed.

The full reverse-engineering notes are in
[`../docs/01-sololink-reverse-engineering.md`](../docs/01-sololink-reverse-engineering.md).
