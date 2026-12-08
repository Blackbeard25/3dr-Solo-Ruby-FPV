# Drone setup

Pick a path (details in [`../docs/03-conversion-architecture.md`](../docs/03-conversion-architecture.md)):

* **A – stock Solo iMX6 + wfb-ng (2.4 GHz, no new air hardware):** [`stock-imx6/`](stock-imx6)
  * `build-wfb-ng-armhf.sh`: fully static wfb-ng plus `serial_udp` for the Solo's 3.10 kernel.
    Tested: builds and runs under qemu-arm.
  * `solo-wfb-air.sh`: puts the ath9k in monitor mode, starts the video, MAVLink and RC streams,
    and keeps `vidlaunch` and `pixrc`.
  * `inittab.patch.txt`: which SoloLink services to disable.
  * Generate keys with `wfb_keygen`. `drone.key` goes to `/etc/wfb/` on the Solo and `gs.key` to
    `/etc/gs.key` on the controller.
* **B – OpenIPC camera as the air unit:** OpenIPC firmware with wfb-ng. Its UART goes to a
  Pixhawk TELEM port at 115200 with MAVLink 2.
* **C – RubyFPV vehicle (RPi/Radxa):** the Ruby vehicle image, with the telemetry UART to the
  Pixhawk.

ArduPilot parameters: [`../docs/05-ardupilot-setup.md`](../docs/05-ardupilot-setup.md).

## Path A quick start

On a Linux PC:

```bash
./Drone/stock-imx6/build-wfb-ng-armhf.sh out
```

```bash
cd out && ./wfb_keygen
```

`wfb_keygen` is an ARM binary; run it with `qemu-arm` or on the Solo itself.

Copy the files to the Solo, using the stock root login documented by OpenSolo:

```bash
scp out/wfb_tx out/wfb_rx out/serial_udp Drone/stock-imx6/solo-wfb-air.sh root@10.1.1.10:/usr/local/bin/
```

```bash
ssh root@10.1.1.10 mkdir -p /etc/wfb
```

```bash
scp out/drone.key root@10.1.1.10:/etc/wfb/
```

Then follow `inittab.patch.txt` on the Solo. Test by hand first with
`solo-wfb-air.sh start`. The SoloLink WiFi drops at that point, so use the Solo's USB console
(`ttyGS0`) to get back in.
