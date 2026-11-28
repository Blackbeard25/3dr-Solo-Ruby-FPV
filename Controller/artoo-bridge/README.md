# artoo-bridge

Runs on the Linux SBC that replaces the Solo controller's iMX6. It talks to the controller's
STM32 (sticks, buttons, LCD) and connects it to RubyFPV, OpenIPC or wfb-ng, and to
QGroundControl or Mission Planner.

* **RC out:** `mavlink` (RC_CHANNELS_OVERRIDE), `sololink_udp` (stock Solo `pixrc`), `crsf`
  (ELRS module on a UART), `uinput` (virtual gamepad for RubyFPV), `udp16`.
* **MAVLink router:** vehicle link ⇄ any number of GCS endpoints (UDP 14550, TCP 5760, USB
  gadget serial). The artoo LCD gets autopilot telemetry down-converted to MAVLink v1, and link
  RSSI as signal bars.
* **Video fan-out:** RTP H.264 from the link to a local HDMI player and to every connected GCS on
  UDP 5600 (QGC's default video port).
* **Buttons:** map any artoo button event to a flight mode, a COMMAND_LONG or a shell command.
* Works with both the firmware in `firmware/artoo` (16 channels, all buttons) and stock
  3DR/OpenSolo artoo firmware (8 channels plus button events).

Pure Python ≥ 3.7, no dependencies.

```bash
sudo ./install.sh
sudoedit /etc/artoo-bridge.conf
sudo systemctl start artoo-bridge
journalctl -fu artoo-bridge
```

## Try it without hardware

Start the simulated STM32. It prints a pty path such as `/dev/pts/5`:

```bash
python3 tools/artoo_sim.py
```

Point a config at that pty:

```bash
printf '[stm32]\ndevice=/dev/pts/5\nshutdown_cmd=\n' > /tmp/test.conf
```

Run the bridge against it:

```bash
python3 -m artoo_bridge -c /tmp/test.conf -v
```

Then use [ArduPilot SITL](https://ardupilot.org/dev/docs/sitl-simulator-software-in-the-loop.html)
with `--out udp:127.0.0.1:14560`, and QGroundControl on UDP 14550.

## Maintenance

Stop the bridge before using these (`tools/artoo_tool.py`):

* `info` shows the UID, board rev, firmware version and extension caps.
* `monitor` prints decoded STM32 messages.
* `backup FILE` / `restore-cal FILE` save and restore the params page (stick calibration).
* `stick-cal` runs the interactive stick calibration (Python 3 port of 3DR's tool).

## Tests

```bash
python3 -m pytest tests
```

The tests cover SLIP, the host protocol (checked against the firmware's `hostprotocol.h`),
MAVLink (checked against pymavlink if it's installed), CRSF (byte-identical to the firmware's
C++ implementation, compiled on the host), and an end-to-end run with the simulated STM32.
