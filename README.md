
# 3DR Solo RubyFPV Conversion

This is a log of my adventure converting the SOLO link used in the 3dr solo drones to being used with RubyFPV over the old method that leveraged 3DR's own software which was updated by the OpenSolo Project. The eventual goal is to essentially recreate the SOLO Link using the new ideas RubyFPV has created for a more versitile videolink with some changes made for my use case. The eventual goal is to use the 3DR controller to get live telemetry from the Drone along with a live HD video link to be used to control the gimbal by a seprate operator and use an alternative control link (ELRS most likely) for the main operator controlling the rest of the drone. 


## What's in this repo

| Path | What |
|---|---|
| [`docs/01-sololink-reverse-engineering.md`](docs/01-sololink-reverse-engineering.md) | How the stock SoloLink works: hardware, ports, processes, the RC/video/telemetry paths, the STM32 pin map |
| [`docs/02-artoo-host-protocol.md`](docs/02-artoo-host-protocol.md) | The controller STM32 ⇄ host UART protocol, including the new extensions |
| [`docs/03-conversion-architecture.md`](docs/03-conversion-architecture.md) | wfb-ng vs OpenIPC vs RubyFPV, data flows, which to pick |
| [`docs/04-hardware-and-flashing.md`](docs/04-hardware-and-flashing.md) | Controller SBC swap, wiring, building and flashing the STM32, ELRS mod |
| [`docs/05-ardupilot-setup.md`](docs/05-ardupilot-setup.md) | ArduPilot parameters for each RC path |
| [`docs/06-stock-hardware-wfb-guide.md`](docs/06-stock-hardware-wfb-guide.md) | **Step-by-step guide** (from an Arch Linux PC): stock Solo + controller on wfb-ng |
| [`firmware/artoo`](firmware/artoo) | Controller STM32 firmware: OpenSolo artoo + 16-channel RC report, optional direct CRSF/ELRS output, SLIP bug fix, modern GCC build |
| [`Controller/artoo-bridge`](Controller/artoo-bridge) | Linux daemon on the controller SBC: STM32 ⇄ RC backends, MAVLink router for QGC/Mission Planner, video fan-out |
| [`Controller/wfb-ng`](Controller/wfb-ng) | wfb-ng ground config for path A |
| [`Controller/stock-imx6`](Controller/stock-imx6) | **All-stock-hardware build:** wfb-ng ground station on the controller's own iMX6 (`artoo_link`: sticks, MAVLink router, HDMI + RTSP video) |
| [`Drone/stock-imx6`](Drone/stock-imx6) | Static wfb-ng build + air script for the stock Solo iMX6 (ath9k) |

### Status

* Built and tested in software only, with no hardware: the firmware builds in both variants,
  and artoo-bridge passes 21 tests, including an end-to-end run against a simulated STM32 and
  cross-checks against pymavlink and the firmware's C++. The wfb-ng ARM binaries build and run
  under qemu.
* **Not yet tested on a real Solo.** Items marked *(verify)* in the docs need a multimeter or a
  bench test. Fly with props off until the RC failsafe has been proven on your setup.

## Roadmap
### Drone and Controller
- [ ] Get RubyFPV working on both drone and controller
    - [ ] Get RubyFPV running on either the drone or controller side IMX6
        - [ ] Get existing PCIe WiFi cards identified and accessable by RubyFPV
            - [ ] Use known working USB WiFi chipsets
    - [ ] Swap IMX6 with RPI on drone and Radxa in controller with known working USB chipsets
- [ ] Get live video feed from HDMI input on drone and output on controller HDMI
- [ ] Get Mavlink telemetry working over RubyFPV and BiDirectional communication with the black cube flight controller
### Controller
- [ ] Integrate 3DR Solo controller via USB or Serial for controlling drone over BiDirectional Mavlink
- [ ] Reuse 3DR Solo controller for display 
    - [ ] Controller Battery Level
    - [ ] Drone Battery Level
    - [ ] Flight Stats
    - [ ] Communication Link
    - [ ] Party Tricks????
- [ ] External serial/USB interface for Mavlink telemetry for use with MissionPlanner, QGroundControl, ETC
