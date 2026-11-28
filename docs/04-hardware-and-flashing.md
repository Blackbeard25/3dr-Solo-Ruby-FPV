# Controller hardware mod and STM32 flashing

> ⚠️ The Solo controller has a 2S Li-ion pack and a charger IC. Disconnect the battery before you
> solder. Everything on the STM32 side is **3.3 V**. Never connect 5 V UART adapters.

## 1. Replace the controller iMX6 with an SBC

The controller's iMX6 sits on a SoM / daughterboard that connects to the main (STM32) board.
The signals you need from that connection are:

| Signal | STM32 side | SBC side |
|---|---|---|
| Host UART TX (STM32 → host) | PA9 | SBC UART **RX** |
| Host UART RX (host → STM32) | PA10 | SBC UART **TX** |
| BOOT0 (for flashing, optional) | BOOT0 pin | any SBC GPIO (was iMX6 GPIO 45) |
| NRST (for flashing, optional) | NRST pin | any SBC GPIO, open-drain or through 1 kΩ (was iMX6 GPIO 46) |
| GND | GND | GND |
| Host power | switched by the STM32 through PC14 `PWR_IMX6` | **(verify)** the rail voltage and current. A Radxa Zero 3W wants 5 V / up to 2 A peak with a WiFi card, so you'll probably need a buck converter fed from the switched rail or from the battery through a load switch driven by that rail |

**(verify)** Trace these on your controller with a multimeter, from the STM32 pins (LQFP144:
PA9 = pin 101, PA10 = pin 102, BOOT0 = pin 138, NRST = pin 25) to the SoM connector. Write your
findings into `Controller/README.md` so others can reuse them.

Recommended SBC: **Radxa Zero 3W** (RK3566: H.264/H.265 hardware decode, HDMI out, WiFi for the
phone hotspot, USB-C OTG for a phone/PC cable, USB host for the RTL8812AU/EU). A Raspberry Pi
Zero 2W also works for wfb-ng and Ruby with H.264.

Radio: an RTL8812AU or RTL8812EU module on USB, with u.FL pigtails to the controller's antennas
for 2.4 GHz (path A), or new 5.8 GHz antennas for paths B and C.

HDMI: route the SBC's HDMI to the controller's HDMI port so you can plug in a monitor or goggles.

### Linux UART on the SBC

* Radxa Zero 3W: enable a UART overlay (e.g. `uart3-m0`) with `rsetup` and use `/dev/ttyS3`
  **(verify the pins for your overlay)**.
* Raspberry Pi: set `enable_uart=1` and `dtoverlay=disable-bt` and use `/dev/ttyAMA0`. Remove
  `console=serial0,...` from `cmdline.txt`.
* Put the device in `/etc/artoo-bridge.conf` under `[stm32] device`.

Quick check with the bridge stopped:

```bash
python3 Controller/artoo-bridge/tools/artoo_tool.py -d /dev/ttyS3 info
```

## 2. Build the STM32 firmware

```bash
sudo apt install gcc-arm-none-eabi libnewlib-arm-none-eabi libstdc++-arm-none-eabi-newlib python3-pil make
```

```bash
cd firmware/artoo
make                 # artoo.bin       stock-compatible + extensions
make CRSF_OUT=1      # artoo-crsf.bin  plus CRSF on UART4/PC10
```

The firmware still works with the original 3DR/OpenSolo iMX6 software. The extensions are
opt-in, so you can flash it before doing the SBC swap.

Flash budget: about 249 KB of the 254 KB available (one 2 KB page is reserved for params).

## 3. Flash it

**Back up the params page first.** Stick calibration lives in the last flash page:

```bash
python3 Controller/artoo-bridge/tools/artoo_tool.py -d /dev/ttyS3 backup artoo-params.bin
```

### Option 1: UART bootloader from the SBC (same method 3DR used)

Wire BOOT0 and NRST to SBC GPIOs, then use `stm32flash` (Debian package). Its `-i` option toggles
the GPIOs for you. Negative numbers mean low. Example with BOOT0 on GPIO 17 and NRST on GPIO 27:

```bash
stm32flash -b 115200 -i '17,-27,27:-17,-27,27' -w artoo.bin -v -S 0x08000000 /dev/ttyS3
```

Older `stm32flash` builds drive the GPIOs through sysfs. On kernels without sysfs GPIO, toggle
BOOT0/NRST yourself with `gpioset` and run `stm32flash` without `-i`. `stm32flash` erases only the pages the image covers, so page 127 (0x0803F800) survives as long
as the image is under 254 KB. Afterwards, check that `artoo_tool.py info` reports the new
version.

On a controller **still running the stock iMX6**, you can also copy `artoo.bin` to
`/home/root/artoo.bin` and run 3DR's own `updateArtoo.sh` (it uses `stm32loader.py -s 127`).

### Option 2: SWD

Connect an ST-Link or Black Magic Probe to SWDIO (PA13), SWCLK (PA14), NRST and GND
**(verify the test pads)**. Write `artoo.bin` at 0x08000000 and do not mass-erase. With
OpenOCD:

```bash
openocd -f interface/stlink.cfg -f target/stm32f1x.cfg -c "program artoo.bin 0x08000000 verify reset exit"
```

If the part is readout-protected, removing the protection forces a mass erase. Restore
calibration afterwards with:

```bash
artoo_tool.py restore-cal artoo-params.bin
```

Or recalibrate:

```bash
artoo_tool.py stick-cal
```

## 4. Optional: ELRS / Crossfire module straight from the STM32

Build with `make CRSF_OUT=1`. The STM32 then sends CRSF RC frames (16 channels, layout in
[02](02-artoo-host-protocol.md)) at 50 Hz on **UART4 TX = PC10** at 400 kbaud, single-wire half
duplex. That matches the "S.Port/CRSF" pin of a JR-bay or nano ELRS TX module. This RC path
keeps working **even if the Linux SBC crashes**.

* Wiring: PC10 to the module's CRSF/S.Port pin, plus GND. Power the module from its own regulator
  (ELRS modules draw up to about 1 A at 5–8 V). The line is open drain, and most modules have a
  pull-up. If yours doesn't, add 4.7 kΩ to 3.3 V.
* **(verify)** PC10 is LQFP144 pin 111. Find a reachable via or pad, or solder a 0.1 mm magnet
  wire to the pin.
* On the module: set the packet rate to 50 Hz or higher. ELRS treats CH5 as its "arm" switch for
  some features, and the artoo sends a constant 1000 on CH5.
* Modules with separate RX/TX pads: build with `make CRSF_OUT=1 EXTRA_CPPFLAGS=-DARTOO_CRSF_FULL_DUPLEX=1`.
