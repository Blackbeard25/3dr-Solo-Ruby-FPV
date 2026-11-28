# Changes vs. upstream OpenSolo/artoo

Upstream: https://github.com/OpenSolo/artoo @ `bd20185cb66ec78d0d80a78bcb02635b3c65347e` (2018-04-03),
Apache-2.0 (see `LICENSE-APACHE`, `COPYRIGHT-3DR`). The unused MAVLink dialects (ASLUAV, autoquad,
matrixpilot, pixhawk, slugs, test, ualberta) were removed from `src/mavlink/c_library`.

## Build
* `Makefile`: GNU make build for current `arm-none-eabi-gcc` (13.x tested), no `tup` needed.
  `make` builds `artoo.bin`, `make CRSF_OUT=1` builds `artoo-crsf.bin`. The `Tupfile` is kept.
* `tools/assetgen.py`: ported to Python 3 and Pillow ≥ 10 (`getsize` → `getbbox`).

## Firmware
* **New `RcOutput` (`src/rcoutput.{h,cpp}`)** builds a 16-channel frame (sticks, camera, and all
  buttons as switches) at 50 Hz while flight sticks are valid.
* **New host message 27 `RcChannelsExt`**. The host opts in with `{1}`, then gets `u16[16]` at 50 Hz.
* **New host message 28 `HostExtCaps`** reports the extension capabilities. Stock hosts never send
  it, so they are unaffected.
* **Optional CRSF output (`src/crsf.{h,cpp}`, `ARTOO_CRSF_OUT=1`)** on UART4 TX/PC10, 400 kbaud,
  half duplex by default, through DMA2 ch5. It drives an ELRS/Crossfire TX module directly from
  the MCU, independent of the Linux host.
* `Dsm::update()` is split from `Dsm::producePacket()` so channel values can be shared.
* **Bug fix:** `ButtonManager::producePacket` now SLIP-escapes the ButtonEvent payload. Upstream
  appended it raw, so holding both shoulder buttons (mask 0x00C0) emitted a bare END byte and
  corrupted the frame.

The packet IDs, payloads and behaviour of all stock messages are unchanged, so this firmware
still works with an unmodified 3DR/OpenSolo controller iMX6.
