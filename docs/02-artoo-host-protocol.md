# Artoo STM32 ⇄ host protocol

The link between the controller's STM32 and whatever Linux board sits next to it.

## Physical layer

* STM32 **USART1**: PA9 = TX (STM32 → host), PA10 = RX (host → STM32), **3.3 V logic**.
* **115200 8N1**, no flow control.
* The STM32 holds its TX line in hi-Z/open-drain until it has switched the host's power rail
  on, so it never back-powers the host. RX is enabled from boot.
* Flashing uses the same UART: hold BOOT0 high, pulse NRST, and the STM32 ROM bootloader
  answers 0x7F at 8E1.

## Framing

[RFC 1055 SLIP](https://datatracker.ietf.org/doc/html/rfc1055): `END=0xC0`, `ESC=0xDB`,
`ESC_END=0xDC`, `ESC_ESC=0xDD`. Every packet is sent as `END payload END`. The receiver drops
bytes until it sees an END, then treats END as a packet delimiter and ignores empty packets.

The packet is `[msg_id:u8][payload...]`. All integers are **little endian**, and enums are
**1 byte**.

## Messages

`→` is host to STM32, `←` is STM32 to host. IDs 0–26 are the stock protocol (`artoo/src/hostprotocol.h`,
`sololink/flightcode/stm32/packetTypes.h`). IDs **27–28 were added in this repository**.

| ID | Name | Dir | Payload |
|---|---|---|---|
| 0 | Nop | | – |
| 1 | DsmChannels | ← 50 Hz | `u16[8]` PWM µs: thr, roll, pitch, yaw, ch5, tilt, ch7, tilt-rate. Not sent while a flight stick is invalid |
| 2 | Calibrate | → | `{u16 min, trim, max}[6]` raw ADC per stick (ignored while armed); stored to flash |
| 3 | SysInfo | → request, ← reply | reply: `u8 uid[12], u16 hw_rev, char version[]` |
| 4 | Mavlink | ↔ | raw MAVLink **v1** bytes (any chunking) |
| 5 | SetRawIo | → | `u8 enable`. Turns on RawIoReport |
| 6 | RawIoReport | ← 50 Hz | `u16 adc[11], u16 button_mask` |
| 7 | PairRequest | → | `char device_id[]` NUL-terminated |
| 8 | PairConfirm | ← | `char device_id[]` (user pressed A to accept) |
| 9 | PairResult | → | `char device_id[]` (same id = success, "" = fail) |
| 10 | ShutdownRequest | ← | – (power button held; the host should shut down) |
| 11 | ParamStoredVals | → request, ← reply | the whole `Params::StoredValues` struct (stick cal is the first 36 bytes) |
| 12 | OutputTest | → | factory: LEDs, buzzer, vibe |
| 13 | ButtonEvent | ← | `u8 button, u8 event, u16 all_buttons_mask` |
| 14 | InputReport | ← 50 Hz | `u16 gimbal_y, u16 gimbal_rate, u16 battery_percent` |
| 15 | ConfigStickAxes | → | `StickConfig[6]` (stick → axis mapping, direction, expo) |
| 16 | ButtonFunctionCfg | → | function and label of the A/B buttons (`ButtonFunction::Config`) |
| 17 | SetShotInfo | → | `char name[]`. Text in the LCD top bar |
| 18 | Updater | → | `u8` 0 = begin, 1 = success, 2 = fail (update screens) |
| 19 | LockoutState | → | `u8 locked` |
| 20 | SelfTest | → | magic `"selftest"` (factory) |
| 21 | ConfigSweepTime | → | camera sweep min/max time |
| 22 | GpioTest | → | factory |
| 23 | TestEvent | → | `u8 ui_event` (debug) |
| 24 | SetTelemUnits | → | `u8` 0 = metric, 1 = imperial |
| 25 | InvalidStickInputs | ← | `u8 raw_id, u16 value, u16 trim, u16 min, u16 max` |
| 26 | SoloAppConnection | → | `u8 connected` (icon on the LCD) |
| **27** | **RcChannelsExt** | → `u8 enable`; ← 50 Hz `u16[16]` | the 16-channel frame below. Only sent after the host enables it, so stock SoloLink never sees it |
| **28** | **HostExtCaps** | → request, ← `u32 caps` | bit0 RcChannelsExt, bit1 CRSF output built in, bit2 ButtonEvent SLIP fix. Stock firmware never replies |

Button IDs (`Io::ButtonID`, also the bit index in `all_buttons_mask`): 0 Power, 1 Fly, 2 RTL,
3 Pause, 4 A, 5 B, 6 Preset1, 7 Preset2, 8 Camera.
Events (`Button::Event`): 0 Press, 1 Release, 2 ClickRelease, 3 ShortHold, 4 Hold, 5 LongHold,
6 DoubleClick, 7 HoldRelease, 8 LongHoldRelease.

### RcChannelsExt layout (also the CRSF channel order)

| ch | source | ch | source |
|---|---|---|---|
| 1 | throttle | 9 | A button (1000/2000) |
| 2 | roll | 10 | B button |
| 3 | pitch | 11 | Pause button |
| 4 | yaw | 12 | Preset 1 (left shoulder) |
| 5 | DSM ch5 (1000) | 13 | Preset 2 (right shoulder) |
| 6 | gimbal tilt target | 14 | Camera button |
| 7 | Pause toggle (DSM ch7) | 15 | Fly button |
| 8 | gimbal tilt paddle | 16 | RTL button |

## Minimal host handshake (what artoo-bridge does)

1. Send `SysInfo` (any packet marks the host as connected, so the splash screen ends).
2. Send `HostExtCaps`. If bit0 is set in the reply, send `RcChannelsExt{1}`.
3. Send `SetTelemUnits`, `LockoutState{0}`, and optionally `SetShotInfo`.
4. Feed autopilot MAVLink as **v1, sysid 1 / compid 1** in `Mavlink` packets. Feed link RSSI as
   RADIO_STATUS from sysid 10 / compid 0.
5. Forward MAVLink from the STM32 to the vehicle. It carries the Fly/RTL/arm/mode commands.
6. On `ShutdownRequest`, shut down cleanly. The STM32 then cuts the host's power.
7. If the STM32 goes quiet for 2 s (reset or reflash), repeat from step 1.
