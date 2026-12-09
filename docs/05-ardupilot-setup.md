# ArduPilot settings for the converted Solo

Parameter names are from ArduCopter 4.x. Check them against your firmware's parameter list.

## MAVLink port to the link

| Param | Value | Why |
|---|---|---|
| `SERIALx_PROTOCOL` | 2 (MAVLink 2), or 1 | Port wired to the link: TELEM on stock Solo (`SERIAL1`, `/dev/ttymxc1` side), or the OpenIPC/Ruby air UART. The stock Solo ships with 1, which works unchanged: artoo-bridge and `artoo_link` pass v1 and v2 through and down-convert v2 for the artoo screen |
| `SERIALx_BAUD` | 921 (stock Solo iMX6 path) or 115 | Must match `serial_udp -b` or the air unit |
| `BRD_SER1_RTSCTS` | 1 on the stock Solo TELEM port | The Solo uses RTS/CTS at 921600 |
| `SRx_*` stream rates | 2–4 Hz for position/attitude/extra, 1–2 Hz for the rest | Keeps MAVLink inside the link budget. `artoo-bridge` can also request streams (`request_streams_hz`) when no GCS is connected |
| `SYSID_THISMAV` | 1 | artoo-bridge rewrites the copy sent to the artoo LCD to sysid 1 anyway, but QGC/MP and `target_sysid` must agree |

## RC over MAVLink (`rc backends = mavlink`)

| Param | Value | Why |
|---|---|---|
| `SYSID_MYGCS` | 255 | Overrides are only accepted from this sysid (artoo-bridge `sysid`) |
| `RC_OVERRIDE_TIME` | 0.5 – 1.0 s | How long after the last override before ArduPilot falls back to RC input or failsafe. The default is 3 s, which is too long when the overrides are your only RC |
| `FS_THR_ENABLE` | 1 (RTL) or 3 (Land) | RC failsafe when overrides stop and no other RC exists |
| `FS_GCS_ENABLE` | 1 | Optional. artoo-bridge sends a 1 Hz GCS heartbeat |
| `RCMAP_THROTTLE/ROLL/PITCH/YAW` | 1/2/3/4 | artoo order is T-R-P-Y. That's the Solo default. With `[rc] order = 2,3,1,4,...` (AETR), use the ArduPilot defaults 3/1/2/4 |
| `RCx_OPTION` | as you like | Channels 9–16 carry A, B, Pause, Preset1/2, Camera, Fly, RTL as 1000/2000 momentary values, e.g. `RC9_OPTION=9` (camera trigger) |
| `MNT1_RC_IN_TILT` | 6 (or 8) | Gimbal tilt from the paddle |

## Stock Solo iMX6 path (`rc backends = sololink_udp`, `pixrc` → DSM)

Keep the Solo's stock RC settings (DSM on RCIN, `RCMAP` 1/2/3/4). `pixrc` maps throttle
1000–2000 to 1000–1900 and outputs throttle 900 µs on link loss. Keep `FS_THR_ENABLE`
on and `FS_THR_VALUE` at about 950 so that this actually triggers the failsafe.

## ELRS pilot plus Solo-controller gimbal operator

* ELRS receiver on a UART with `SERIALx_PROTOCOL=23`, `RSSI_TYPE=3`.
* artoo-bridge: `[rc] backends = mavlink`, `order = 0,0,0,0,0,6,0,8`. The flight channels get 0,
  which means "not overridden", so only the gimbal channels come from the controller.
* `MNT1_RC_IN_TILT=6`. Optionally use `MNT1_RC_RATE` with channel 8 (paddle).
