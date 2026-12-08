# Step-by-step: stock Solo + controller on wfb-ng (from an Arch Linux PC)

This guide converts an unmodified 3DR Solo and its controller to wfb-ng. No soldering and no new
hardware. Sticks, MAVLink telemetry and video all go over the wfb-ng link, using the Solo's own radios
and antennas. You get video on the controller's HDMI port and as an RTSP stream for a tablet.

Expect about two hours the first time. Everything is reversible (see [step 11](#11-going-back-to-stock)).

> ⚠️ **Props off** for every step in this guide, until the final flight test.

---

## 0. What you need

* The Solo and controller, both running stock 3DR/OpenSolo firmware and **currently paired and
  working**. You'll use the stock WiFi link to copy files over.
* Your SD card backups. If you don't have full images yet, see step 1.
* A USB cable for the drone. The drone runs a serial login console on its USB port, which is how you
  get in after its WiFi becomes wfb-ng.
* An Arch Linux PC with WiFi, and a tablet or phone with QGroundControl. Optional: an HDMI monitor or goggles.

## 1. Back up both SD cards

If you already have full images (`.img`), skip this.

Put the card in your PC and find it:
```bash
lsblk -o NAME,SIZE,LABEL
```
The Solo cards have the partitions `GOLDEN`, `LATEST`, `RWFS` and `LOG`. Unmount them (your file
manager may have mounted them), then image the **whole card** (`sdX`, not `sdX1`):
```bash
sudo umount /dev/sdX?*
```
```bash
sudo dd if=/dev/sdX of=solo-drone-sd.img bs=4M status=progress conv=fsync
```
Do the same for the controller card (`solo-controller-sd.img`). Keep the images off GitHub: they hold
your WiFi password and SSH host keys.

## 2. Install the tools on Arch

```bash
sudo pacman -S --needed git podman picocom openssh ffmpeg squashfs-tools
```
* `podman` runs the cross-build in a Debian container. It's simpler than the AUR ARM toolchains.
* `picocom` is for the drone's USB console. `ffmpeg` gives you `ffplay` to watch RTSP on the PC.

To open the USB console without `sudo`, add yourself to the `uucp` group, then log out and back in:
```bash
sudo usermod -aG uucp "$USER"
```

## 3. Get the code

The stock-hardware build is on the PR branch until it's merged:
```bash
git clone https://github.com/Blackbeard25/3dr-Solo-Ruby-FPV.git
```
```bash
cd 3dr-Solo-Ruby-FPV && git checkout claude/tender-dirac-j4an4w
```
After [PR #2](https://github.com/Blackbeard25/3dr-Solo-Ruby-FPV/pull/2) is merged, `main` works too.

## 4. Build the ARM binaries and make the link keys

From the repo root, this builds everything inside a throwaway Debian container. The results end up
in `Drone/stock-imx6/out/` in your checkout. It takes 5–10 minutes.

```bash
podman run --rm -v "$PWD":/src -w /src/Drone/stock-imx6 docker.io/library/debian:bookworm bash -c '
  apt-get update -qq &&
  apt-get install -y -qq gcc-arm-linux-gnueabihf g++-arm-linux-gnueabihf make curl git flex bison \
      autoconf automake libtool pkg-config file xz-utils ca-certificates qemu-user-static &&
  ./build-wfb-ng-armhf.sh out &&
  cd out && { [ -f gs.key ] || qemu-arm-static ./wfb_keygen; }'
```

Check the output:
```bash
ls -l Drone/stock-imx6/out/
```
You should see `wfb_tx wfb_rx wfb_keygen serial_udp artoo_link VERSION gs.key drone.key`.

* `gs.key` goes on the **controller** and `drone.key` on the **drone**. They are a matched pair. If you
  ever rerun `wfb_keygen`, copy both again.
  Rerunning this build command keeps existing keys; it only creates them if `gs.key` is missing.
* `*.key` files are in `.gitignore`. Never commit or share them: anyone with them can talk to your drone.

## 5. Set up SSH for the Solo's old OpenSSH

Arch's OpenSSH refuses the Solo's old host key type by default. Add this to `~/.ssh/config`:

```
Host solo
    HostName 10.1.1.10
    User root
Host artoo
    HostName 10.1.1.1
    User root
Host solo artoo
    HostKeyAlgorithms +ssh-rsa
    PubkeyAcceptedAlgorithms +ssh-rsa
    KexAlgorithms +diffie-hellman-group14-sha1,diffie-hellman-group1-sha1
    StrictHostKeyChecking accept-new
```

The password is the standard Solo root password from the OpenSolo documentation.

Turn on the controller and the drone, and wait until the controller shows the drone as connected.
Join the controller's WiFi (`SoloLink_xxxxxx`) from your PC, then test both logins:
```bash
ssh artoo uname -a
```
```bash
ssh solo uname -a
```

If you get `no matching key exchange method`, add the algorithm it names to `KexAlgorithms`.
For `scp`, always use `-O` (legacy protocol). The Solo has no SFTP server.

## 6. Pre-flight checks on the controller (2 minutes, answers the open questions)

Run these and keep the output. They show whether the plan fits your controller before you change anything.

**a) Can the radio do the tablet AP and wfb-ng at the same time?**
```bash
ssh artoo 'iw list | sed -n "/valid interface combinations/,/^$/p"'
```
Look for a combination that includes `AP` together with `monitor`, e.g. `#{ managed, AP, ... }`.
Monitor interfaces aren't listed there. They show under "software interface modes (can always be added)", which is what you want to see. Confirmed on a real controller: `mon0` can be created next to `wlan0-ap`.

**b) What port does the HDMI video pipeline listen on?**
```bash
ssh artoo 'netstat -lnup 2>/dev/null | grep -E "app_streamer|hdmiout|55[0-9][0-9]"'
```
The guide assumes `app_streamer` on UDP **5550** (confirmed on a real controller: `0.0.0.0:5550` is open in runlevel 4). Busybox `netstat` has no `-p`, so if this prints nothing, use `netstat -lnu` and look for `5550`. If yours shows another port, note it for step 8 (`HDMI_FWD`).
`app_streamer` and `hdmiout` only run while the controller is paired (runlevel 4).

**c) Current WiFi channel:**
```bash
ssh artoo 'grep -E "^(channel|ssid)=" /etc/hostapd.conf'
```

## 7. Copy the files over

Both devices are still on the stock link, so copy everything now.

**Controller:**
```bash
cd Drone/stock-imx6/out
```
```bash
ssh artoo 'mkdir -p /usr/local/bin /etc/wfb'
```
```bash
scp -O wfb_tx wfb_rx artoo_link ../../../Controller/stock-imx6/solo-wfb-gs.sh artoo:/usr/local/bin/
```
```bash
scp -O gs.key artoo:/etc/wfb/gs.key
```
```bash
ssh artoo 'chmod +x /usr/local/bin/*; chmod 600 /etc/wfb/gs.key; cp /etc/inittab /etc/inittab.sololink'
```

**Drone:**
```bash
ssh solo 'mkdir -p /usr/local/bin /etc/wfb'
```
```bash
scp -O wfb_tx wfb_rx serial_udp ../solo-wfb-air.sh solo:/usr/local/bin/
```
```bash
scp -O drone.key solo:/etc/wfb/drone.key
```
```bash
ssh solo 'chmod +x /usr/local/bin/*; chmod 600 /etc/wfb/drone.key; cp /etc/inittab /etc/inittab.sololink'
```

Quick check that the binaries run on the iMX6:
```bash
ssh solo /usr/local/bin/wfb_tx -h 2>&1 | head -3
```
```bash
ssh artoo /usr/local/bin/artoo_link --help 2>&1 | head -3
```

## 8. First test, by hand (nothing permanent yet)

Run everything manually first. A reboot brings back stock behaviour until step 10.

### 8a. Controller

```bash
ssh artoo
```
On the controller, turn off the SoloLink services. These are the same `sed` commands as in
`Controller/stock-imx6/inittab.patch.txt`, minus the auto-start line:
```bash
sed -i -e 's/^\(RCTX\|PAIR\|APP\|WIFI\|TLM\|TLG\):/#&/' /etc/inittab
```
```bash
init q; telinit 4
```
Then start the ground station. `UNITS=imperial` matches your `sololink.conf`:
```bash
UNITS=imperial setsid /usr/local/bin/solo-wfb-gs.sh start </dev/null
```
(`setsid ... </dev/null` keeps the link running after you log out of SSH.)
```bash
tail -f /log/wfb-gs.log
```

What you should see:
* `artoo_link: ... started`, then `stm32: host handshake` and `stm32: hw ... fw ...`.
* The **controller screen** leaves the "searching" state and shows `wfb-ng` in the top bar.
* `rc: receiving stick data`.
* If hostapd was on another channel: `hostapd channel set to 6, restarting it`. Your PC's WiFi drops
  for a few seconds. Rejoin `SoloLink_xxxxxx` and run `ssh artoo` again.
* No `WARNING: wlan0-ap is not on channel 6`. If you see it, hostapd didn't take the new channel:
  run `grep ^channel= /etc/hostapd.conf` and `/etc/init.d/hostapd restart`.

If the HDMI pipeline uses a port other than 5550 (step 6b), restart with that port:
```bash
/usr/local/bin/solo-wfb-gs.sh stop; HDMI_FWD=127.0.0.1:PORT UNITS=imperial setsid /usr/local/bin/solo-wfb-gs.sh start </dev/null
```

### 8b. Drone

Your PC is still on the controller's WiFi, and the drone may still be associated to it. If the
controller changed channel, give the drone about 30 s to re-associate.

**Option 1: over WiFi (simplest).** The drone drops off WiFi the moment wfb-ng starts, so run it detached:
```bash
ssh solo "sed -i -e 's/^\(PAIR\|DSYN\|DFL\|MAV\|API\|RSSI\):/#&/' /etc/inittab && init q && telinit 4 && (setsid /usr/local/bin/solo-wfb-air.sh start </dev/null >/dev/null 2>&1 &)"
```

**Option 2: over the USB console.** Do this if the drone isn't reachable over WiFi any more.
Plug the drone into the PC over USB. It shows up as `/dev/ttyACM0` (check with `dmesg | tail`).
```bash
picocom -b 115200 /dev/ttyACM0
```
Log in as `root`, then run:
```bash
sed -i -e 's/^\(PAIR\|DSYN\|DFL\|MAV\|API\|RSSI\):/#&/' /etc/inittab && init q && telinit 4
```
```bash
setsid /usr/local/bin/solo-wfb-air.sh start </dev/null; tail -f /log/wfb-air.log
```
Exit picocom with `Ctrl-A` then `Ctrl-X`.

### 8c. Check each function

| Check | How | Good result |
|---|---|---|
| Link up | `tail /log/wfb-gs.log` on the controller | `wfb_rx` session lines, no repeating errors |
| Signal bars | controller screen | bars filled, telemetry shown (battery, GPS) |
| Telemetry to tablet | tablet joins `SoloLink_xxxxxx`, open QGroundControl | connects on its own (UDP 14550) |
| Sticks | QGC → Vehicle Setup → Radio | channels move with the sticks |
| Video on HDMI | monitor on the controller's HDMI port | camera picture |
| Video over RTSP (PC) | `ffplay -fflags nobuffer -flags low_delay -rtsp_transport udp rtsp://10.1.1.1:8554/solo` | camera picture |
| Video in QGC | Application Settings → General → Video Source **RTSP Video Stream**, URL `rtsp://10.1.1.1:8554/solo`. Or leave it on **UDP h.264 Video Stream**, port 5600 | camera picture |
| Mission Planner | Connect → TCP, host `10.1.1.1`, port `5760` | connects |
| Fly / RTL buttons | press **Fly** with props off and the drone disarmed | QGC shows the mode change |

**RC failsafe check (props off, important).** Keep QGC connected. On the controller, stop *only* the
RC uplink, so telemetry stays up:
```bash
ssh artoo 'pkill -f "wfb_tx.*-p 149"'
```
Within about 0.5 s, QGC's Radio page should show throttle drop to about 900 µs, and an RC failsafe
message if `FS_THR_ENABLE` is set (it is by default on the Solo). Restart everything afterwards:
```bash
ssh artoo 'UNITS=imperial setsid /usr/local/bin/solo-wfb-gs.sh restart </dev/null >/dev/null 2>&1'
```

If something fails, see [troubleshooting](#12-troubleshooting). A reboot of either device returns it to
the stock SoloLink programs. Your inittab edits stay, but nothing auto-starts wfb yet, and you can
always restore `/etc/inittab.sololink`.

## 9. Range-check on the ground

With props still off, walk the drone 50–100 m away (or have someone carry it). Watch the controller's
bars and the video. Try `MCS=0` (more range) or `MCS=2` (more bandwidth) on **both** ends if you
want to compare. The drone and controller must use the same `MCS` and `CHANNEL` settings.

## 10. Make it permanent

**Controller:**
```bash
ssh artoo "sed -i -e 's/^id:3:initdefault:/id:4:initdefault:/' /etc/inittab && echo 'WFB:4:respawn:/usr/bin/env UNITS=imperial /usr/local/bin/solo-wfb-gs.sh run' >> /etc/inittab"
```
**Drone** (over USB console, or over WiFi before step 8b):
```bash
sed -i -e 's/^id:3:initdefault:/id:4:initdefault:/' /etc/inittab && echo 'WFB:4:respawn:/usr/local/bin/solo-wfb-air.sh run' >> /etc/inittab
```

Power-cycle both. The link should come up by itself in under a minute. Rerun the 8c checks, including the failsafe.

**Settings** go in the `WFB:` line as `env` variables, e.g.
`WFB:4:respawn:/usr/bin/env UNITS=imperial MCS=1 LINK_OPTS="--button a.click_release=mode:5" /usr/local/bin/solo-wfb-gs.sh run`.
Then run `init q` and `killall solo-wfb-gs.sh artoo_link wfb_tx wfb_rx`. init restarts it with the new settings.

| Variable | Where | Default | Meaning |
|---|---|---|---|
| `CHANNEL` | both | 6 | 2.4 GHz channel. Must match on both ends |
| `MCS` | both | 1 | 0 = most range, 2 = more bandwidth |
| `UNITS` | controller | metric | `imperial` for feet/mph on the screen |
| `AP_MODE` | controller | keep | `off` = no tablet WiFi, all airtime to wfb (HDMI only) |
| `HDMI_FWD` | controller | 127.0.0.1:5550 | where the HDMI pipeline listens. Empty = off |
| `LINK_OPTS` | controller | – | extra `artoo_link` options (`artoo_link --help`), e.g. button → flight mode |

Then do the first flight in an open area: hover low, check video and telemetry, and try RTL.

A **firmware update or factory reset** puts back the stock `inittab`, which undoes the conversion. Redo step 10 afterwards.

## 11. Going back to stock

**Over SSH or the console:**
```bash
cp /etc/inittab.sololink /etc/inittab && reboot
```
On the controller, also restore the WiFi config so the channel goes back to what it was:
```bash
cp /etc/hostapd.conf.sololink /etc/hostapd.conf && md5sum $(realpath /etc/hostapd.conf) > /etc/hostapd.conf.md5
```

**From the SD card on Arch**, if you can't log in any more: mount the card's `RWFS` partition and run
```bash
sudo cp /run/media/$USER/RWFS/etc/inittab.sololink /run/media/$USER/RWFS/etc/inittab
```
Or write your backup image back:
```bash
sudo dd if=solo-drone-sd.img of=/dev/sdX bs=4M status=progress conv=fsync
```

## 12. Troubleshooting

| Symptom | Likely cause / fix |
|---|---|
| `ssh: no matching host key type` | step 5 config missing, or use `ssh -o HostKeyAlgorithms=+ssh-rsa` |
| `scp: Connection closed` | use `scp -O` |
| `WARNING: wlan0-ap is not on channel 6` | hostapd kept its old channel: check `grep ^channel= /etc/hostapd.conf`, then run `/etc/init.d/hostapd restart` |
| `bind 0.0.0.0:14550` / `bind ... 5005` errors in `/log/wfb-gs.log` | stock `telem_ctrl` / `stm32` still running and holding those ports: check `ps`, redo the `sed` + `init q` on the controller, then restart the script |
| `could not create mon0` | the radio refused a monitor interface beside the AP. Use `AP_MODE=off` (controller WiFi off, HDMI only) |
| Controller screen still "searching" | `artoo_link` not running, or the stock `stm32` still holds `/dev/ttymxc1`: `ps \| grep stm32`, then repeat the `sed` + `init q` |
| Telemetry on the screen but no video | the drone's `vidlaunch` isn't running: on the drone, `ps \| grep vidlaunch` and `telinit 4` |
| HDMI black, RTSP works | wrong `HDMI_FWD` port (step 6b), or `app_streamer`/`hdmiout` not running (`telinit 4` on the controller) |
| RTSP picture takes seconds to appear | the decoder waits for the next keyframe. Normal for the first second or two |
| Sticks don't move in QGC | on the drone, `ps \| grep pixrc` must show it running. `/log/wfb-gs.log` must say `rc: receiving stick data` |
| Bars empty, nothing received | keys don't match (copy both from the same `wfb_keygen` run), or `CHANNEL`/`MCS` differ between the ends |
| Drone USB console shows nothing | try `/dev/ttyACM1`, check `dmesg`, make sure you're in the `uucp` group |
