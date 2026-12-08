#!/bin/sh
# 3DR Solo (stock iMX6, stock 3DR/OpenSolo image) -> wfb-ng air unit.
#
# Replaces the SoloLink WiFi (wpa_supplicant client of the controller's AP)
# with wfb-ng packet injection on the same ath9k radio, while keeping the
# proven Solo services:
#   vidlaunch : HDMI capture -> iMX6 VPU H.264 -> RTP to 10.1.1.1:5550
#   pixrc     : RC packets on UDP 5005 -> DSM on /dev/ttymxc2 -> Pixhawk,
#               with its own failsafe (throttle 900us after 0.4 s silence)
# and replacing telem_forwarder by serial_udp (plain MAVLink, no LinkPacket).
#
# Install: copy wfb_tx wfb_rx serial_udp solo-wfb-air.sh and drone.key to /etc/wfb/
# (the Solo's / is a read-only squashfs; /etc is the writable RWFS overlay),
# then apply inittab.patch.txt.
# Run manually first:  solo-wfb-air.sh start   (needs root, which Solo is)
set -u

WLAN=${WLAN:-wlan0}
CHANNEL=${CHANNEL:-6}              # 2.4 GHz only: Solo RF front end + antennas
KEY=${KEY:-/etc/wfb/drone.key}
MCS=${MCS:-1}
VIDEO_FEC_K=${VIDEO_FEC_K:-8}
VIDEO_FEC_N=${VIDEO_FEC_N:-12}
BIN=${BIN:-$(cd "$(dirname "$0")" && pwd)}   # default: wherever this script is installed
LOG=${LOG:-/log/wfb-air.log}

# wfb-ng stream ids (radio ports): match wfb-ng master.cfg + our RC stream
P_VIDEO=0      # 0x00 drone->gs
P_MAV_DN=16    # 0x10 drone->gs
P_MAV_UP=144   # 0x90 gs->drone
P_RC_UP=149    # 0x95 gs->drone (SoloLink RC packets for pixrc)

# old 3.10 kernel: no PACKET_QDISC_BYPASS -> wfb_tx needs -Q
# ath9k: no LDPC TX, keep STBC off for broad compatibility
TXOPTS="-K $KEY -B 20 -G long -S 0 -L 0 -M $MCS -Q"

radio_up() {
    # stop anything that manages wlan0 the SoloLink way (init.d/networking runs
    # 'ifup wlan0' -> wpa_supplicant + udhcpc at boot because StationEnable=True)
    ifdown "$WLAN" 2>/dev/null
    killall -q wpa_supplicant udhcpc hostapd 2>/dev/null
    ip link set "$WLAN" down
    iw dev "$WLAN" set monitor otherbss || iw dev "$WLAN" set type monitor
    ip link set "$WLAN" up
    iw dev "$WLAN" set channel "$CHANNEL" HT20
    iw dev "$WLAN" set txpower fixed 2000 2>/dev/null   # 20 dBm, respect your local rules
}

start() {
    radio_up
    # vidlaunch hard-codes the controller address 10.1.1.1:5550 - make that
    # address local so its RTP stream lands in wfb_tx without patching it
    ip addr add 10.1.1.1/32 dev lo 2>/dev/null

    $BIN/wfb_tx $TXOPTS -p $P_VIDEO -k $VIDEO_FEC_K -n $VIDEO_FEC_N -u 5550 "$WLAN" >>"$LOG" 2>&1 &
    $BIN/wfb_tx $TXOPTS -p $P_MAV_DN -k 1 -n 2 -u 14562 "$WLAN" >>"$LOG" 2>&1 &
    $BIN/wfb_rx -K "$KEY" -p $P_MAV_UP -c 127.0.0.1 -u 14561 "$WLAN" >>"$LOG" 2>&1 &
    $BIN/wfb_rx -K "$KEY" -p $P_RC_UP -c 127.0.0.1 -u 5005 "$WLAN" >>"$LOG" 2>&1 &
    # Pixhawk TELEM: 921600 8N1 RTS/CTS (sololink.conf telemDev/telemBaud/telemFlow)
    $BIN/serial_udp -d /dev/ttymxc1 -b 921600 -r -l 14561 -t 127.0.0.1:14562 >>"$LOG" 2>&1 &
    echo "wfb air started on $WLAN ch $CHANNEL"
}

stop() {
    killall -q wfb_tx wfb_rx serial_udp
    ip addr del 10.1.1.1/32 dev lo 2>/dev/null
}

case "${1:-start}" in
    start) start ;;
    stop) stop ;;
    restart) stop; sleep 1; start ;;
    run) stop; start; wait ;;     # foreground, for inittab respawn
    *) echo "usage: $0 {start|stop|restart|run}"; exit 1 ;;
esac
