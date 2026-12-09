#!/bin/sh
# 3DR Solo controller (stock iMX6 + ath9k, stock 3DR/OpenSolo image) -> wfb-ng ground station.
#
# Counterpart of Drone/stock-imx6/solo-wfb-air.sh. Same radio, same antennas, same
# STM32 (stock or this repo's firmware), but the drone link is wfb-ng instead of
# the SoloLink WiFi association:
#
#   drone ==wfb 0x00 video==>  wfb_rx :5560 -> artoo_link -> app_streamer :5550 -> hdmiout (HDMI port)
#                                                       \-> RTSP rtsp://10.1.1.1:8554/solo (tablet)
#                                                       \-> UDP :5600 to each connected GCS
#   drone ==wfb 0x10 mavlink=> wfb_rx :14600 -> artoo_link -> artoo LCD (STM32), QGC (UDP 14550), MP (TCP 5760)
#   drone <=wfb 0x90 mavlink== wfb_tx :14551 <- artoo_link <- GCS + STM32 (Fly/RTL buttons)
#   drone <=wfb 0x95 rc======= wfb_tx :5005  <- artoo_link <- STM32 sticks (stock 26 byte SoloLink RC)
#
# The controller keeps its WiFi access point for the tablet/phone (hostapd on the
# same ath9k). A monitor interface is added next to the AP for wfb-ng, so both
# share one channel. AP_MODE=off gives the radio to wfb-ng only (HDMI only, no tablet).
#
# Install: copy wfb_tx wfb_rx artoo_link solo-wfb-gs.sh to /usr/local/bin,
# gs.key to /etc/wfb/, then apply inittab.patch.txt.
set -u

PHY=${PHY:-phy0}
AP_IF=${AP_IF:-wlan0-ap}          # stock SoloLink AP interface (created by init.d/netinit)
MON=${MON:-mon0}
AP_MODE=${AP_MODE:-keep}          # keep | off
HOSTAPD_CONF=${HOSTAPD_CONF:-/etc/hostapd.conf}
CHANNEL=${CHANNEL:-6}             # must match the drone
KEY=${KEY:-/etc/wfb/gs.key}
MCS=${MCS:-1}
BIN=${BIN:-$(cd "$(dirname "$0")" && pwd)}   # default: wherever this script is installed
LOG=${LOG:-/log/wfb-gs.log}
GCS_BCAST=${GCS_BCAST:-10.1.1.255:14550}
HDMI_FWD=${HDMI_FWD:-127.0.0.1:5550}   # stock app_streamer input; empty = no HDMI copy
UNITS=${UNITS:-metric}
LINK_OPTS=${LINK_OPTS:-}          # extra artoo_link options, e.g. --button a.click_release=mode:5

P_VIDEO=0; P_MAV_DN=16; P_MAV_UP=144; P_RC_UP=149
# FEC for the small streams (RC, MAVLink): k=1, n copies of every packet. wfb-ng's
# default is n=2; 3 costs almost nothing at these rates and turns e.g. 20 % frame loss
# into ~1 % packet loss instead of ~4 %. The receiver learns n from the session, so the
# two ends don't have to match.
SMALL_FEC_N=${SMALL_FEC_N:-3}
TXOPTS="-K $KEY -B 20 -G long -S 0 -L 0 -M $MCS -Q"

fix_hostapd_channel() {
    # ACS / auto channel would move the AP (and with it wfb-ng) away from the drone.
    # SoloLink's /etc/init.d/configinit checks hostapd.conf against hostapd.conf.md5 at
    # every boot and restores it from .back/.orig (default SSID + password) on mismatch,
    # so the .md5 must be rewritten after any edit.
    [ -f "$HOSTAPD_CONF" ] || return 0
    if ! grep -q "^channel=$CHANNEL\$" "$HOSTAPD_CONF"; then
        [ -f "$HOSTAPD_CONF.sololink" ] || cp "$HOSTAPD_CONF" "$HOSTAPD_CONF.sololink"
        sed -i -e "s/^channel=.*/channel=$CHANNEL/" "$HOSTAPD_CONF"
        grep -q '^channel=' "$HOSTAPD_CONF" || echo "channel=$CHANNEL" >> "$HOSTAPD_CONF"
        md5sum "$(realpath "$HOSTAPD_CONF")" > "$HOSTAPD_CONF.md5"
        sync
        echo "hostapd.conf: channel=$CHANNEL"
    fi
    # Restart hostapd directly, NOT via /etc/init.d/hostapd: that script runs
    # 'hostapdconfig.py --channel wlan0', which rewrites channel=0 (auto/ACS) whenever
    # wlan0 is not associated - always the case on the controller. So at every boot
    # the AP comes up on an auto-picked channel and has to be moved here.
    if ! iw dev "$AP_IF" info 2>/dev/null | grep -q "channel $CHANNEL "; then
        echo "moving the AP to channel $CHANNEL (restarting hostapd)"
        start-stop-daemon -K -x /usr/sbin/hostapd 2>/dev/null || killall hostapd 2>/dev/null
        sleep 1
        /usr/sbin/hostapd -B "$HOSTAPD_CONF"
        sleep 3
    fi
}

radio_up() {
    iw dev "$MON" del 2>/dev/null
    if [ "$AP_MODE" = keep ]; then
        fix_hostapd_channel
        # monitor vif beside the AP: follows the AP's channel, cannot set its own
        iw phy "$PHY" interface add "$MON" type monitor flags otherbss || return 1
        ip link set "$MON" up
    else
        killall -q hostapd wpa_supplicant udhcpc 2>/dev/null
        for i in $(iw dev | awk '/Interface/ {print $2}'); do ip link set "$i" down; done
        iw phy "$PHY" interface add "$MON" type monitor flags otherbss || return 1
        ip link set "$MON" up
        iw dev "$MON" set channel "$CHANNEL" HT20
    fi
    iw dev "$MON" set txpower fixed 2000 2>/dev/null   # 20 dBm, respect your local rules
    # a monitor vif sharing the radio with the AP reports no channel of its own
    # (seen on the Solo's 3.10 kernel), so check the interface that owns the channel
    CHK=$MON
    [ "$AP_MODE" = keep ] && CHK=$AP_IF
    iw dev "$CHK" info | grep -q "channel $CHANNEL " ||
        echo "WARNING: $CHK is not on channel $CHANNEL: $(iw dev "$CHK" info | grep channel)"
}

start() {
    radio_up || { echo "could not create $MON"; exit 1; }
    $BIN/wfb_tx $TXOPTS -p $P_MAV_UP -k 1 -n $SMALL_FEC_N -u 14551 "$MON" >>"$LOG" 2>&1 &
    $BIN/wfb_tx $TXOPTS -p $P_RC_UP -k 1 -n $SMALL_FEC_N -u 5005 "$MON" >>"$LOG" 2>&1 &
    # both receivers print link stats (RSSI, FEC, lost) once a second; artoo_link merges
    # them into RADIO_STATUS for the artoo signal bars and the GCS. The MAVLink stream
    # always carries traffic (heartbeats); video only does with a camera on HDMI.
    set -- --stm32 /dev/ttymxc1 --rc 127.0.0.1:5005 \
        --mav-in 14600 --mav-out 127.0.0.1:14551 \
        --gcs-port 14550 --gcs-bcast "$GCS_BCAST" --tcp 5760 \
        --video-in 5560 --video-gcs-port 5600 --rtsp 8554 \
        --units "$UNITS" --shot "wfb-ng" --stats-stdin
    [ -n "$HDMI_FWD" ] && set -- "$@" --video-fwd "$HDMI_FWD"
    ( { $BIN/wfb_rx -K "$KEY" -p $P_MAV_DN -c 127.0.0.1 -u 14600 -l 1000 "$MON" 2>>"$LOG" &
        $BIN/wfb_rx -K "$KEY" -p $P_VIDEO -c 127.0.0.1 -u 5560 -l 1000 "$MON" 2>>"$LOG"
        wait; } | $BIN/artoo_link "$@" $LINK_OPTS >>"$LOG" 2>&1 ) &
    echo "wfb gs started on $MON ch $CHANNEL (AP_MODE=$AP_MODE)"
}

stop() {
    killall -q artoo_link wfb_tx wfb_rx
    iw dev "$MON" del 2>/dev/null
}

case "${1:-start}" in
    start) start ;;
    stop) stop ;;
    restart) stop; sleep 1; start ;;
    run) stop; start; wait ;;
    *) echo "usage: $0 {start|stop|restart|run}"; exit 1 ;;
esac
