#!/bin/sh
# Install artoo-bridge on the controller SBC (Debian/Ubuntu/Armbian/Raspberry Pi OS).
set -e
cd "$(dirname "$0")"
install -d /opt/artoo-bridge
cp -r artoo_bridge tools /opt/artoo-bridge/
[ -f /etc/artoo-bridge.conf ] || install -m 644 artoo-bridge.conf.example /etc/artoo-bridge.conf
install -m 644 systemd/artoo-bridge.service /etc/systemd/system/
# uinput backend needs the module
grep -qx uinput /etc/modules 2>/dev/null || echo uinput >> /etc/modules
systemctl daemon-reload
systemctl enable artoo-bridge
echo "edit /etc/artoo-bridge.conf, then: systemctl start artoo-bridge; journalctl -fu artoo-bridge"
