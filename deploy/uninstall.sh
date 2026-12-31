#!/bin/bash
# Remove the Curiosity auto-start units. Usage: sudo deploy/uninstall.sh
set -uo pipefail
NODES="pico_bridge ultrasonic detector arm gps_imu behavior"
if [ "$(id -u)" -ne 0 ]; then
    echo "Run with sudo." >&2
    exit 1
fi
systemctl stop curiosity.target 2>/dev/null
for n in $NODES; do
    systemctl stop "curiosity-node@$n.service" 2>/dev/null
    systemctl disable "curiosity-node@$n.service" 2>/dev/null
done
systemctl disable curiosity.target 2>/dev/null
rm -f /etc/systemd/system/curiosity-node@.service \
    /etc/systemd/system/curiosity.target \
    /etc/systemd/journald.conf.d/curiosity.conf \
    /etc/tmpfiles.d/curiosity.conf \
    /usr/local/bin/curiosity-run
systemctl daemon-reload
echo "Removed. Nodes no longer start on boot."
