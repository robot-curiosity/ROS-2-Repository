#!/bin/bash
# Install the Curiosity auto-start units. Run on the Pi after `colcon build`:
#   sudo deploy/install.sh [workspace]     (default: ~/curiosity_ws of the user)
# Nodes start on boot with behavior disabled. Remove with deploy/uninstall.sh.
set -euo pipefail
NODES="pico_bridge ultrasonic detector arm gps_imu behavior"
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [ "$(id -u)" -ne 0 ]; then
    echo "Run with sudo." >&2
    exit 1
fi
user="${SUDO_USER:-}"
if [ -z "$user" ] || [ "$user" = "root" ]; then
    echo "Run it with sudo from the robot user's account (not as root)." >&2
    exit 1
fi
home="$(getent passwd "$user" | cut -d: -f6)"
ws="${1:-$home/curiosity_ws}"
if [ ! -f "$ws/install/setup.bash" ]; then
    echo "No built workspace at $ws (run colcon build first)." >&2
    exit 1
fi

install -m 0755 "$here/curiosity-run" /usr/local/bin/curiosity-run
sed -e "s|@USER@|$user|g" -e "s|@WS@|$ws|g" \
    "$here/curiosity-node@.service" > /etc/systemd/system/curiosity-node@.service
install -m 0644 "$here/curiosity.target" /etc/systemd/system/curiosity.target
mkdir -p /etc/systemd/journald.conf.d
install -m 0644 "$here/journald-curiosity.conf" \
    /etc/systemd/journald.conf.d/curiosity.conf
sed -e "s|@HOME@|$home|g" "$here/curiosity-tmpfiles.conf" \
    > /etc/tmpfiles.d/curiosity.conf

systemctl daemon-reload
systemctl restart systemd-journald
systemctl enable curiosity.target
for n in $NODES; do
    systemctl enable "curiosity-node@$n.service"
done
echo "Installed. Start now: sudo systemctl start curiosity.target (or reboot)."
echo "Logs: journalctl -u 'curiosity-node@*' -f"
