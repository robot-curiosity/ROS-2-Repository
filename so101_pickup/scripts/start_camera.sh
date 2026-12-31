#!/usr/bin/env bash
# Host-side camera producer: the ONLY owner of the IMX708. Publishes MPEG-TS on
# UDP 127.0.0.1:5000; the container (network=host) is the only consumer.
# Focus is MANUAL and fixed: autofocus changes the image->table mapping.
# LENS_POSITION is in dioptres (1/metres): 2.5 = focused at 0.4 m.
set -euo pipefail
LENS_POSITION="${LENS_POSITION:-2.5}"
LOG=/home/christopherg/so101-data/logs/camera.log
if pgrep -x rpicam-vid >/dev/null; then echo "rpicam-vid already running (pid $(pgrep -x rpicam-vid)); not starting a second owner"; exit 0; fi
nohup rpicam-vid --timeout 0 --nopreview --width 640 --height 480 \
  --framerate 15 --codec libav --libav-format mpegts --inline --intra 15 \
  --autofocus-mode manual --lens-position "$LENS_POSITION" \
  --output "udp://127.0.0.1:5000?pkt_size=1316" >"$LOG" 2>&1 &
sleep 2
pgrep -x rpicam-vid >/dev/null && echo "camera started pid $(pgrep -x rpicam-vid), lens=$LENS_POSITION, log $LOG" || { echo "camera failed:"; tail -20 "$LOG"; exit 1; }
