#!/usr/bin/env bash
# Start the detector + browser preview INSIDE the existing cleaning-robot container.
# Requires scripts/start_camera.sh on the host. Preview: http://<pi-ip>:8090/
set -euo pipefail
ROOT=/home/christopherg/robot-curiosity/ROS-2-Repository/so101_pickup
LOG=/home/christopherg/so101-data/logs/detector.out
if docker exec cleaning-robot pgrep -f "python .*detector_service.py" >/dev/null; then
  echo "detector already running in container"; exit 0; fi
docker exec -d cleaning-robot bash -c "source /opt/ros/jazzy/setup.bash; source /opt/vision-venv/bin/activate; \
  cd /tmp && exec python $ROOT/vision/detector_service.py >$LOG 2>&1"
for i in $(seq 1 30); do curl -sf -m 1 http://127.0.0.1:8090/status >/dev/null && break; sleep 1; done
curl -sf -m 2 http://127.0.0.1:8090/status | head -c 400; echo
echo "preview: http://$(hostname -I | awk '{print $1}'):8090/   (tailscale: http://$(tailscale ip -4 2>/dev/null | head -1):8090/)"
