#!/usr/bin/env bash
# Run a vision/ script in a throwaway container: no network, no devices, no capabilities,
# code read-only. Optional DATA=dir is mounted read-only at /data; output goes to stdout.
#   scripts/in_vision_container.sh calib_tools.py selftest
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
exec docker run --rm --network none --cap-drop ALL --read-only --tmpfs /tmp --security-opt no-new-privileges \
  --user 1000:1000 -e HOME=/tmp -e YOLO_CONFIG_DIR=/tmp -e PYTHONDONTWRITEBYTECODE=1 -v "$ROOT:/app:ro" \
  ${DATA:+-v "$(realpath "$DATA"):/data:ro"} ${MODEL:+-v "$(realpath "$MODEL"):/models/m_ncnn_model:ro"} -w /tmp \
  --entrypoint /opt/vision-venv/bin/python cleaning-robot-ros2:latest "/app/vision/$1" "${@:2}"
