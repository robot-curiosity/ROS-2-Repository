#!/usr/bin/env bash
# Stop the detector service (container) and, with --camera, the host camera producer.
docker exec cleaning-robot pkill -f detector_service.py && echo "detector stopped" || echo "detector not running"
[ "${1:-}" = "--camera" ] && { pkill -x rpicam-vid && echo "camera stopped" || echo "camera not running"; }
true
