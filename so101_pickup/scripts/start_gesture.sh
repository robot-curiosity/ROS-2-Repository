#!/usr/bin/env bash
# Vision-triggered pickup gesture service (host). SIMULATION unless "--live" is passed
# (and every [physical] gate in config/settings.toml is true). UI: http://<pi-ip>:8091/
set -euo pipefail
ROOT=/home/christopherg/robot-curiosity/ROS-2-Repository/so101_pickup
LOG=/home/christopherg/so101-data/logs/gesture.out
PID=/home/christopherg/so101-data/logs/gesture.pid
if [ -f "$PID" ] && kill -0 "$(cat "$PID")" 2>/dev/null; then echo "gesture service already running (pid $(cat "$PID"))"; exit 0; fi
MODE=""; [ "${1:-}" = "--live" ] && MODE="--live"   # LIVE: service enforces [physical] gates + per-run UI approval
nohup ~/robot-arm/.venv/bin/python "$ROOT/scripts/gesture_service.py" $MODE >"$LOG" 2>&1 &
echo $! >"$PID"
for i in $(seq 1 20); do curl -sf -m 1 http://127.0.0.1:8091/status >/dev/null && break; sleep 0.5; done
curl -sf -m 2 http://127.0.0.1:8091/status >/dev/null && echo "UI: http://$([ -n "$MODE" ] && echo 127.0.0.1 || hostname -I | awk '{print $1}'):8091/ ($([ -n "$MODE" ] && echo "LIVE: page on the Pi only, use ssh -L 8091:127.0.0.1:8091; each trigger needs APPROVE; CANCEL holds" || echo "SIMULATION; physical arm not commanded"))" || { echo "failed:"; tail -20 "$LOG"; exit 1; }
