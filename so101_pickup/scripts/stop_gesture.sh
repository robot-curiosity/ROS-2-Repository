#!/usr/bin/env bash
# Stop the gesture service. SIGTERM -> service cancels any running gesture and holds first.
PID=/home/christopherg/so101-data/logs/gesture.pid
if [ -f "$PID" ] && kill -0 "$(cat "$PID")" 2>/dev/null; then
  P=$(cat "$PID"); kill -TERM "$P"
  for i in $(seq 1 20); do kill -0 "$P" 2>/dev/null || break; sleep 0.25; done
  if kill -0 "$P" 2>/dev/null; then echo "still running (pid $P)"; exit 1; fi
  rm -f "$PID"; echo "gesture service stopped"
else echo "not running"; fi
