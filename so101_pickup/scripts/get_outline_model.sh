#!/usr/bin/env bash
# Fetch the 6 MB click-to-outline model (Google MediaPipe "magic touch") to where settings.toml expects it. Run once on the Pi.
set -euo pipefail
OUT="${1:-/home/christopherg/cleaning-robot/models/magic_touch.tflite}"
SUM=e24338a717c1b7ad8d159666677ef400babb7f33b8ad60c4d96db4ecf694cd25
curl -fsSL -o "$OUT.part" https://storage.googleapis.com/mediapipe-models/interactive_segmenter/magic_touch/float32/1/magic_touch.tflite
echo "$SUM  $OUT.part" | sha256sum -c - && mv "$OUT.part" "$OUT" && echo "saved $OUT; restart the detector (stop_vision.sh, start_vision.sh)"
