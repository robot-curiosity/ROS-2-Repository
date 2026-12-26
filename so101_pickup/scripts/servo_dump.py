#!/usr/bin/env python3
"""READ-ONLY: dump EEPROM limits, offsets and RAM state of servos 1..6 to JSON.

Never writes to the bus. Usage:
  ~/robot-arm/.venv/bin/python so101_pickup/scripts/servo_dump.py [--out logs/servo_dump.json]
"""
import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from so101_pickup.config import load_config  # noqa: E402
from so101_pickup.feetech import FeetechBus  # noqa: E402


def main():
    cfg = load_config()
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=None)
    args = ap.parse_args()
    out = {"time": time.strftime("%Y-%m-%dT%H:%M:%S%z"), "port": cfg["bus"]["port"], "servos": {}}
    with FeetechBus(cfg["bus"]["port"], cfg["bus"]["baudrate"]) as bus:
        for name, j in cfg["joints"].items():
            sid = j["id"]
            out["servos"][name] = bus.snapshot(sid) if bus.ping(sid) else {"id": sid, "error": "no ping"}
    text = json.dumps(out, indent=1)
    print(text)
    if args.out:
        Path(args.out).parent.mkdir(parents=True, exist_ok=True)
        Path(args.out).write_text(text)


if __name__ == "__main__":
    main()
