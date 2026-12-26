#!/usr/bin/env python3
"""READ-ONLY: record all servo ticks at 10 Hz to a JSONL file for DURATION seconds.
Used to verify joint->ID mapping and directions while the operator moves joints by hand.
  ~/robot-arm/.venv/bin/python scripts/record_ticks.py OUT.jsonl DURATION_S
"""
import json, sys, time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from so101_pickup.feetech import FeetechBus  # noqa: E402
from so101_pickup.runtime import CFG, IDS  # noqa: E402
out, dur = sys.argv[1], float(sys.argv[2])
with FeetechBus(CFG["bus"]["port"], CFG["bus"]["baudrate"]) as bus, open(out, "a") as f:
    t_end = time.time() + dur
    while time.time() < t_end:
        f.write(json.dumps({"t": time.time(), "ticks": {n: bus.present_position(i) for n, i in IDS.items()}}) + "\n")
        f.flush()
        time.sleep(0.1)
