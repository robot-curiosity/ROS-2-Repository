#!/usr/bin/env python3
"""READ-ONLY offline: summarize per-ID tick changes in a recording since a marker time.
  ~/robot-arm/.venv/bin/python scripts/since_mark.py RECORDING.jsonl MARK_EPOCH"""
import json, sys
rows = [json.loads(x) for x in open(sys.argv[1]) if x.strip()]
mark = float(sys.argv[2])
rows = [r for r in rows if r["t"] >= mark]
if not rows:
    sys.exit("no samples after mark (recorder stopped?)")
start = rows[0]["ticks"]
print(f"{len(rows)} samples, {rows[-1]['t'] - rows[0]['t']:.0f}s since mark")
for n in start:
    v = [r["ticks"][n] - start[n] for r in rows]
    hi, lo = max(v), min(v)
    if max(abs(hi), abs(lo)) <= 15:
        print(f"  {n:14s} no movement (within ±15)")
        continue
    first = next(x for x in v if abs(x) > 40) if any(abs(x) > 40 for x in v) else v[-1]
    print(f"  {n:14s} first move {'+' if first > 0 else '-'}  range [{lo:+d},{hi:+d}]  end {v[-1]:+d} ticks")
