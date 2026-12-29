#!/bin/bash
# R20: position tracking. Every row is dev's behavior fed a different pose.
#   research/r20_sweep.sh tune   # 2 TUNE seeds (a sanity run: the filter's
#                                # noise levels are NOT tuned on results)
#   research/r20_sweep.sh test   # 10 TEST seeds, once
# SIM ONLY. Run from the repo root. About 1 min per row for tune, 5 for test.
set -e
export PYTHONPATH=research
OUT=research/results/r20
mkdir -p $OUT
phase=${1:-tune}
for m in odom gyro gps gyro+gps gyro+tags gyro+tags8 gyro+gps+tags vo gyro+vo; do
  f=$OUT/${phase}_trk_${m//+/_}.csv
  [ -f $f ] && continue
  if [ "$phase" = tune ]; then
    python3 -m nav_bench.run --method "trk:$m" --seeds tune --n-seeds 2 --out $f
  else
    python3 -m nav_bench.run --method "trk:$m" --seeds test --out $f
  fi
done
