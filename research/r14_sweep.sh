#!/bin/bash
# R14: coverage patterns. Phase 1 tunes the row/loop spacing of each pattern
# that has one on 2 TUNE seeds (same budget: 1.0, 1.56 = dev default, 2.2 m).
# Phase 2 (r14_pick.py) runs each pattern once on the 10 TEST seeds.
# SIM ONLY. Run from the repo root. About 25 min for phase 1, 60 for phase 2.
set -e
export PYTHONPATH=research
OUT=research/results/r14
mkdir -p $OUT
for pat in lawnmower spiral_in expanding_square perimeter_rows cells; do
  for sp in 1.0 1.56 2.2; do
    f=$OUT/tune_${pat}_${sp}.csv
    [ -f $f ] || python3 -m nav_bench.run --method "pat:${pat}@${sp}" --seeds tune --n-seeds 2 --out $f
  done
done
for pat in random_bounce frontier; do
  f=$OUT/tune_${pat}.csv
  [ -f $f ] || python3 -m nav_bench.run --method "pat:${pat}" --seeds tune --n-seeds 2 --out $f
done
python3 research/r14_pick.py
