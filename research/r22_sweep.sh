#!/bin/bash
# R22: end to end. The full stack, the stack with one layer removed at a time,
# and the stack with the belief search. Nothing is tuned here: every layer
# keeps the setting its own item chose on TUNE seeds.
#   research/r22_sweep.sh tune   # 2 TUNE seeds, sanity only
#   research/r22_sweep.sh test   # 10 TEST seeds, once
# SIM ONLY. Run from the repo root. About 3 min per row for test.
set -e
export PYTHONPATH=research
OUT=research/results/r22
mkdir -p $OUT
phase=${1:-tune}
declare -A ROWS=(
  [dev]="dev_baseline"
  [full]="stack:"
  [no_pose]="stack:pose=odom"
  [no_search]="stack:search=lawn"
  [no_order]="stack:order=none"
  [no_avoid]="stack:avoid=dev"
  [no_appr]="stack:appr=dev"
  [belief]="stack:search=belief"
)
for k in dev full no_pose no_search no_order no_avoid no_appr belief; do
  f=$OUT/${phase}_$k.csv
  [ -f $f ] && continue
  if [ "$phase" = tune ]; then
    python3 -m nav_bench.run --method "${ROWS[$k]}" --seeds tune --n-seeds 2 --out $f
  else
    python3 -m nav_bench.run --method "${ROWS[$k]}" --seeds test --out $f
  fi
done
