#!/bin/bash
# R15: belief-map search. Phase 1 runs every variant on 2 TUNE seeds (24
# episodes each, the same budget R14 gave each spacing). Phase 2 runs every
# variant ONCE on the 10 TEST seeds (120 episodes each). The headline variant
# is the best of the four candidates on TUNE; the edge-prior row is a
# deliberate test of a wrong prior and is not a candidate. SIM ONLY.
# Run from the repo root. About 6 min for phase 1, 30 min for phase 2.
set -e
export PYTHONPATH=research
OUT=research/results/r15
mkdir -p $OUT
VARIANTS="belief belief:find=4 belief:scan=1 belief:find=4,scan=1 belief:edge=2"
tag() { echo "$1" | tr ':=,' '___'; }
for v in $VARIANTS; do
  f=$OUT/tune_$(tag $v).csv
  [ -f $f ] || python3 -m nav_bench.run --method "$v" --seeds tune --n-seeds 2 --out $f
done
if [ "$1" != "tune" ]; then
  for v in $VARIANTS; do
    f=$OUT/test_$(tag $v).csv
    [ -f $f ] || python3 -m nav_bench.run --method "$v" --seeds test --out $f
  done
fi
