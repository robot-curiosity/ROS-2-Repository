#!/bin/bash
# R16: order of pickup. Phase 1 (TUNE, 2 seeds = 24 episodes per setting): the
# one shared setting, how many sightings make an item "real" (ms=2 or ms=3),
# is chosen with the `nearest` policy and then used for every policy (same
# tuning budget for all). Phase 2: each policy ONCE on the 10 TEST seeds
# (120 episodes). The dev baseline row is the R1 v2 file. SIM ONLY.
# Run from the repo root: bash research/r16_sweep.sh tune, then
# MS=<chosen> bash research/r16_sweep.sh test <policy> (one policy per call,
# about 6 min each). The shared setting chosen on TUNE is written to
# research/results/r16/chosen_ms.txt by `research/r16_report.py tune`.
set -e
export PYTHONPATH=research
OUT=research/results/r16
mkdir -p $OUT
tag() { echo "$1" | tr ':=,' '___'; }
if [ "$1" = "tune" ]; then
  for ms in 2 3; do
    f=$OUT/tune_order_nearest_ms_$ms.csv
    [ -f $f ] || python3 -m nav_bench.run --method "order:nearest,ms=$ms" \
        --seeds tune --n-seeds 2 --out $f
  done
elif [ "$1" = "test" ]; then
  MS=${MS:-$(cat $OUT/chosen_ms.txt)}
  v="order:$2,ms=$MS"
  f=$OUT/test_$(tag $v).csv
  [ -f $f ] || python3 -m nav_bench.run --method "$v" --seeds test --out $f
else
  echo "usage: $0 tune | test <nearest|tour|orient|row>"; exit 1
fi
