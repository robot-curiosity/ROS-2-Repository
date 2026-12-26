#!/usr/bin/env bash
# M7 run 2 (SIM ONLY). Carry loss diagnosis on the TUNE seeds, jaw friction 1.0 and 0.3,
# plus friction 0.2 and 0.8 for the default settings; then the TEST rows for 0.2 and 0.8.
# Usage: bash research/m7_run2_sweep.sh tune | test
set -euo pipefail
cd "$(dirname "$0")/.."
export PYTHONPATH=research:src/trash_vision
OUT=research/results
run() { python3 -m grasp_bench.drop_run "$@"; }
if [ "$1" = tune ]; then
  # the default must reproduce run 1 (150 in the bag out of 560 at friction 1.0)
  run --seeds tune --friction 1.0 --variants hard --out $OUT/grasp_bench_v2_m7r2_tune_base.csv
  run --seeds tune --friction 1.0 --variants hard --carry-speed 10,15,60 --out $OUT/grasp_bench_v2_m7r2_tune_speed.csv
  run --seeds tune --friction 1.0 --variants hard --via-up 0.10,0.20 --out $OUT/grasp_bench_v2_m7r2_tune_via.csv
  run --seeds tune --friction 0.2,0.8 --variants hard --out $OUT/grasp_bench_v2_m7r2_tune_friction.csv
else
  for v in none hard soft; do
    run --seeds test --friction 0.2,0.8 --variants $v --out $OUT/grasp_bench_v2_m7r2_test_$v.csv
  done
fi
