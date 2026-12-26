#!/usr/bin/env bash
# M7 run 1 (SIM ONLY). One-factor-at-a-time sweep on the TUNE seeds, jaw friction 1.0
# (the setting with the most items held), then the TEST rows, each run once.
# Usage: bash research/m7_sweep.sh tune | test
set -euo pipefail
cd "$(dirname "$0")/.."
export PYTHONPATH=research:src/trash_vision
OUT=research/results
run() { python3 -m grasp_bench.drop_run "$@"; }
if [ "$1" = tune ]; then
  run --seeds tune --friction 1.0 --variants hard --out $OUT/grasp_bench_v2_m7_tune_base.csv
  run --seeds tune --friction 1.0 --variants none,soft --out $OUT/grasp_bench_v2_m7_tune_variants.csv
  run --seeds tune --friction 1.0 --variants hard --above 0.08,0.12 --out $OUT/grasp_bench_v2_m7_tune_above.csv
  run --seeds tune --friction 1.0 --variants hard --aim-dx 0.08,0.12,0.16 --out $OUT/grasp_bench_v2_m7_tune_aim.csv
  run --seeds tune --friction 1.0 --variants hard --open-speed 25,400 --out $OUT/grasp_bench_v2_m7_tune_speed.csv
  run --seeds tune --friction 1.0 --variants hard --open-to 50 --out $OUT/grasp_bench_v2_m7_tune_opento.csv
else
  for v in none hard soft; do
    run --seeds test --friction 0.3,0.6,1.0 --variants $v --out $OUT/grasp_bench_v2_m7_test_$v.csv
  done
fi
