#!/usr/bin/env bash
# M7 run 3 (SIM ONLY). Release pitch and the bag present during the carry, TUNE seeds,
# jaw friction 1.0, hard bag (the default must reproduce run 1: 150 in the bag of 560).
# Usage: bash research/m7_run3_sweep.sh pitch | early | test PITCH
set -euo pipefail
cd "$(dirname "$0")/.."
export PYTHONPATH=research:src/trash_vision
OUT=research/results
run() { python3 -m grasp_bench.drop_run "$@"; }
case "$1" in
  pitch) run --seeds tune --friction 1.0 --variants hard --pitch 0,75,60,45 --out $OUT/grasp_bench_v2_m7r3_tune_pitch.csv ;;
  early) run --seeds tune --friction 1.0 --variants hard --bag-early 1 --out $OUT/grasp_bench_v2_m7r3_tune_early.csv ;;
  test) run --seeds test --friction 0.3,0.6,1.0 --variants hard --pitch "$2" --out $OUT/grasp_bench_v2_m7r3_test_pitch$2.csv ;;
esac
