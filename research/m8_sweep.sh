#!/usr/bin/env bash
# M8: dev's new grab, then the wrist turned to the item's direction.
# Run from the repo root after `bash research/refresh_dev_snapshot.sh`:
#   bash research/m8_sweep.sh tune   # picks the jaw-offset geometry (TUNE seeds, about 12 minutes)
#   bash research/m8_sweep.sh test OFFSET   # OFFSET = closing or radial; the TEST rows, once (about 15 minutes)
#   bash research/m8_sweep.sh common OFFSET # the 150 common cases at 5 mm (about 3 minutes)
set -euo pipefail
cd "$(dirname "$0")/.."
export PYTHONPATH=research:src/trash_vision
R=research/results
fr=0.3,0.6,1.0
sfx() { [ "$1" = radial ] && echo _radial || echo ""; }
case "${1:-}" in
tune)
  for m in dev_baseline dev_wrist_oracle dev_wrist_oracle_radial; do
    python3 -m grasp_bench.run --method $m --seeds tune --friction $fr --out $R/grasp_bench_v2_m8_${m}_tune.csv
  done ;;
test)
  off=${2:?offset}
  for mode in oracle s10 s20 box; do
    m=dev_wrist_${mode}$(sfx $off)
    python3 -m grasp_bench.run --method $m --seeds test --friction $fr --out $R/grasp_bench_v2_m8_${m}_test.csv
  done ;;
common)
  off=${2:?offset}
  python3 -m grasp_bench.run_cases --method dev_baseline --cases research/cases/common_150_reachable.json --err-mm 5 --err-form per_trial --out $R/grasp_bench_v2_m8_dev_baseline_new_grab_per_trial_5mm.csv --jsonl $R/grasp_log/m8_dev_baseline_new_grab_per_trial_5mm.jsonl.gz
  for mode in oracle s10 s20 box; do
    m=dev_wrist_${mode}$(sfx $off)
    python3 -m grasp_bench.run_cases --method $m --cases research/cases/common_150_reachable.json --err-mm 5 --err-form per_trial --out $R/grasp_bench_v2_m8_${m}_per_trial_5mm.csv --jsonl $R/grasp_log/m8_${m}_per_trial_5mm.jsonl.gz
  done ;;
*) echo "usage: m8_sweep.sh tune | test OFFSET | common OFFSET"; exit 2 ;;
esac
