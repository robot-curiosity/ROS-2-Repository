#!/usr/bin/env bash
# M3: every method on the 200-case common set at 5 mm (per_trial, per_frame) and 0 mm.
# Run from the repo root:  bash research/m3_sweep.sh   (about 15-20 minutes on 2 cores)
set -euo pipefail
cd "$(dirname "$0")/.."
export PYTHONPATH=research:src/trash_vision
methods="dev_baseline scripted_top_down scripted_angled scripted_side scripted_yaw_aligned scripted_yaw_aligned_s20 scripted_sweep scripted_ground_push"
for m in $methods; do
  for setting in "5 per_trial" "5 per_frame" "0 per_trial"; do
    set -- $setting
    tag="${2}_${1}mm"
    [ "$1" = 0 ] && tag="none_0mm"
    python3 -m grasp_bench.run_cases --method "$m" --cases research/cases/common_200_full.json \
      --err-mm "$1" --err-form "$2" \
      --out "research/results/grasp_bench_v2_m3_${m}_${tag}.csv" \
      --jsonl "research/results/grasp_log/m3_${m}_${tag}.jsonl.gz" | tee -a /tmp/m3_sweep.log
  done
done
