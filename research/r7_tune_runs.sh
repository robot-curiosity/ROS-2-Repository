#!/bin/bash
# R7: TUNE-seed outcomes of every scripted family (training data for the selectors).
# 6 TUNE seeds x 7 objects x 4 error levels x 3 jaw frictions (0.3, 0.6, 1.0 as in the TEST rows).
# One CSV per family, so a stopped run keeps what finished. SIM ONLY.
cd "$(dirname "$0")/.." || exit 1
for fam in yaw_aligned top_down yaw_aligned_s20 angled side sweep ground_push; do
  out=research/results/r7_tune_$fam.csv
  [ -s "$out" ] && continue
  PYTHONPATH=research python3 -m grasp_bench.run --method scripted_$fam --seeds tune \
    --n-seeds 6 --friction 0.3,0.6,1.0 --out "$out" --workers 2 > /tmp/r7_$fam.log 2>&1
done
