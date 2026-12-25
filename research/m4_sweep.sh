#!/usr/bin/env bash
# M4: our yaw_aligned (oracle yaw) and Christopher's mask planner, both in grasp_bench v2,
# on the 150 full-size cases and the 150 small-box cases (research/cases/).
# Run from the repo root:  bash research/m4_sweep.sh   (about 20-25 minutes on 2 cores)
set -euo pipefail
cd "$(dirname "$0")/.."
export PYTHONPATH=research:src/trash_vision
out=research/results
mkdir -p $out/grasp_log
sets="full:research/cases/common_150_reachable.json small:research/cases/small_150_reachable.json"
methods="scripted_yaw_aligned christopher_mask"
run() {  # method set cases tag err form extra...
  m=$1; s=$2; c=$3; tag=$4; err=$5; form=$6; shift 6
  python3 -m grasp_bench.run_cases --method "$m" --cases "$c" --err-mm "$err" --err-form "$form" \
    "$@" --out "$out/grasp_bench_v2_m4_${m}_${s}_${tag}.csv" \
    --jsonl "$out/grasp_log/m4_${m}_${s}_${tag}.jsonl.gz" | tee -a /tmp/m4_sweep.log
}
for m in $methods; do
  for sc in $sets; do
    s=${sc%%:*}; c=${sc#*:}
    run $m $s $c none_0mm 0 per_trial
    run $m $s $c per_trial_5mm 5 per_trial
    run $m $s $c per_frame_5mm 5 per_frame
    run $m $s $c per_frame_5mm_open100 5 per_frame --set open=100
    for mu in 0.2 0.3 0.4; do
      run $m $s $c per_frame_5mm_open100_mu$mu 5 per_frame --set open=100 --friction $mu
    done
  done
done
# extras: his opening (0.9 rad = command 56), and his friction values on the small set (ours only)
for m in $methods; do
  for sc in $sets; do
    s=${sc%%:*}; c=${sc#*:}
    run $m $s $c per_frame_5mm_open56 5 per_frame --set open=56
  done
done
for mu in 0.55 0.85 1.2; do
  for m in $methods; do
    run $m small research/cases/small_150_reachable.json per_frame_5mm_mu$mu 5 per_frame --friction $mu
  done
done
# his planner in his own simulator (needs his branch checked out, see m4_his_sim.py)
# for mu in 0 0.2 0.3 0.4; do
#   PYTHONPATH=/tmp/mj337 python3 research/m4_his_sim.py --his-dir /tmp/his/research/christopher_grasp \
#     --level offset5 --friction $mu --out $out/grasp_bench_v2_m4_his_planner_his_sim_offset5_mu$([ $mu = 0 ] && echo case || echo $mu).csv
# done
