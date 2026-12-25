#!/usr/bin/env bash
# M4: planners in HIS simulator (his code unchanged except the planner swap in m4_his_sim.py).
# Needs his branch checked out and mujoco 3.3.7, see the docstring of m4_his_sim.py.
# About 3 minutes per row on 2 cores.   bash research/m4_his_sim_sweep.sh
set -euo pipefail
cd "$(dirname "$0")/.."
export PYTHONPATH=/tmp/mj337
his=${HIS_DIR:-/tmp/his/research/christopher_grasp}
out=research/results
for planner in ours his_short his; do
  for mu in 0 0.2 0.3 0.4; do
    tag=$([ "$mu" = 0 ] && echo case || echo "$mu")
    f=$out/grasp_bench_v2_m4_${planner}_planner_his_sim_offset5_mu$tag.csv
    [ "$planner" = his ] && f=$out/grasp_bench_v2_m4_his_planner_his_sim_offset5_mu$tag.csv.rerun
    python3 research/m4_his_sim.py --his-dir "$his" --planner "$planner" --level offset5 \
      --friction "$mu" --out "$f"
  done
done
