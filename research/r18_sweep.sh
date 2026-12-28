#!/bin/bash
# R18: global planning on a grid. Phase 1 (tune): each planner at robot
# radius 0.30 and 0.40 m on the first TUNE seed (12 episodes each, the same
# budget for every planner). Phase 2 (test): the chosen radius, every method
# ONCE on the 10 TEST seeds (120 episodes), plus the A* row with a drawn map.
# The chosen radius is the better of the two on TUNE, per planner (ties: 0.30).
# SIM ONLY. Run from the repo root; phases skip CSVs that exist.
set -e
export PYTHONPATH=research
OUT=research/results/r18
mkdir -p $OUT
tag() { echo "$1" | tr ':=,' '___'; }
run() {  # name seeds prefix extra...
  local f=$OUT/$3_$(tag "$1").csv
  [ -f "$f" ] || python3 -m nav_bench.run --method "$1" --seeds "$2" --out "$f" "${@:4}"
}
if [ "$1" = tune ] || [ -z "$1" ]; then
  for p in astar thetastar rrtstar; do
    for r in 0.30 0.40; do run "glob:$p,inflate=$r" tune tune --n-seeds 1; done
  done
  run "glob:astar,map=prior,inflate=0.30" tune tune --n-seeds 1
  run "glob:astar,map=prior,inflate=0.40" tune tune --n-seeds 1
  # run 2: D* Lite, hybrid A*, a drawn map with a start-pose error
  for r in 0.30 0.40; do
    run "glob:dstarlite,inflate=$r" tune tune --n-seeds 1
    run "glob:hybrid,inflate=$r" tune tune --n-seeds 1
    run "glob:astar,map=prior,perr=0.2,pyaw=10,inflate=$r" tune tune --n-seeds 1
  done
fi
if [ "$1" = test ]; then
  python3 research/r18_report.py chosen > $OUT/chosen.txt
  for name in $(cat $OUT/chosen.txt); do run "$name" test test; done
fi
