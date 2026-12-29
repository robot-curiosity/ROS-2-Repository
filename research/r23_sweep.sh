#!/bin/bash
# R23: design-parameter sensitivity (SIM ONLY). Resumable: rerun a command
# until it prints "0 of N points still to do". About 9 min per 85 points.
#   research/r23_sweep.sh        # Morris (140 points), Sobol (288), tables
set -e
export PYTHONPATH=research
for i in 1 2 3; do python3 -m sensitivity.run morris --max-seconds 500; done
F=sonar_gap,sonars,cam_height,cam_vfov,slip,cam_pitch,zone_scale
for i in 1 2 3 4; do python3 -m sensitivity.run sobol --factors $F --n 32 --max-seconds 500; done
python3 -m sensitivity.report
