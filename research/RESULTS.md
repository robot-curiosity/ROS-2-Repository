# Results (sim only, none of this is measured on the robot)

| Item | Method | Benchmark version | Trials | Main metric (95% interval) | Pi 5 / hardware needs | Reproduce with |
|---|---|---|---|---|---|---|
| R1 | `dev_baseline` (dev `BehaviorMachine` + `SafetyStage`, dev commit db3b3bf, robot.yaml as is, blind approach on) | nav_bench v1 | 120 episodes (4 layouts x 3 litter sets x 10 TEST seeds), 1631 items | 740 of 1631 items collected in 10 min = 0.454 (Wilson 0.430-0.478, items within an episode are correlated so this is too narrow); 0.62 items/min (0.55-0.69, over episodes). SIM ONLY | 8 sonars, wheel encoders, CAD camera, YOLO about 5 Hz on the Pi 5, calibrated `blind_pick_x` | `PYTHONPATH=research python3 -m nav_bench.run --method dev_baseline --seeds test --out research/results/nav_bench_v1_dev_baseline_test.csv` |

## R1: nav_bench baseline (SIM ONLY, TEST seeds, run once)

No methods are compared yet; this is the reference row every later navigation
item (R14-R22) is measured against. Per layout (items/min with 95% interval
over 10 seeds x 3 litter sets, collisions per episode): open yard 0.86
(0.70-1.02), 0.0; corridor 0.60 (0.48-0.72), 13.1; yard with obstacles 0.59
(0.47-0.71), 25.8; walls and corners 0.41 (0.31-0.52), 26.2. Full table:
`research/results/nav_bench_v1_dev_baseline_test.csv`.

What the baseline does badly in this sim (each is a hypothesis about dev until
a real test confirms it, not a finding about the robot):

* Open yard: coverage 0.93 but the robot spent on average 226 s per episode
  outside the 8 x 8 m field (open-yard mean 226 s of 600 s; 289 s in the sparse cells). Odometry
  turning loss (assumed 0.85) rotates the rows, so the lawnmower leaves the
  area; final odometry error averages 4.5 m.
* Walls, corners and obstacles: collisions are mostly slow contacts while the
  robot drives along a wall or squeezes past a pole (the contact counter
  re-arms after 1 s free). Coverage drops to 0.59-0.73.
* False picks (a pick with nothing in the zone) average 3.8 per episode, mostly
  from false-positive detections and from odometry error in the blind stretch.

Assumptions that most affect these numbers and need a real measurement: the
turning loss (0.85), the sonar positions and cone, the detector probability
and false-positive rate, and the arm cycle times (8 + 4 + 3 s). R23 will vary
them. Grasp success is fixed at 100 % here (grasping is `grasp_bench`).

