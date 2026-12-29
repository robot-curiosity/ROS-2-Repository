# nav_bench (version 1, SIM ONLY)

A fast 2D simulator for comparing ways to search for, drive to and collect
litter. Pure Python and numpy (no numba available here), about 2-5 s of wall
time per 10-minute episode. Nothing here is measured on the robot.

    pip install -r research/requirements.txt
    PYTHONPATH=research python3 -m nav_bench.run --method dev_baseline --seeds tune --out /tmp/x.csv
    PYTHONPATH=research python3 -m pytest research/tests/test_nav_bench.py -q

`--seeds tune` is for development, `--seeds test` once for a reported row.
TUNE seeds are 1000-1009, TEST seeds 2000-2009 (`world.TUNE_SEEDS`,
`world.TEST_SEEDS`). One episode = one layout x one litter set x one seed, 600 s.
The full set is 4 layouts x 3 litter sets x 10 seeds = 120 episodes.

## Scenarios

| Layout | Size | Content |
|---|---|---|
| `open_yard` | 8 x 8 m, no walls | nothing; the edge is a marked line, the robot may leave (`time_outside_s`) |
| `yard_obstacles` | 8 x 8 m, no walls | 6 benches (1.2 x 0.45), 5 poles (r 0.08), 4 planters (r 0.35) |
| `walls_corners` | 8 x 8 m, walled | 2-3 interior wall segments with L-shaped returns |
| `corridor` | 14 x 2.4 m, walled | empty, robot starts in the middle third facing along it |

Litter: `sparse` 6 items, `dense` 20, `clustered` 3 clusters of 4-6 (sigma 0.4 m).
Items are kept 0.35 m from obstacles and 0.8 m from the start. The robot
starts near the arena centre, heading a multiple of 90 degrees, so the search
area is an axis-aligned rectangle in the odom frame.

## What is modelled (all constants in `sim.SimParams`; all are assumptions)

* **Drive**: skid steer, wheel speed lag 0.25 s, per-wheel gain error 2 %,
  forward slip 2 %, and **turning loss**: the true yaw rate is 0.85 (sd 0.04)
  of what the wheels imply. Odometry integrates the wheel speeds with no
  turning loss, so it over-reports every turn by about 18 %. That is the drift.
  Hitting an obstacle slides the robot along it; the wheels keep turning, so
  odometry keeps counting.
* **Sonars**: the 8 positions and headings from docs/TODO.md (positions are a
  guess, TODO: Bryan), fired one at a time in the `front_priority` order with
  settle gap 0.06 s + echo time, as in robot.yaml; 5-ray 12 degree cone, noise,
  3 % dropouts (read 4 m), 1 % cross-talk spikes, 60 % misses on surfaces more
  than 50 degrees oblique, and the dev 3-sample median filter.
* **Camera**: the dev `CameraModel` (CAD values). Visible floor is 0.69-2.73 m
  ahead, so **an item in the 0.35-0.56 m pick zone is never visible** (tested).
  Obstacles do not hide items.
* **Detector** (5 Hz, 0.2 s latency): detection probability 0.90 out to 1.5 m,
  falling to 0.35 at 2.8 m; 0.01 image-unit pixel noise; false positives
  (0.05 per second, each lasting 1.5 s at a fixed floor spot). The target is
  built with the dev `detection_logic.build_target`.
* **Arm**: pick 8 s, deposit 4 s, stow 3 s (guesses, TODO: Bryan). A pick
  succeeds if an item is 0.35-0.56 m ahead and within 0.10 m sideways; grasp
  success is 100 % (grasping belongs to `grasp_bench`). A pick with nothing in
  the zone counts as a false pick. The robot does not move while the arm works.

## Metrics (per episode, in the CSV)

`collected`, `items_per_min`, `frac_collected` (of all items in 10 min),
`first_item_s`, `coverage` (fraction of free 0.2 m cells ever inside the camera
footprint), `distance_m`, `turning_rad` (sum of true |yaw change|),
`collisions` (contacts with wheels moving, re-armed after 1 s free),
`near_misses` (body within 0.10 m of an obstacle without touching),
`min_clearance_m`, `final_pos_error_m` (odometry versus truth at the end),
`time_outside_s`, `picks_started`, `false_picks`, `arm_busy_frac`.

Pooled over episodes: success is "items collected / items present", with a
Wilson 95 % interval. Items in one episode are not independent (same world,
same path), so that interval is narrower than the truth; the items/min
interval is over episodes and is the safer one to compare.

## Adding a method

Subclass `interface.Method` (one file, `interface.py`): `reset(info, rng)`,
`step(obs) -> Action`, `arm_result(success, now, action)`. A method sees odometry,
the filtered sonar ranges with their stamps, the detector JSON, and arm status; never
ground truth. Register it in `run.make_method`. Give it the same tuning budget as
the other methods of its family, tune on TUNE seeds, run TEST once.

## The baseline

`baseline_dev.DevBaseline` runs the real dev `BehaviorMachine` and
`SafetyStage` from `research/dev_snapshot/` (a pinned copy of dev, commit in
`dev_snapshot/DEV_COMMIT`, refreshed by `refresh_dev_snapshot.sh`) with the
`behavior` values of the snapshotted `robot.yaml`. The research branch's own
`src/` is older than dev (it has no blind approach), which is why a snapshot is
used. If dev changes, refresh the snapshot, bump `VERSION` and rerun every row.

Real-robot needs of the baseline: 8 sonars, wheel encoders, the CAD camera and a
YOLO detector at about 5 Hz on the Pi 5, calibrated `blind_pick_x` and arm
reach. Biggest sim-to-real risk: the turning loss and the sonar blind spots
(narrow poles between the cones) are guesses.

## Local avoidance methods (R17)

`method_local.LocalMethod` keeps dev's state machine and replaces only the
obstacle handling in SEARCH and APPROACH (see the module docstring and
RESULTS.md R17). Names: `local:<filter|potfield|vfh|dwa|pursuit|mppi>` with
options `margin=` (gap in m), `mem=` (s of sonar memory), `stale=` (dev's
stale timeout) and one planner option, for example
`local:potfield,k_rep=0.016,mem=2`. `dev_baseline:stale=4` is dev with a
longer stale timeout. `--sonar-gap 0.15` slows the sonar cycle (sim default
0.06 s settle gap); with dev's 2.0 s stale timeout a gap above about 0.09 s
stops the robot completely (round of 18 slots). `python3 research/r17_pick.py
tune|mem|test|stress` runs the R17 sweep, `python3 research/r17_report.py`
prints the tables.

## Drawn map (R18)

`EpisodeInfo.prior_map` is a function `f(points (N, 2) in the odom frame) ->
bool (N,)`, True inside an obstacle or outside a walled arena (exact geometry,
no litter, aligned at the start pose, so only odometry drift misplaces it).
Only `glob:...,map=prior` uses it; every other method ignores it.


## R19 addition: pick pose log

`Episode.metrics()` has a new column `pick_errors`: `x:y;x:y;...`, the TRUE
position in base_link of the remaining item nearest to (0.48, 0) at the end
of every pick (the robot has stood still for the whole pick); `nan:nan` when
no item is within 1 m (a pick on a false detection). It is logging only: no
random numbers, no change to what methods see or to any other column, so no
version bump and no earlier row changes. Methods `appr:...` (R19) are in
`method_approach.py`.

## R20 addition: extra sensors and a pose estimator

`sensors.py` (gyro, 1 Hz GPS, floor tags, modelled VO) is created only for methods with `needs_sensors = True`, uses its own random stream, and fills
`Observation.extras` and `EpisodeInfo.tags`; every other method sees the same simulation as before (tested: `trk:odom` equals `dev_baseline`). The sim also
logs, for every method, the error of the pose it was given (`pose_err_*`, `yaw_err_mean_deg`, `return_err_<lag>s_m` columns; logging only). Methods `trk:...`
(R20) are in `method_tracking.py`; the estimator is `tracking.py`. All sensor error levels are assumptions.

## R22 addition: stacked methods

`method_stack.py`: `stack:pose=gyro|odom,search=square|belief|lawn,order=nearest|none,avoid=potfield|dev,appr=tight|dev` (all keys optional; defaults are the full stack). It layers the best setting of R14, R16, R17, R19 and R20 on dev's behavior (see RESULTS.md R22); `stack:pose=odom,search=lawn,order=none,avoid=dev,appr=dev` equals `dev_baseline` (tested). Rows by `research/r22_sweep.sh`.
