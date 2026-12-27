# grasp_bench (version 1, SIM ONLY)

MuJoCo benchmark for grabbing litter off the floor with the SO-101 on
Curiosity. Nothing here is measured on the robot.

    pip install -r research/requirements.txt
    bash research/fetch_models.sh                      # official SO-101 model, pinned commit
    PYTHONPATH=research python3 -m grasp_bench.run --method dev_baseline --seeds tune --out /tmp/x.csv
    PYTHONPATH=research python3 -m grasp_bench.hold_check --out /tmp/hold.csv
    PYTHONPATH=research python3 -m grasp_bench.gripper_check --out /tmp/open.csv
    PYTHONPATH=research python3 -m pytest research/tests/test_grasp_bench.py -q

`--seeds tune` while developing, `--seeds test` once for a reported row. TUNE
seeds 1000-1019, TEST seeds 2000-2019 (`objects.TUNE_SEEDS`, `TEST_SEEDS`).
One full run = 7 objects x 4 position-error levels (0, 1, 2, 3 cm) x 20 seeds
= 560 episodes, about 2 minutes on 2 cores (x3 with three friction levels).

## Protocol

* **v2 (Dec 24).** Geometry from `docs/ROBOT_GEOMETRY.md`: the SO-101 base
  sits at x 0.267, y 0, z 0.2005 m (CAD, not measured), on a 0.124 x 0.115 m
  shelf (assumed centred under the base). Contacts: `solref` 0.004 1,
  `solimp` 0.95 0.99 0.001 0.5 2 on every geom, 2 ms step
  (`research/notes/2026-12-23-contact-stiffness.md`; `--contact-scale 2` gives
  twice the stiffness). Scripted moves start from the last commanded pose, so a
  stalled gripper keeps its squeeze. `--friction 0.3,0.6,1.0` makes jaw-object
  friction its own variable for every case. v1 rows had the mount at 0.115 m,
  height 0.2155 m, soft contacts and the gripper flaw: do not cite them.
* World frame = `base_link` on the floor (x, y from base_link, z from the
  floor). Chassis, bag hoop and mast are NOT in the scene (R8 adds clearance
  checks).
* The object is drawn in the pick zone (x 0.35-0.56 m, |y| <= 0.20 m). The
  policy only sees an estimate = true position + an error of exactly 0, 1, 2
  or 3 cm in a random direction. It never sees the true pose or yaw.
* Randomized per episode (all from the seed, see `objects.sample_episode`):
  position, yaw, size +-10 %, mass (x0.8-1.5, 20 % of cans part full x3-10),
  object friction 0.3-1.2, floor friction 0.4-1.0, servo lag 0-0.12 s
  (first-order filter on every joint command), torque limit 0.7-1.0 of
  3.35 N m on all joints; the gripper is further limited to 50 % (README of
  this folder). MuJoCo uses the larger friction of the two geoms in a
  contact; arm geoms have friction 0, so jaw-object friction = object value.
* **Success** = after the policy finishes and the last command is held for
  2 s, the object is at least 10 cm above where it started and within 10 cm
  of the gripper frame. Also reported: `lifted` (rose 10 cm at any time),
  `floor_contact` / `floor_force_max_n` (any arm or jaw geom touching the
  floor), `time_s` (simulated time from start to end of the policy), `moved_m`.
* Gripper value 0-100 is mapped linearly onto the jaw joint range -10..100
  degrees (assumption, TODO: Bryan: real calibration). Arm joints use degrees
  with sign +1 and offset 0; dev's IK points were checked against MuJoCo's
  forward kinematics (the gripper frame lands on the target within 5 mm).
* A policy is any object with `name` and `run(sim)`. It moves the arm through
  `sim.read()`, `sim.write(pose)`, `sim.sleep(s)`, `sim.clock()`: the same
  interface dev's `arm_safety.run_moves` takes, so dev's motion code runs
  unchanged on simulated time.

## Objects (all rigid primitives, typical sizes, not measured litter)

| Name | Primitive | Notes |
|---|---|---|
| can_upright | cylinder 66 x 121 mm, 13.5 g | standing |
| can_lying | same cylinder on its side, random yaw | |
| can_crushed | box 90 x 54 x 35 mm, 12 g | a stomped can approximated by a box |
| bottle_lying | cylinder 64 x 205 mm, 30 g | 0.5 L PET, no neck taper, no deformation |
| paper_cup | cylinder 80 x 94 mm, 12 g | real cup is a frustum |
| paper_ball | sphere 70 mm, 8 g | rigid; real paper deforms |
| flat_wrapper | plate 120 x 80 x 4 mm, 3 g | real wrappers bend; rigid plate is the pessimistic case |

## Gripper jaws

MuJoCo collides a mesh as one convex hull, which fills the space between the
SO-101 jaws, so the stock model cannot hold anything. `jaw_hulls.json` holds
12 convex pieces per jaw made by CoACD (`tools/make_jaw_hulls.py`, needs
`trimesh coacd fast-simplification`, not in requirements). The moving jaw
decomposition has a concavity of 0.116 (above the 0.04 target because of the
12-piece limit), so the hulls are somewhat larger than the real jaw in places.
One real-mesh check was done by hand for an upright can (see RESULTS.md).

## Baseline and controls

* `dev_baseline`: `plan_pick_poses` waypoints for the estimated position, the
  `pick` sequence (jaws open going down, item between the jaws, contact closes,
  then `carry`; M8) and `arm_safety.run_moves` with `touch_pose` (hover routing,
  speed profile, timeouts, `arm` values of `robot.yaml`), all from `dev_snapshot`
  (dev commit in `dev_snapshot/DEV_COMMIT`). `dev_wrist_{oracle,s10,s20,box}`
  (`dev_wrist.py`) are the same with the wrist turned across the item's long
  axis; `_radial` keeps dev's radial jaw offset. Rows made before M8 used the
  Dec 24 grab and are not the current dev. If dev's IK has no solution the episode is
  `attempted = 0` and counts as a failure.
* `control_placed` is NOT a method. The benchmark puts the object between the
  open jaws at the middle of its pinch window and runs dev's close/lift/stow
  moves with the gripper command held closed. It only tests whether a
  floor-level grasp from above can pass.
* `hold_check`: object floating between the open jaws 0-5 cm above the
  fingertip, jaws closed, gravity on. Tests the physics of holding alone.
* `gripper_check`: the pinch window per object (how far along the closing
  axis the object centre may be so that it fits between the open jaws and
  the closing jaws squeeze it), for the dev open value (50 = 45 deg) and the
  full opening (100). Window 0 = the gripper cannot take that object from above.

## Interface for the next items (R4-R13)

Add a class with `name` and `run(sim)` returning a dict with at least
`attempted` (0/1) and `reason`, register it in `run.make_method`, and run
`--seeds tune` while tuning. Never change the scoring to help a method; if the
benchmark is wrong, fix it, bump `VERSION` and rerun every row.

## Scripted families (R4)

    PYTHONPATH=research python3 -m grasp_bench.tune_scripted --out /tmp/tuning.csv   # TUNE seeds, rewrites scripted_tuned.json
    PYTHONPATH=research python3 -m grasp_bench.run --method scripted_yaw_aligned --seeds test --out /tmp/y.csv
    PYTHONPATH=research python3 -m grasp_bench.reach_map --out /tmp/reach.csv

Methods: `scripted_{top_down,angled,side,yaw_aligned,yaw_aligned_s20,sweep,ground_push}`.
Needs `scipy` (IK). Details and results: RESULTS.md, section R4.

## Drop into the bag (M7, run 1)

    bash research/m7_sweep.sh tune     # one-factor-at-a-time sweep, TUNE seeds, jaw friction 1.0
    bash research/m7_sweep.sh test     # TEST seeds, default settings, run once, 3 bag variants
    PYTHONPATH=research python3 -m grasp_bench.drop_table research/results/grasp_bench_v2_m7_test_*.csv

`drop.py` (scene and carry), `drop_run.py` (batch), `drop_table.py` (tables). The grasp is the
tuned `scripted_yaw_aligned`, unchanged; after the lift the arm carries the item to a release pose
over a bag mouth, opens the gripper at a set speed and the item gets 2 s to settle. Every request
counts, also those that never reach the bag. Cumulative stages: route found (IK for the grasp and
the release pose), held after the lift, still held at the release pose, in the bag, and no hard
contact (arm-arm, arm-shelf or arm-mast above 5 N; bag, floor and item contacts do not count).

* **The bag layout is ILLUSTRATIVE** (`drop.DropLayout`: mouth centre x 0.55 m, 0.30 m wide, rim
  0.22 m above the floor, 0.18 m deep). No bag position, rim height or hoop is in the CAD notes on
  any branch. TODO: Bryan to measure them. The mouth lies in the pick zone, so the bag is a MuJoCo
  mocap body parked 5 m below the floor and moved into place when the carry ends; arm contacts with
  the bag DURING the carry are therefore not seen. (First attempt: static geoms moved after
  compile never collided, because MuJoCo fixes their bounds at compile time; a regression test
  covers it. A 1 cm plate also let the item tunnel through, so the bottom is a solid slab.)
* Variants (assumptions, not measured): `hard` rigid slab and walls with the v2 contacts, friction
  0.5; `soft` the same geometry with a thin soft liner (contact time constant 0.03 s against 0.004 s,
  friction 0.8); `none` nothing under the arm, the item falls to the floor and "in the bag" only
  means it landed inside the mouth footprint.
* The mast (CAD x 0.248, y -0.1575, 0.627 m high, 20 mm post and 40 mm camera cube) is in the scene
  for these runs only. No rail, hoop or frame bars (no real positions).
* MuJoCo resets its state after a NaN; `DropSim.unstable` catches that and the request is a miss
  with miss reason `unstable`.
* `sim.GraspSim` got an optional `extra` argument (default None); v2 episodes are unchanged.

## Servo feedback and retries (R6)

    PYTHONPATH=research python3 -m grasp_bench.r6 run --modes none,retry_same,retry_search,retry_search5 \
        --cases research/cases/common_150_reachable.json --err-mm 5 --out /tmp/r6.csv --checks /tmp/r6_checks.csv
    PYTHONPATH=research python3 -m grasp_bench.r6 run --modes detect --cases tune --out /tmp/t.csv   # TUNE seeds

`feedback.py`: the best scripted grasp (`yaw_aligned`, oracle yaw) with decisions from the gripper value and
`GraspSim.gripper_load()` only; `r6.py` runs modes on a case file or on `tune`. Details and numbers: RESULTS.md, R6.

## Shared-format records (M1)

`run --jsonl FILE` also writes one `curiosity.grasp_trial/1` line per episode
(`docs/GRASP_LOG_FORMAT.md`; `.gz` is compressed), through `grasp_log.dumps`, so
an invalid record stops the run. Code: `export.py`.

    PYTHONPATH=research python3 -m grasp_bench.run --method scripted_top_down --seeds test \
        --friction 0.3,0.6,1.0 --out /tmp/x.csv --jsonl research/results/grasp_log/x.jsonl.gz
    PYTHONPATH=research python3 -m grasp_bench.export check research/results/grasp_log/*.jsonl.gz
    PYTHONPATH=research python3 -m grasp_bench.export compare /tmp/x.csv research/results/grasp_log/x.jsonl.gz

How the bench maps onto the format (the agent's choices):

* **Frame.** Arm base frame = world minus the mount (0.267, 0, 0.2005), no
  rotation, so the floor is at z = -0.2005 m and `setup.arm_base_height_m` is
  0.2005 (CAD, not measured). The pan axis offset of the real arm (0.0388 m) is
  already inside the model, so nothing is added.
* **Estimate.** The bench draws a FIXED error magnitude (0, 1, 2, 3 cm) in a
  random direction, so `error_model` is `per_trial` (`none` at 0 cm) and
  `error_sigma_m` holds that magnitude. `frames_averaged` is null. The
  estimate's z is the true z (the error is horizontal). `estimate.yaw_rad` is
  filled only for `yaw_aligned*` (the oracle yaw plus its error), null otherwise.
* **Command.** `grasp_xyz_m`, `pitch_deg` (negative = below horizontal, -90 =
  straight down) and `roll_deg` come from the policy's grasp waypoint through
  forward kinematics (`dev_baseline`: dev's `grasp` pose); null for
  `control_placed`, which places the object by hand.
* **Objects.** can_upright -> can/upright, can_lying -> can/lying,
  can_crushed -> can_crushed/flat, bottle_lying -> bottle/lying, paper_cup ->
  cup/upright, paper_ball -> paper_ball/unknown, flat_wrapper -> wrapper/flat.
  `true_yaw_rad` is the long side (null for round shapes).
* **Result.** Not attempted (no IK, outside zone) is kept with
  `attempted: false`, `failure` `unreachable` or `outside_zone`. Failure words
  are chosen by rule (`export.classify_failure`): lifted 10 cm then lost =
  `slipped`; floor contact over 5 N = `collision`; object moved over 5 cm and
  never lifted = `pushed_away`; else `missed`. `hold_s` is 2.0 for a success and
  null otherwise (the bench only checks once, after the 2 s hold). Load and
  temperature are null (not simulated). `notes` carries jaw and floor friction,
  servo lag, torque scale and mass scale of the episode.
* **One attempt per trial** (`attempt` 1): the bench has no retries yet.
  `trial_id` is `<object>-e<err cm>-s<seed>-mu<jaw friction>`.

## Common test set, error forms and retries (M3)

    PYTHONPATH=research python3 -m grasp_bench.cases make research/cases      # needs MuJoCo (reach test)
    PYTHONPATH=research python3 -m grasp_bench.cases check research/cases/*.json
    PYTHONPATH=research python3 -m grasp_bench.run_cases --method scripted_yaw_aligned \
        --cases research/cases/common_200_full.json --err-mm 5 --err-form per_frame --out /tmp/x.csv --jsonl /tmp/x.jsonl.gz
    bash research/m3_sweep.sh && PYTHONPATH=research python3 -m grasp_bench.m3_table research/results

`cases.py` writes and loads the two case files (schema `curiosity.grasp_cases/1`, read the module docstring: it is the
description another simulator needs). `run_cases.py` runs a method on a case file with up to 3 attempts per trial
(rules in its docstring) and writes one CSV row and one shared-format record per attempt (`attempt` 1-3, `trial_id`
`<object>-<case id>`). The error size and form are settings: `per_trial` (one offset) or `per_frame` (mean of 5 offsets). In
the records `error_model` is `per_trial` / `per_frame` / `none`, `error_sigma_m` the magnitude of one offset,
`frames_averaged` 5 for `per_frame`. v2 episodes keep their one-offset form and are unchanged (checked on 168 episodes of
`scripted_yaw_aligned`). `GraspSim.begin_attempt` and `object_state` support the retries.

Run 3 of M7 added `--pitch` (forced release pitch in degrees) and `--bag-early 1` (bag in place
during the carry) to `drop_run`; see `research/m7_run3_sweep.sh` and RESULTS.md (M7 run 3).
