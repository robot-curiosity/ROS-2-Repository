# Results (sim only, none of this is measured on the robot)

| Item | Method | Benchmark version | Trials | Main metric (95% interval) | Pi 5 / hardware needs | Reproduce with |
|---|---|---|---|---|---|---|
| R1 | `dev_baseline` (dev `BehaviorMachine` + `SafetyStage`, dev commit db3b3bf, robot.yaml as is, blind approach on) | nav_bench v1 | 120 episodes (4 layouts x 3 litter sets x 10 TEST seeds), 1631 items | 740 of 1631 items collected in 10 min = 0.454 (Wilson 0.430-0.478, items within an episode are correlated so this is too narrow); 0.62 items/min (0.55-0.69, over episodes). SIM ONLY | 8 sonars, wheel encoders, CAD camera, YOLO about 5 Hz on the Pi 5, calibrated `blind_pick_x` | `PYTHONPATH=research python3 -m nav_bench.run --method dev_baseline --seeds test --out research/results/nav_bench_v1_dev_baseline_test.csv` |
| R2 | `dev_baseline` (dev `plan_pick_poses` waypoints + `arm_safety.run_moves`, dev commit db3b3bf, robot.yaml as is) | grasp_bench v1 | 560 episodes (7 objects x 4 position-error levels x 20 TEST seeds) | 0 of 560 grasps succeeded = 0.000 (Wilson 0.000-0.007). Dev's IK had a solution for 146 of the 560; none of those 146 lifted anything. SIM ONLY | calibrated joint and gripper mapping, arm mount position (dev's x 0.115 m is a placeholder), real jaw pad friction | `PYTHONPATH=research python3 -m grasp_bench.run --method dev_baseline --seeds test --out research/results/grasp_bench_v1_dev_baseline_test.csv` |
| R2 | `control_placed` (benchmark puts the object in the open gripper; NOT a method) | grasp_bench v1 | 140 episodes (7 objects x 20 TEST seeds, 0 cm error); 80 attempted, 60 not (no pinch window from above) | 0 of 140 = 0.000 (0.000-0.027); 4 of the 80 lifted an object 10 cm and then lost it. SIM ONLY | same | `PYTHONPATH=research python3 -m grasp_bench.run --method control_placed --seeds test --out research/results/grasp_bench_v1_control_placed_test.csv` |
| R3 | geometry study, not a method (current mount, pitch/height/orientation sweeps, second and wrist camera) | camera_gap v1 | analytic floor visibility; Monte Carlo of 20000 blind drives per cell, seed 12345 | with the current mount the item leaves view 0.76 m ahead of base_link and a blind drive of 0.36 m (1.8 s at 0.2 m/s) follows; with the nav_bench odometry error it ends within 2 cm of the target in 0.89 of drives (median 1.2 cm); with 5 percent scale error and 5 deg/m drift only 0.47. SIM ONLY | none beyond the CAD numbers; real mast height, pitch and the arm mount y need measuring | `PYTHONPATH=research python3 -m camera_gap.run --out research/results` |
| R4 | `scripted_top_down` (straight down, jaws along the arm, parameters tuned on TUNE seeds) | grasp_bench v1 | 560 episodes (7 objects x 4 position-error levels x 20 TEST seeds), 95 attempted | 2 of 560 = 0.004 (Wilson 0.001-0.013). SIM ONLY | arm mount position (placeholder), calibrated joint and gripper mapping, yaw from the detector (only `yaw_aligned*`) | `PYTHONPATH=research python3 -m grasp_bench.run --method scripted_top_down --seeds test --out research/results/grasp_bench_v1_scripted_top_down_test.csv` |
| R4 | `scripted_angled` (approach 60 degrees below horizontal) | grasp_bench v1 | 560 episodes (7 objects x 4 position-error levels x 20 TEST seeds), 121 attempted | 0 of 560 = 0.000 (Wilson 0.000-0.007). SIM ONLY | arm mount position (placeholder), calibrated joint and gripper mapping, yaw from the detector (only `yaw_aligned*`) | `PYTHONPATH=research python3 -m grasp_bench.run --method scripted_angled --seeds test --out research/results/grasp_bench_v1_scripted_angled_test.csv` |
| R4 | `scripted_side` (approach 45 degrees, wrist rolled 90 degrees) | grasp_bench v1 | 560 episodes (7 objects x 4 position-error levels x 20 TEST seeds), 75 attempted | 0 of 560 = 0.000 (Wilson 0.000-0.007). SIM ONLY | arm mount position (placeholder), calibrated joint and gripper mapping, yaw from the detector (only `yaw_aligned*`) | `PYTHONPATH=research python3 -m grasp_bench.run --method scripted_side --seeds test --out research/results/grasp_bench_v1_scripted_side_test.csv` |
| R4 | `scripted_yaw_aligned` (straight down, jaws closed across the long side; ORACLE yaw, not given by the detector) | grasp_bench v1 | 560 episodes (7 objects x 4 position-error levels x 20 TEST seeds), 125 attempted | 5 of 560 = 0.009 (Wilson 0.004-0.021). SIM ONLY | arm mount position (placeholder), calibrated joint and gripper mapping, yaw from the detector (only `yaw_aligned*`) | `PYTHONPATH=research python3 -m grasp_bench.run --method scripted_yaw_aligned --seeds test --out research/results/grasp_bench_v1_scripted_yaw_aligned_test.csv` |
| R4 | `scripted_yaw_aligned_s20` (same with a 20 degree Gaussian yaw error) | grasp_bench v1 | 560 episodes (7 objects x 4 position-error levels x 20 TEST seeds), 122 attempted | 3 of 560 = 0.005 (Wilson 0.002-0.016). SIM ONLY | arm mount position (placeholder), calibrated joint and gripper mapping, yaw from the detector (only `yaw_aligned*`) | `PYTHONPATH=research python3 -m grasp_bench.run --method scripted_yaw_aligned_s20 --seeds test --out research/results/grasp_bench_v1_scripted_yaw_aligned_s20_test.csv` |
| R4 | `scripted_sweep` (open jaws dragged 5 cm toward the base, then close) | grasp_bench v1 | 560 episodes (7 objects x 4 position-error levels x 20 TEST seeds), 75 attempted | 0 of 560 = 0.000 (Wilson 0.000-0.007). SIM ONLY | arm mount position (placeholder), calibrated joint and gripper mapping, yaw from the detector (only `yaw_aligned*`) | `PYTHONPATH=research python3 -m grasp_bench.run --method scripted_sweep --seeds test --out research/results/grasp_bench_v1_scripted_sweep_test.csv` |
| R4 | `scripted_ground_push` (fixed finger dragged along the floor 3 cm, then close) | grasp_bench v1 | 560 episodes (7 objects x 4 position-error levels x 20 TEST seeds), 75 attempted | 0 of 560 = 0.000 (Wilson 0.000-0.007). SIM ONLY | arm mount position (placeholder), calibrated joint and gripper mapping, yaw from the detector (only `yaw_aligned*`) | `PYTHONPATH=research python3 -m grasp_bench.run --method scripted_ground_push --seeds test --out research/results/grasp_bench_v1_scripted_ground_push_test.csv` |

## R2: grasp_bench baseline (SIM ONLY, TEST seeds, run once)

Result in two sentences: with dev's current waypoints, mount and gripper
values, 0 of 560 simulated grasps lifted an object, mostly because dev's IK
refuses 74 percent of the episodes (out of reach or outside the zone) and, where it does not, the
gripper lands on the object instead of around it. A hand-placed object in the
open gripper also scored 0 of 140, but a floating object is held by the jaws
in many placements, so the failure is the geometry of grasping from above at
floor height, not the physics model. Details, all from the CSVs named above:

1. **Reach.** 388 of 560 episodes had "target not reachable by the arm" from
   dev's `plan_pick_poses` (approach angles -90, -75, -60 degrees, gripper
   frame at 0.03 m, mount x 0.115 m); 26 more were refused because the
   estimated position, shifted by the 0-3 cm error, left the 0.35-0.56 m zone.
   The farthest attempted object was at x 0.444 m. The zone in STATE.md goes to
   0.56 m, so most of it is out of reach with this mount. The mount x is dev's
   placeholder (TODO: Bryan), so this is a number to recheck once it is
   measured, not a fact about the robot.
2. **Where the gripper lands.** Dev aims the gripper frame (the fixed fingertip)
   at the object centre. Of the 146 attempted episodes, the object ended
   more than 2 cm from where it started in 97, and 28 ended with
   "arm did not reach ... within 10 s; stowed" (the arm was blocked, most
   likely by the object or the floor). `dev_says_held` (the gripper stayed
   open 5 units) was 0 in all 146, in agreement with the 0 successes.
3. **Opening.** `grasp_bench_v1_opening.csv`: pinch window = how far along the
   closing axis (m, from the gripper frame) the object centre may sit so that it
   fits between the open jaws and the closing jaws squeeze it, with the
   vertical gripper at 0.03 m. At dev's open value 50 (45 degrees): can_lying
   0.034-0.044, can_crushed 0.030-0.038, bottle_lying 0.034-0.042, paper_ball
   0.036-0.044 (windows 10-12 mm wide). No window at all for can_upright and
   flat_wrapper at either 50 or 100, and for paper_cup at 50 (at 100: 0.044-0.056).
   So these cannot be taken straight from above with the current jaws,
   whatever the position error is. By hand, with the true STL meshes instead
   of the hulls, 28 to 51 of 576 sample points of an upright can lay inside
   the moving jaw at offsets 3.4-7 cm for a 45 degree jaw, and 26 to 27 at
   3.4-4.0 cm for a 100 degree jaw (6 at 5 cm, 2 at 6 and 7 cm). So the
   upright can result holds up for the real mesh except for a near miss at
   full opening and 6-7 cm.
4. **Holding works in the physics.** `grasp_bench_v1_hold_check.csv`: with the
   object floating between the open jaws 0-5 cm above the fingertip and the jaws
   commanded closed, 24 placements per object: can_upright 20 held, can_lying
   13, can_crushed 9, bottle_lying 15, paper_cup 16, paper_ball 4,
   flat_wrapper 12 (nominal friction 0.8, no lag, full torque). The
   moving jaw is a lever that closes like scissors. For a can lying on the
   floor the jaw rode over the top and pushed it out in the traces I looked at,
   and dev's IK cannot place the gripper frame lower than about 0.016 m at x 0.40 m
   (0.012 m has no solution; joint limit), which would be needed to get the object centre a few cm above
   the fingertip. No success in two hand sweeps with the placed object
   (128 and 72 combinations of grasp height 0.012-0.06 m, position shift and
   open value, 5 TUNE seeds each; many of the second sweep had no solution).
5. **Dev's pick sequence loosens the grip.** In the first control run, every
   move in `arm_safety._move` starts its command from the measured gripper
   value, so while a jaw is stalled on an object the command jumps back to the
   stall position and the squeeze drops until the speed profile closes it again;
   the held can slipped out (seen with the first version of the control). This is dev code running unchanged in the sim; I
   did not check it on the real servo. The control now keeps the command
   closed (`_KeepSqueezing`) to separate this effect from the geometry.

Assumptions that most affect these numbers: the arm mount x/y (dev's
placeholder), the gripper 0-100 to joint-angle mapping, the 12-piece jaw
decomposition, rigid objects, friction values, servo gains from the official
model. Position error, mass, friction, torque and lag are randomized but with
0 successes their effect cannot be read yet. Limits: no chassis, hoop or mast
in the scene; a score of 0 for both rows means R4 first has to find any grasp
that scores above 0 (see the note in QUEUE.md).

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

## R3: camera and drive gap study (SIM ONLY, geometry from CAD, nothing measured)

Result in two sentences: with the current mounting (0.642 m, 35 degrees down,
landscape) the pick zone (0.35-0.56 m ahead) is completely out of view and the
item is lost at 0.76 m, so the last 0.36 m (1.8 s) is driven blind; with the
odometry error `nav_bench` produces that costs about 1.2 cm median error and
89 percent of drives land within 2 cm, which falls to 47 percent if the robot
has 5 percent distance error and 5 deg/m heading drift. Steeper pitch shortens
the blind stretch but pulls the far edge of the view in, and no single-camera
fix on this mast shows the whole zone without giving up the search range.

All numbers: `research/results/camera_gap_v1_*.csv`. Visible means inside the
image by 0.10 at the bottom (dev's `blind_trigger_floor_y` 0.90) and 0.05 on the
other sides (assumed, the detector box must fit); `no_margins` columns show the
bare field of view. The camera sits 0.1575 m right of the centre line, so the
centre line `y = 0` is off the optical axis.

1. **Current mount.** Visible floor on the centre line 0.76 to 2.43 m ahead
   (0.69-2.73 m with no margins on the optical axis). Whole-zone visible
   fraction 0.00. Item last seen 0.76 m ahead, 0.36 m before dev's
   `blind_pick_x` 0.40. Items 0.10 m to either side are lost at the same
   distance.
2. **Error of the blind stretch** (`camera_gap_v1_fixes.csv`, item at y 0,
   median / 90th percentile in cm, share within 2 cm; detection pixel noise
   0.005 of the image and 1 degree bearing error at hand-off are assumptions):
   perfect odometry 0.69 / 1.39 / 0.985; good (1 % scale spread, 1 deg/m) 0.78 / 1.48 / 0.981;
   `nav_bench` (2.5 % bias, 1.4 % spread, 2.7 deg/m, measured by driving that
   sim straight 0.94 m with 60 seeds) 1.24 / 2.03 / 0.891; poor (5 %, 3 %,
   5 deg/m) 2.09 / 3.43 / 0.466; bad (10 %, 5 %, 8 deg/m) 3.82 / 6.08 / 0.137. The 2.5 %
   bias can be calibrated away; the heading drift cannot be unless a gyro is used.
3. **Pitch needed to see the whole zone** (`camera_gap_v1_pitch_windows.csv`,
   zone |y| <= 0.10). Landscape at 0.642 m: 64.5 to 82.5 degrees; the far edge
   at 64.5 degrees is only 0.87 m, so nothing beyond 0.9 m is seen: this
   is not usable for search. Landscape at 0.45 m needs 61 degrees (far edge 0.74 m),
   at 0.85 m needs 67 degrees (far edge 1.0 m). Portrait at 0.642 m shows the
   whole zone only for |y| <= 0.05 at 63 degrees or more (far edge 1.25 m); for
   |y| <= 0.10 no pitch works because the 41 degree width cannot reach 0.10 m left
   of the centre line from 0.1575 m right of it. Portrait at 0.75 m needs 55
   degrees (far edge 1.9 m) for |y| <= 0.05.
4. **Partial fixes** (item y 0, `nav_bench` odometry): landscape 45 degrees
   blind 0.195 m (1.0 s), 0.75 cm median, 0.999 within 2 cm; landscape 55
   degrees blind 0.065 m (0.3 s), 0.44 cm; portrait 35 degrees blind 0.185 m
   but 0.335 m for an item 0.10 m left; portrait 50 degrees no blind drive on
   the centre line, 0.275 m on the left. Far edge: landscape 45 degrees 1.54 m,
   55 degrees 1.12 m; portrait 50 degrees 2.04 m (see footprint CSV).
5. **Second camera** (illustrative: 0.30 m high, x 0.30, y 0, 64 degrees down;
   not in the CAD, arm and hoop occlusion not checked): shows the whole zone
   with no blind drive and 0.19 cm median detection error, because it is close
   and steep. Wrist camera (`camera_gap_v1_wrist.csv`, illustrative: over the
   zone at 0.15 or 0.25 m): a straight-down view at 0.25 m covers 0.29 m wide
   ground and 0.73 of the zone; it depends on the arm pose, which this study
   does not compute.

Ranking by what the numbers support (blind drive is the cheapest because it is
already implemented):

1. Keep the blind final drive, and make it better with a gyro or with
   odometry calibration (not run here: this study did not separate the scale
   and the drift contributions, only the levels in the table).
2. Raise the pitch from 35 to about 45 degrees on the existing camera: blind
   stretch 0.36 to 0.20 m, far edge 2.4 to 1.5 m. It is a mount change only.
   Whether 1.5 m is enough for search is a `nav_bench` question (R14/R15), not
   answered here.
3. Portrait at about 50 degrees: no blind drive for items on the centre line,
   far edge 2.0 m, but items 0.10 m left of the centre line still need a 0.28 m
   blind drive and the detector's wide-view use is lost sideways (0.66 m wide at 1 m
   instead of 1.15 m).
4. Second camera or wrist camera: removes the blind stretch, costs hardware,
   wiring, a second inference or a switch, and needs real mounting numbers.
5. Single-camera pitch of 64 degrees or more: sees the zone but loses
   search range. Not recommended.

What the real robot must confirm (shortest test): put a can on the floor at 0.60,
0.70, 0.80 and 0.90 m ahead of base_link on the centre line and look at the live
image: the nearest distance where the whole can is inside the image (with a 10
percent bottom margin) is the real `x_item_lost`; then run one blind drive of
that distance and measure how far the can ends from the arm's pick point. These
are the three numbers this study cannot know: real mast height and pitch, the
real centre of the arm (mount y is 0 only by dev's placeholder) and the real
heading drift of the wheels.

Not done here: occlusion by the arm, hoop and mast, lens distortion, rolling
shutter blur while driving, motion blur at 0.2 m/s, detector range limits (a can
may stop being detected well before the far edge), and a camera yaw.


## R4: scripted grasp families (SIM ONLY, TEST seeds, run once)

Result in two sentences: no scripted family got above 1 percent of 560 simulated
grasps (best: gripper yaw aligned to the object, 5 of 560 = 0.009, Wilson
0.004-0.021, with an oracle yaw the detector does not give today), and every
success was a lying can or bottle at a position the arm could reach; top-down,
angled, side, sweep and ground-push without the yaw scored 2, 0, 0, 0 and 0.
The two biggest reasons are reach (only 75-125 of 560 episodes had an IK
solution, because the arm at the placeholder mount cannot reach the floor beyond
about x 0.42 m) and the squeeze: where an object was lifted it often sagged out
of the jaws during the 2 s hold. Because the numbers are this small, "no clear
difference" applies between all families except that the two yaw-aligned rows
and `top_down` are the only ones above 0.

Method, all in `research/grasp_bench/`: `scripted.py` (one parametrized policy
plus a preset and grid per family), `ik.py` (numerical IK on the benchmark model
with robot.yaml joint limits), `tune_scripted.py` (same budget per family: its
whole grid, 8 to 18 points, each on 3 TUNE seeds x 7 objects x error 0 and 2 cm = 42
episodes, rank by successes then lifts then attempts; every point in
`grasp_bench_v1_scripted_tuning.csv`, chosen values in `scripted_tuned.json`).
Policies see the estimated position only; `yaw_aligned` also gets the true yaw
(plus a Gaussian error for the `_s20` row). Waypoints: hover pose, standoff 0.10 m
back along the approach axis, grasp, close (command 0, then a 0.5 s hold), lift
0.15 m straight up (IK), judge after the standard 2 s hold. The run ends at the lift
pose, not at stow (dev's baseline ends at stow, so times are not comparable).
Joint-space moves at dev's 30 deg/s; no hoop, mast or chassis in the scene.

1. **Reach limits everything** (`grasp_bench_v1_reach.csv`, max reachable
   gripper-frame x at y = 0, mount x 0.115 m): at frame height 0.03 m, 0.40 m
   straight down, 0.44 m at 60 degrees pitch, nothing at 30 degrees or less;
   at 0.10 m, 0.44 to 0.52 m for pitches 90 to 30. A random sample of
   joint space (100000 poses, not saved) found no pose with the gripper axis
   within 10 degrees of horizontal and the frame below 8 cm at x > 0.3 m,
   so side approaches at floor height do not exist for this arm and mount.
   The side family (45 degree pitch, hand rolled) could only reach 75 of 560.
   The pick zone runs to 0.56 m; mount x is dev's placeholder (TODO: Bryan), so
   the reach rows are the first thing to recompute when it is measured.
2. **What scored.** Successes: `yaw_aligned` 5 (can_lying 4, bottle_lying 1; error
   0 cm: 3, 2 cm: 2), `yaw_aligned_s20` 3 (can_lying), `top_down` 2 (can_lying 1,
   bottle_lying 1). Never an upright can, cup, ball, crushed can or wrapper: they have
   no pinch window from above (R2 finding 3), and the angled and side families
   did not find one either in this grid. A 20 degree yaw error kept 3 of the 5.
3. **Lifted then lost.** `yaw_aligned` lifted the object 10 cm at some point in 12
   episodes but held it in 5. In the one traced case (can_lying, seed 1002, a
   0.12 kg part-full can, friction 0.63) the can rose to 0.152 m and slid down to
   0.063 m during the hold: the gripper stalled at value 38 with the
   50 percent torque limit. So for heavier litter the squeeze, not the geometry,
   is the limit; R6 (load feedback) and the real jaw pad friction matter here.
4. **Tuning was thin.** Hand-picked grids of 8-18 points on 42 episodes with at
   most 1 success each; the chosen parameters differ little from the
   next-best ones, and R5 (CMA-ES, Bayesian optimization) is the item that
   searches properly. A dense side search on `yaw_aligned` (z 0.012-0.04, off
   0.03-0.06, open 50/100, 8 TUNE seeds, error 0, only objects x < 0.42, 480
   episodes, not saved) gave 10 successes, all can_lying and bottle_lying.
5. **Position error:** successes are at 0 and 2 cm, none at 1 and 3 cm, but with
   5 or fewer successes this is noise, not an effect.
6. **Floor contact:** 3 of 95 attempted `top_down` episodes touched the floor
   (frame z 0.012 m), 0 for `yaw_aligned`.

What each needs on the real robot: all scripted rows need the arm mount x/y, the
gripper 0-100 to angle calibration and a pad friction check; `yaw_aligned` also
needs the long-axis direction of the item from the detector (a rotated box or a
mask), which the current JSON message does not carry. Biggest sim-to-real risk:
rigid objects with friction 0.3-1.2 and jaw hulls larger than the real jaw.
For R5-R7 the useful lead: only lying cylinders and boxes (and probably paper ball
with a real, deformable model) are worth tuning; upright cans and flat wrappers
need a different tool or a different jaw geometry before any policy can score.
