# Research summary (SIM ONLY: nothing here was measured on the robot)

Every number comes from `research/RESULTS.md`, where the command that reproduces it is listed. Intervals are Wilson 95 percent (grasp) or over episodes (nav). Overlapping intervals mean "no clear difference". `dev` is frozen for field trials (Dec 30 to Jan 12); nothing below changes `dev` until Bryan approves it.

## 1. Navigation (nav_bench v2, 120 TEST episodes per row, dev baseline 0.61 items/min, 0.53-0.68)

| Area | Use now | Try after the January submission | Drop | Evidence | Shortest real test |
|---|---|---|---|---|---|
| Position (R20) | Feed the behavior a gyro-based yaw (IMU, short standstill at start for bias) | Floor tags (lower pose error but no extra items/min, reason unknown) | GPS (adds nothing on a 1.5 m receiver) | 0.61 to 0.80 items/min, paired +0.20 (0.14-0.26); position error 2.29 m to 0.54 m | Drive a 5 m square twice, compare final pose from wheels and from wheels+gyro |
| Item memory (R16) | Remember reported items and go for the nearest | 2-opt tour (same as nearest within intervals) | "Finish row, then collect" (-0.05, no clear difference but not better) | `nearest` +0.14 paired; `tour` +0.15 | Place 3 cans in the yard, check the robot returns to a seen can after a detour |
| Local avoidance (R17) | Potential field or VFH instead of stop/slow/spin rules | DWA | Pure pursuit, MPPI (no clear gain) | `potfield` +0.24 (0.17-0.31), `vfh` +0.23; collisions 17.8 to 1.5 per episode in the stack | Slow drive at a wall and a chair with the planner on, count contacts in 10 runs |
| Search pattern (R14, R15) | Keep lawnmower (inside the full stack the patterns add no clear gain) | Expanding square or belief map if the gyro is not available | Spiral, perimeter-rows | alone on dev: square 0.82, frontier 0.80, belief 0.90; in the stack +0.05 (-0.01 to +0.11) | Time 10 minutes of search over the yard with each pattern, same item layout |
| Global planning (R18) | None needed | A* on a drawn map (only if a map exists) | D* Lite, hybrid A*, RRT*, Theta* (all 0.86-0.88) | A* 0.88 against `potfield` alone 0.85: no clear difference | none |
| Final approach (R19) | Keep dev's steering; tight stop tolerance (`blind_tolerance` 0.01, `blind_lateral_tolerance` 0.015) only if picks land off-target | PID on image error (no difference) | Turn-then-drive, polar, pursuit (items/min clearly lower) | picks within 2 cm 0.06 to 0.26; items/min unchanged | Measure pick offset on 10 approaches with both tolerance settings |
| Full stack (R22) | See the first three rows | Retune the layers together | | 0.61 to 1.07 items/min, paired +0.46 (0.38-0.55); gyro +0.30, memory +0.11, the rest not clear once those two are in | Gyro + memory on the real robot, 10 minutes, compare with dev |

Navigation is not the limit: with the R4 grasp success curve applied to where items end up, even the full stack gives only about 0.14 grasped items/min (upper bound, R22).

## 2. Grasping (grasp_bench v2, 1680 TEST episodes per row unless noted)

| Area | Use now | Try after the January submission | Drop | Evidence | Shortest real test |
|---|---|---|---|---|---|
| Grab (M8) | Dev's current grab (jaws open going down, item between jaws): 146 of 1680 = 0.087 (0.074-0.101); the old grab scored 0 | Wrist turned to the item's long axis: 0.148 with the TRUE yaw, 0.124 with 20 degree error | Wrist turn from the bounding box alone (0.115, overlaps baseline) | M8 | 20 grasps each of a lying can and a lying bottle, count lifts held 2 s |
| Scripted families (R4) | `yaw_aligned` is the best (361 of 1680 = 0.215) but needs a yaw the detector does not give | A yaw estimate from the mask | angled, side, sweep, ground push (0 to 1 of 1680) | R4 v2, M3 (common 150 cases: 60 first try with oracle yaw, 0.33-0.48) | Same as above |
| Tuning (R5) | Nothing: CMA-ES 0.237, Bayesian 0.244, random 0.207 against grid 0.215 | Per-object tuning only for can_upright (0 to 31) and can_crushed (65 to 120) | Shared-setting tuning | R5, all intervals overlap | none |
| Family choice (R7) | Always `yaw_aligned` | none | Lookup table, regression, bandit (a perfect-in-hindsight chooser reaches only 0.239) | R7 | none |
| Feedback retries (R6) | Gripper load tells a miss from a hold, use it for logging | Retries only if time per item is cheap (a retry round costs about 7 s of 12 s) | Retries for upright cans and flat wrappers (0 of 21 in every policy) | 60 to 64-67 of 150, no clear difference | Log gripper position and load on 20 grasps |
| Trajectories (R8) | Min-jerk if arm stress matters (0.73 times peak torque, 1.875 times duration) | RRT-Connect where the joint path is blocked (5 of 7 such tasks) | Cartesian line (IK found a line for 31 of 57) | R8, no success rate measured | Time and servo load for one lift with each profile |
| Christopher's planner (M4) | Nothing to switch: same as ours in our sim (54 against 60 of 150) | Find why friction hurts in our sim but not in his (139 of 150 in his) | none | M4 | Measure real jaw friction (docs/SIM_MATCHING.md) |
| Drop into the bag (M6, M7) | Release at the bag mouth centre; bag type made no difference in sim | Measure bag position and arm pan range | none | 323 of 1680 in the bag with release; 77 of 400 held items were lost during the carry; M6 could not be answered: with the arm base 0.267 m ahead of `base_link` and +-110 degree pan, a 420 mm bin centred on `base_link` is unreachable | Bryan: where is the bag mouth in CAD? |

The grasp is the bottleneck: no tested method got above about 0.25 of simulated grasps, and every upright can and flat wrapper failed. Part of this may be the sim, because M4 shows our sim and Christopher's disagree on friction, and M5 (fit to real data) is not possible until real measurements exist.

## 3. Design parameters (R23, one TUNE seed, N=32: only the top block is clear)

Most influential first: sonar cycle delay and how the sonar safety rules are configured; camera height, pitch and view together; skid-steer slip; pick-zone size. Little effect on items/min: detector hit rate, pick time, grasp reliability (a failed grasp only costs a retry in nav_bench). Test: time the real sonar cycle and measure real slip with `calibrate_drive` (already in `docs/HARDWARE_TESTS.md`).

## 4. Considered but not run

* SLAM or lidar mapping (SLAM Toolbox, Cartographer): no lidar; the sonar grid in R18 is the substitute.
* 6-DoF grasp networks (GraspNet, AnyGrasp): no depth camera.
* Image-based RL and VLA policies (SmolVLA, diffusion, ACT) trained here: no GPU; R12 is paused.
* RL grasping and navigation (R9 to R13, R21): paused in `QUEUE.md`, so there are no RL results and no claim either way.
* M5, fitting to real data: no real measurements yet.
* Not done inside run items: a grasp method swapped into the nav loop (the benches are not coupled), layers retuned together, Pi 5 timing (R24 script exists, never run on a Pi), the shelf tolerance in mm (M6, no bag geometry).

## 5. Proposed for `dev` (Bryan decides; nothing was changed)

1. IMU yaw fusion in the behavior pose (largest nav gain; needs the IMU wired and a bias calibration, IMU model not confirmed).
2. Item memory with nearest-first order.
3. Potential-field avoidance if fewer collisions matter more than speed.
4. Optional: tighter blind-stop tolerances (better placement at the arm, no change in items/min).
5. Question for Bryan: bag mouth position and the real arm pan range (M6).
6. Run `research/pi_bench.py` on the Pi 5 before adopting 1 to 3.
