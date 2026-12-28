# Research queue (do the first unchecked item; items marked `[paused]` are not open)

Read `README.md` first. Tick the item, and update `RESULTS.md`, in the same PR.

## Benchmarks first

- [x] R1. `nav_bench`. A fast 2D sim (numba or C if Python is too slow) with: skid-steer slip and odometry drift, the 8 real sonar positions with one-at-a-time timing, noise and dropouts, the real camera ground footprint INCLUDING its near limit, detector misses and false positives, and pick time per item. Scenario sets: open yard, yard with benches/poles/planters, walls and corners, corridor; sparse, dense and clustered litter. Fixed TUNE and TEST seeds. Metrics: items per minute, fraction collected in 10 min, coverage, distance, total turning, collisions, near misses, final position error. Add the current `dev` behavior as the baseline row. Define the method interface in one file.
- [x] R2. `grasp_bench` in MuJoCo with the official SO-101 model at the real shelf height (0.2155 m). Objects: can upright, can lying, crushed can, 0.5 L bottle lying, paper cup, paper ball, flat wrapper (state how it is approximated). Randomize pose, yaw, size, mass, friction, floor friction, servo lag and torque limit, and the position error the gripper sees (0, 1, 2, 3 cm). Success: lifted 10 cm and still held after 2 s. Report collisions with the floor and time per grasp. Baseline row: `dev` waypoints from `plan_pick_poses`. First check whether the gripper physically opens wide enough for each object, and report the ones it cannot take.
  Done in `research/grasp_bench/` (README there). Decisions, agent's: success is
  judged after a 2 s hold of the last command; position error is a fixed
  magnitude (0-3 cm) in a random direction; object friction is the contact
  friction (arm geoms are 0); gripper 0-100 maps onto the jaw range -10..100
  degrees; jaw collision uses CoACD pieces; mount x 0.115 m is dev's placeholder.
  Opening check, hold check and both rows are in RESULTS.md. Baseline 0 of 560.
  **For R4: first find any grasp that scores above 0** (the mid-air hold works, so
  look at finger height and approach angle; an upright can and the flat wrapper have
  no pinch window from straight above, so try angled and side approaches). If no
  family succeeds, re-examine the jaw hulls (concavity 0.116 on the moving jaw)
  before concluding the gripper cannot do it.
- [x] R3. Camera and drive gap study. Using the geometry only: which floor area is visible for each pitch (25-60 degrees), mast height and landscape/portrait mounting, and how it overlaps the pick zone. For the current mounting, how far the robot must drive without seeing the item, and the resulting position error for several odometry error levels. Rank the fixes: blind final drive, more pitch, portrait mount, a second camera, a wrist camera. Give angles and centimetres Bryan can act on.
  Done in `research/camera_gap/` (geometry only, no randomness except a fixed Monte Carlo seed). Decisions, agent's: the item counts as seen only inside the image by 0.10 at the bottom (dev's `blind_trigger_floor_y` 0.90) and 0.05 on the other sides; the blind drive is straight at the dev approach speed 0.2 m/s to dev's `blind_pick_x` 0.40; odometry error levels are listed in `geometry.ODOM_LEVELS`, the `nav_bench` row measured from the sim; the second and wrist camera mounts are illustrative, not in the CAD. Results in RESULTS.md. For R19: the blind stretch is 0.36 m (1.8 s) with the current mount; R4 should be judged against the 0-3 cm error levels.

## Match the sims first (Dec 23: do these before anything below)

Bryan and Christopher agreed to match simulators, reach and physical measurements before more
learning work. Use `docs/GRASP_LOG_FORMAT.md` and `docs/SIM_MATCHING.md`. Do not tune the sim to
raise a score: change an assumption only because of a measurement, a datasheet or a proven error.

- [x] M0. Correct the contacts and the geometry FIRST. **Contacts:** read `research/notes/2026-12-23-contact-stiffness.md`; the v1 contacts were far too soft for light objects and made gripping impossible. Use its settings, add a test that a 13.5 g object squeezed with 10 N overlaps the jaws by less than 1 mm, and check that scores do not change much at twice the stiffness. Reproduce the note's tables with a committed script, more trials per cell, and gripper opening, grasp height and gap in the tuning grid. Treat jaw friction as its own variable (0.2 to 1.0) in every table instead of drawing it at random. **Geometry:** `grasp_bench`, `nav_bench` and `camera_gap` used an arm position from a different robot (0.115 m) and 120 mm wheels. Take every dimension from `docs/ROBOT_GEOMETRY.md`: arm base 0.267 m, shelf 0.2005 m high and 0.124 x 0.115 m, camera 0.627 m high, 90 mm wheels. Note that `scene.build` has the mount as a default argument and `ik._model` is cached, so changing `scene.MOUNT` alone leaves the IK on the old mount. Also fix `Scripted._move`, which restarts the gripper command from the measured value and so loosens the grip at each move (same flaw as TODO item 56). Bump the benchmarks to v2, rerun every row in RESULTS.md once on TEST seeds, and mark the v1 rows "wrong geometry, do not cite".
  Done (Dec 24, one run): v2 of `grasp_bench`, `nav_bench` and `camera_gap`; every row rerun on TEST seeds, v1 rows marked
  "wrong geometry, do not cite"; see the M0 section of RESULTS.md. Decisions, agent's: contacts `solref` 0.004 1 /
  `solimp` 0.95 0.99 0.001 0.5 2 / 2 ms step on every geom (`scene.set_contacts`); shelf assumed centred under the arm base;
  jaw friction is `--friction` (rows at 0.3, 0.6, 1.0); scripted parameters retuned at friction 0.8 on 3 TUNE seeds; the contact
  tables are `contact_tables.py` (20 TUNE seeds per cell, 27-point opening x height x gap grid per object); twice the stiffness is
  `--contact-scale 2`; `nav_bench` and `camera_gap` needed only the refreshed dev snapshot (commit 8c10a67) and camera 0.627 m.
  Result: the best scripted grasp now holds 361 of 1680 (0.215); dev's waypoints 0 of 1680. For M1-M3: the small families
  (angled, side, sweep, ground_push) are rarely attempted (IK), and cells vary by up to 9 of 20 between 1x and 2x stiffness.
- [x] M1. Export. Make `grasp_bench` write shared-format records (convert to the arm base frame; unreachable targets are logged too), check them with `grasp_log.py`, and regenerate the R2 and R4 rows from them. The totals must stay the same.
  Done (Dec 24, one run): `grasp_bench.export` and `run --jsonl`; all nine v2 TEST rows rerun, CSVs identical to the committed ones,
  records in `research/results/grasp_log/` (all pass `grasp_log`), totals unchanged; see the M1 section of RESULTS.md and the
  README of `grasp_bench`. Decisions, agent's: arm base frame = world minus the mount (floor at z -0.2005); fixed-magnitude error
  is `per_trial` with the magnitude in `error_sigma_m`; failure words chosen by rule (slipped, collision over 5 N, pushed_away over
  5 cm, missed); `hold_s` 2.0 on success, null otherwise; gzip files because 1680 lines are about 1.9 MB plain. For M3: add `per_frame`
  in the bench, then `export` needs no change except `frames_averaged`.
- [x] M2. Audit our own sim. On reachable lying cans and bottles with no position error the best scripted grasp won only 3 of 9, so look for what is wrong or too harsh in `grasp_bench`: jaw collision pieces against the real STL, contact and friction settings, time step and solver, gripper force against the STS3215 datasheet at 12 V, object friction range, rigid objects, the assumed 0-100 to jaw angle mapping, arm mount. Vary one at a time on TUNE seeds and rank by effect. Fix proven errors, bump to v2, rerun existing rows.
  Done (Dec 24, one run): no proven error, so v2 stays and no row is rerun; ranked table, the jaw-hull-against-STL check and a tilted-plane friction check are in
  the M2 section of RESULTS.md (`audit.py`, `jaw_hull_check.py`, `friction_check.py`). Decisions, agent's: sample = scripted `yaw_aligned`, lying can and bottle, 0 error, TUNE
  seeds, friction 0.3/0.6/1.0; changes judged by episodes gained and lost on the same episodes, |net| of 5 or less is noise; solver settings are NOT changed for lack of a
  measurement. The "3 of 9" in the note above was v1. Not done: hulls shrunk to the STL as a variant, datasheet read in full, rigid against soft objects. For M3/M4: make cone and
  `impratio` identical in both sims before comparing.
- [x] M3. Common test set. Add a 5 mm error level in both forms (`per_trial`, `per_frame` with 5-frame averaging) and a fixed set of 150 reachable cases (object, pose, size, mass, friction, seed) saved as one JSON file that any simulator can load, plus the full set including unreachable targets. Report both, and first-try apart from with-retries.
  Done (Dec 25, one run): `research/cases/` (150 reachable, 200 with 50 unreachable, seeds 3000+), `grasp_bench.cases`,
  `run_cases` (3 attempts per trial) and `m3_sweep.sh`; every method run once at 0 mm and at 5 mm per trial and per frame (x5); see the M3
  section of RESULTS.md. Decisions, agent's: reach = IK finds a floor frame (3 cm up) at pitch 90/75/60/45 over the true position; per frame = mean of 5 offsets
  of 5 mm each; a retry needs the object on the floor, in the zone and not tipped, with a fresh error draw; the common set is not tuned on. Result: 5 mm costs
  5-9 of 150, per trial and per frame look the same, retries add 3-6, `yaw_aligned` 60 of 150 first try; no clear differences except yaw against no yaw.
  For M4: load `research/cases/common_150_reachable.json` in both sims (frames: arm base, floor at z -0.2005); retries here are a plain rule, not R6.
- [x] M4. Compare with Christopher's planner (now on `christopher/geometry-grasping`, PR #87; start with `docs/SIM_MATCHING.md` and `research/christopher_grasp/README.md` there). His 139/150 first-try result is for objects 18-30 mm wide on a table level with the arm base; a can is 66 mm wide and about 20 cm lower. So report small objects and full-size litter separately, and first check which litter widths fit between the jaws at all. Read his code without pushing to his branch, fill in his column of `docs/SIM_MATCHING.md` from his code, and run all four combinations: each planner in each sim, on the M3 cases. Explain the largest differences. His Phase 3 sim used jaw friction 0.55, 0.85 and 1.2 only, so also run both planners at 0.2, 0.3 and 0.4, jaws near fully open. Christopher is out of AI usage for now, so this item also covers the friction and full-size litter runs that were meant for his side.
  Run 3 (Dec 25): closed with what exists under the three-run rule; the three follow-ups below were NOT done (see RESULTS.md M4, Run 3).
  Runs 1-2 of M4 (Dec 25): all four planner-by-sim combinations done (his planner and ours, each in our sim and in his); no clear difference between the planners in either sim; the sims
  disagree on small boxes at friction above 0.55. Item left unchecked. See the M4 section of RESULTS.md and
  `research/notes/2026-12-25-m4-planner-comparison.md` ("Continue from here": 1. one-at-a-time ablation of the high-friction small-box failures in our sim,
  2. his other shapes in our sim, 3. full-size litter in his sim). Decisions, agent's: his planner's `MaskSession` dropped, mask drawn from the true
  footprint, our `yaw_aligned` executor as his planner's motion, small cases = his plain box kind with our pose and noise draws (`small_150_reachable.json`), his runtime's xy window ignored and reported,
  `research/m4_his_sim.py` runs his unchanged code (two processes; one process per 1.5 GB), `--planner ours` = mean mask centroid plus oracle yaw inside his `run_path`.
- [x] M6. Shelf height tolerance. Christopher reported (Dec 24, code not in the repo; see `docs/TEAM_STATUS.md` on dev) 129 of 180 pickup-to-bag routes at 200.5 mm, 0 at 175.5 mm or lower and 108 at 225.5 mm. Find how fast it drops: shelf at 180, 185, 190, 195, 200.5, 205, 210, 215 and 225 mm, full-size litter over the pick zone, route from floor grasp to release over the bag. First look for his study on a `christopher/*` branch and use his geometry if it is there; otherwise model the frame, front rail, hoop, mast and shelf as simple boxes from `docs/ROBOT_GEOMETRY.md` and CAD notes, and label it "simplified frame". Give the height tolerance in mm, a map of where the failed targets are, the step that fails (pickup, lift, travel, release) and the best parking distance for the robot.
  Run 1 (Dec 25): `research/shelf_tolerance/` built (simplified frame, collision check, RRT-Connect, sweep, envelope; tests in `test_shelf_tolerance.py`), results in RESULTS.md M6. Left unchecked.
  Finding: with arm base x 0.267 and pan +-110 degrees the bag mouth of a centred 420 mm bin is unreachable, so no shelf tolerance can be read from the simplified frame. Continue from here: needs the
  real bin position, rail height and hoop (Bryan's measurement or Christopher's CAD), then rerun `shelf_tolerance.run` for that layout and add the contact map and the failing-step table.
  Run 2 (Dec 26): still no real bin layout on any branch, so added `reach_map.py` (which release points the arm can reach per shelf height, bin-free; RESULTS.md M6 run 2). Left unchecked. Run 3 continues from here: real layout if it exists, else finish with the reach map and tick.
  Run 3 (Dec 26): closed under the three-run rule. No real layout exists on any branch; grid extended to x 0.80 for release heights 0.26 and 0.30 m (RESULTS.md M6 run 3). NOT done: tolerance in mm, failing step, contact map, parking distance (need Bryan's bin position, rail height and hoop).
- [x] M8. **Do this before M7.** The robot's grab changed on dev on Dec 25 (#119): jaws open going down, item between the jaws (`jaw_offset` 5 cm), contact means close, then `carry` instead of folding to stow. (1) Run `refresh_dev_snapshot.sh`, adapt `grasp_bench/baseline_dev.py` to call
  `run_moves` with `touch_pose` = the grasp pose as `arm_node.py` does, and rerun the `dev_baseline` row on the TEST seeds. A one-off run outside this folder gave 37 of 150 on `cases/common_150_reachable.json` with 5 mm error (ball 12 of 21, upright can 10 of 22, cup 8 of 21, bottle 4 of 21, lying can 3 of 22, crushed can and wrapper 0); confirm or correct it.
  (2) Then turn the wrist: add the item's direction to `plan_pick_poses` (oracle first, then with 10 and 20 degrees of error, then from the box shape alone, which is all the detector gives). Report per item. If the version without an oracle is clearly better on the TEST seeds, propose it in RESULTS.md for dev; do not change dev.
  Done (Dec 25, run 1, dev 22d5af4): baseline on the new grab 146 of 1680 on TEST seeds (0.087), 27 of 150 on the common set (the one-off 37 was NOT reproduced); wrist turned: 249 with true yaw (0.148), 208 with 20 degrees error (0.124), 193 from the bounding box alone (0.115, no clear difference from the baseline), so nothing is proposed for dev. See RESULTS.md M8. Not done: why the other attempts fail, a friction sweep per variant, rerun of the `nav_bench` rows against the new snapshot.
- [x] M7. Drop into the bag. Extend `grasp_bench` past the lift: carry to the bag, release, let it settle. Bag with a thin soft liner compared with a hard box and with none. Try release height, position and gripper opening speed. Report every trial at four stages out of ALL requests: route found, held, in the bag, no hard contact. Report contacts by pair (frame, rail, hoop, mast, sonars, arm itself, bag) with peak force and depth, and count bag contact separately, since touching a soft bag is not a crash. For misses say bounced out, rolled out or released in the wrong place. Sweep jaw friction 0.2 to 1.0. If `docs/HARDWARE_TESTS.md` on dev has real drop-test counts, compare with them.
  Run 1 (Dec 26): `grasp_bench/drop.py`, `drop_run.py`, `drop_table.py`, `m7_sweep.sh`, tests in `test_drop.py`; TUNE sweep and TEST rows (3 bag variants x 1680 requests) in RESULTS.md M7. Left unchecked.
  Finding: bag hard / soft / none make no clear difference in success; 77 of 400 held items are lost before the release pose; the bag layout is ILLUSTRATIVE (no real position on any branch).
  Run 2 (Dec 26): carry loss is a time effect (10 deg/s loses far more than 30 or 60; lifting higher first does not help), arm-arm contact = gripper against shoulder link, friction 0.2 and 0.8 run on TEST seeds (success rises steeply with friction, bag variants never differ); RESULTS.md M7 run 2. Left unchecked.
  Run 3 (Dec 26): closed under the three-run rule. Release pitch 45-90 degrees: no clear difference, and it is not the cause of the gripper-shoulder contact; with the bag present during the carry the arm hits it in 125 of 185 lifted requests (invented bag in the pick zone). NOT done: real layout, frame, rail and hoop, deformable bag, bounce (no real positions or data; RESULTS.md M7 run 3).
- [ ] M5. Fit to real data. SKIP, leaving it unchecked, until `research/real_logs/` or `docs/SIM_MATCHING.md` holds real measurements. Then set reach, jaw opening, friction and grip force from them, and report how well each sim predicts trials it was not fitted on.

## Grasping, without learning

- [x] R4. Scripted grasp families: top-down, angled, side, gripper yaw aligned to the object, sweep/scoop, push against the ground then close. Per object and per position-error level.
  Done in `research/grasp_bench/scripted.py` (+ `ik.py`, `tune_scripted.py`, `reach_map.py`). Decisions, agent's: one parametrized policy with a preset and tuning grid per family; the sweep family stands for sweep/scoop (no separate scoop); yaw is an oracle (+20 degree variant) because the detector gives none; run ends at the lift pose; own joint mover at 30 deg/s instead of dev's `arm_safety`. Best: yaw_aligned 5 of 560 (0.004-0.021); most others 0. Reach (arm at the placeholder mount cannot go beyond x about 0.42 m at the floor) and the squeeze on heavy items are the limits. For R5: tune `yaw_aligned` and `top_down` on can_lying and bottle_lying; for R6: the lifted-then-slipped cases are the feedback target. Results in RESULTS.md.
- [x] R5. Optimized grasps: tune the parameters of the best families with CMA-ES and with Bayesian optimization, per object type and one shared setting.
  Done (Dec 26, one run): `grasp_bench/optimize.py` (numpy-only random search, CMA-ES, GP + expected improvement), `grasp_bench/r5.py`, tests in
  `test_r5.py`, results in `research/results/r5/` and the R5 section of RESULTS.md. Decisions, agent's: `yaw_aligned` (per object and shared) and `top_down`
  (shared only, compute) tuned over jaw opening, frame height, stand-back and pitch; 30 evaluations per run starting from the R4 point; 12 (per object) or
  42 (shared) TUNE episodes per evaluation at friction 0.8; episode score = success + 0.25 if lifted but not held; one optimizer seed; TEST rows on the same
  1680 episodes as R4. Result: no clear difference overall (per-object Bayesian 410 and CMA-ES 399 against R4 361 of 1680; shared 375 and 343; `top_down` 228 and 166
  against 207); clear gains only for can_upright (0 -> 31) and can_crushed (65 -> 120), and can_lying got lower on TEST (overfitting). For R6: the
  lifted-then-slipped cases are still the feedback target; the per-object settings are not a safe base.
- [x] R6. Feedback without vision: use servo position and load to detect contact, a missed grasp and a slip; regrasp, small search pattern, retry policies. Measure what each retry adds and costs in time.
  Done (Dec 27, one run): `grasp_bench/feedback.py` (detector from gripper position and load, retry modes, ring search pattern), `r6.py`, tests in
  `test_feedback.py`, results in the R6 section of RESULTS.md. Decisions, agent's: `empty` (value <= 4) triggers a retry, thresholds fixed before the TEST run
  (sim signals do not overlap, so TUNE could not choose them); a slip shows as `empty` after the lift; ring of 1 cm and 2 cm; dwell 1 s counted inside the 2 s judge hold.
  Result: no clear gain (60 -> 64-67 of 150 at 5 mm); `empty` is a reliable signal, 18 of 81 failures are invisible (squeezing but not lifting). NOT done: descent contact
  detection, squeeze increase after a slip, noise on load, stopping retries by object class (R7). For R7: a table that skips retries on can_upright and flat_wrapper saves about 15 s on those trials.
- [x] R7. Strategy choice: pick the grasp family from what the detector gives (class, box shape) with a lookup table, a small regressor and a contextual bandit.
  Done (Dec 27, one run): `grasp_bench/strategy.py` (context, lookup table, ridge logistic, LinUCB), `r7.py`, `r7_tune_runs.sh`, tests in `test_strategy.py`, results in
  `research/results/r7_*.csv` and the R7 section of RESULTS.md. Decisions, agent's: arms are the seven R4 families (also a `no_yaw` arm set); context = class + noisy
  footprint (10 percent); TUNE data = 6 TUNE seeds x 7 objects x 4 errors x 3 frictions per family; TEST rows replayed from the R4 TEST CSVs (deterministic outcomes), run once.
  Result: no clear difference; lookup and logistic equal always-`yaw_aligned` (361 of 1680), LinUCB 299-342, best possible choice in hindsight only 401. Selection among
  families has little to win; a yaw estimate is what matters. For R8/R22: use `yaw_aligned` with the best yaw available. NOT done: class confusion, retry-policy selection by class.
- [x] R8. Trajectory generation: joint interpolation, Cartesian straight line, minimum jerk, RRT-Connect with collision checking against the hoop, mast and shelf. Compare time, clearance and torque.
  Done (Dec 27, one run): `research/trajectory/` (profiles, planners, judge, `run`, `report`), tests in `test_trajectory_r8.py`, results in `research/results/r8_trajectory*.csv` and the R8 section of RESULTS.md.
  Decisions, agent's: equal peak joint speed (dev's 30 deg/s) for every method, so min-jerk takes 1.875 times as long; Cartesian line = IK at 12 points (1 mm tolerance; 4 mm as a variant), natural cubic spline, 25 degree jump limit; RRT-Connect only
  when the joint path is blocked, then shortcutting; torque from `mj_inverse` with contacts off and an assumed 0.35 kg item; the bin layouts are ILLUSTRATIVE (rail x 0.58 m, top 0.22 m, hoop 0.05 m; no real layout exists) and the carry starts 0.30 m above the floor.
  Result: min-jerk smooths the start and stop (0.73 times the peak torque) for 1.875 times the time; a straight line is exact but IK found one for 31 of 57 tasks; RRT-Connect solved 5 of 7 blocked paths. Nothing for dev. NOT done: servo lag, the M7 drop run with min-jerk, a trapezoid profile.

## Grasping, with learning (PAUSED: do not start until M4 and M5 are ticked)

- [paused] R9. RL environment on `grasp_bench` (state-based: joint positions, load, estimated object position with error; 25 Hz). Small position steps as actions. Check random and scripted policies score the same as in R2/R4.
- [paused] R10. Residual RL: PPO and SAC learning a small correction on top of the best scripted grasp from R4/R5. Three seeds, learning curves.
- [paused] R11. RL from scratch: SAC (with a success-shaped reward and a curriculum) and PPO at the same step budget as R10. Three seeds.
- [paused] R12. Imitation: behavior cloning and a small action-chunking policy trained on scripted demonstrations in sim with state inputs. Then a one-page real-robot recipe for LeRobot ACT/diffusion/SmolVLA from current LeRobot docs: demos needed, GPU, whether a leader arm and wrist camera are needed, Pi 5 speed. Cite sources; do not claim results.
- [paused] R13. Grasp face-off: the best method of each kind (scripted, optimized, feedback, residual RL, RL, imitation) on TEST seeds, then stress each with friction, mass, servo lag and position error outside the training range. State plainly whether RL beat the scripted grasp and by how much.

## Moving around

- [x] R14. Coverage patterns: lawnmower (current), spiral, expanding square, perimeter then rows, random bounce, frontier-based, boustrophedon with obstacle cells. Include odometry drift, since patterns that turn a lot suffer from it.
  Done (Dec 27, one run): `nav_bench/patterns.py`, `method_patterns.py`, `r14_sweep.sh`, `r14_pick.py`, `r14_report.py`, tests in `test_patterns.py`, results in `research/results/r14/` and the R14 section of RESULTS.md. Decisions, agent's: only dev's search path is swapped (approach, avoidance, safety unchanged); spacing tuned over 1.0/1.56/2.2 m on 2 TUNE seeds; seven patterns (lawnmower, spiral in, expanding square, perimeter then rows, random bounce, frontier, cells); `cells` skips sonar-marked cells without planning around them.
  Result: expanding square 0.82 items/min (0.74-0.89) against 0.61 (0.54-0.68) for dev, frontier 0.80 and cells 0.78 also above; spiral, perimeter-rows and tuned lawnmower no different from dev. Caveat: sim starts near the arena centre (favours outward patterns). For R15/R16: reuse `PatternSearch`; the believed-coverage grid `SeenGrid` is the base for a belief map.
- [x] R15. Search by probability: a belief map of where litter is likely (walls, benches, near previous finds), information-gain next viewpoint, stop-and-scan versus drive-and-look.
  Done (Dec 27, one run): `nav_bench/belief.py`, `method_belief.py`, `r15_sweep.sh`, `r15_report.py`, tests in `test_belief.py`, results in `research/results/r15/` and the R15 section of RESULTS.md. Decisions, agent's: only dev's search path is swapped; belief = prior x look factor on a 0.25 m grid, camera footprint with the 0.69 m near limit, next waypoint = most expected finds per second on a 0.75 m grid; variants find-bump (G=4, hand set), stop-and-scan, a wrong edge prior as a test; 2 TUNE seeds per variant, then all variants once on TEST.
  Result: belief search 0.80-0.90 items/min against 0.61 for dev, no clear difference from `expanding_square` 0.82 or `frontier` 0.80; the find-bump helps a little in clustered litter, stop-and-scan makes no clear difference. NOT done: obstacle priors, tuning the bump, learning the detector range curve (RESULTS.md R15).
- [ ] R16. Order of pickup: nearest first, 2-opt tour over remembered items, orienteering with a time limit, finish-the-row-then-collect.
- [ ] R17. Local control and avoidance with only 8 slow sonars: current reactive rules, potential field, VFH+, dynamic window, pure pursuit, MPPI. Include sonar delay.
- [ ] R18. Global planning on a sonar-built occupancy grid versus a map drawn beforehand: A*, Theta*, hybrid A*, D* Lite, RRT*. Also say when no global planner is needed.
- [ ] R19. Final approach into the pick zone: turn then drive, visual PID, polar controller, pure pursuit to a stand-off point, blind last segment, stop-and-relook. Metric: final position error at the arm, which feeds the grasp success curves from R4.
- [ ] R20. Position tracking: wheel odometry, + gyro, + GPS, + AprilTags at the yard corners, + visual odometry (cost on the Pi 5). Effect on coverage and return-to-item error. Mark which parts Bryan does not have.
- [paused] R21. RL navigation: a small PPO policy for avoidance and for search in `nav_bench`, against the best classical rows. Three seeds.

## Put together

- [ ] R22. End to end: combine the best grasp, approach, coverage and avoidance; compare with the `dev` baseline and with each part swapped alone, so the gain of each is visible.
- [ ] R23. Design-parameter sensitivity (this is Bryan's research question: which design parameters most affect pickup accuracy and efficiency). Morris screening then Sobol indices over camera pitch, height and view, detector accuracy and rate, drive speed, wheel slip, odometry error, sonar count and delay, pick-zone size, grasp position error, gripper torque. Plots plus a plain-language table.
- [ ] R24. `research/pi_bench.py`: one command Bryan runs on the Pi 5 to time every finalist (planner, policy inference). No extra packages beyond numpy and onnxruntime.
- [ ] R25. `research/SUMMARY.md`: two pages. For each area: what to use now, what to try after the January submission, what to drop, the evidence, and the shortest real-robot test that would confirm it. List the methods considered but not run, with the reason (no lidar for SLAM Toolbox, no depth camera for 6-DoF grasp networks, no GPU for image-based RL, and so on). List any proposed changes for `dev` for Bryan to approve.

When only skipped or paused items are left, stop. Do not invent new ones.
