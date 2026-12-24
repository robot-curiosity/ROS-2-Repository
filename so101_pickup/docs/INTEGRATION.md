# Fit with the shared frame and grasp log (audit against `dev` at aaad87d, 2026-12-23)

Compared with `docs/GRASP_LOG_FORMAT.md`, `docs/SIM_MATCHING.md`, `grasp_log.py` and `arm_kinematics.py`. Nothing here was
measured on the robot. The grasp test runner (TODO 55) and the gripper bug (TODO 56) are left to Bryan's agent.

## Frame
Shared definition: SO-101 `base` body, x forward, y left, z up, pan axis at x = +0.0388 m, robot floor at z = -0.2155 m.

| Check | Result |
|---|---|
| Axes | Same. Positive joint pan turns the arm to **-y** (right) in both |
| Pan axis | Same: x = 0.0388353 m in our URDF, in the official MuJoCo file (same pinned commit) and in `dev` |
| Forward kinematics, ours against `dev` | Within 0.02 mm at wrist roll 0 (3000 random poses); see difference 2 |
| x, y in `curiosity.cube.v1` and in our masks | Same origin and axes, if marks are measured as below |
| z in `curiosity.cube.v1` | **Different zero:** the table surface, not the base |

**Measuring marks by hand:** measure from the pan axis and add 38.8 mm to x. Measuring from the pan axis without adding it
puts every target 38.8 mm too close.

**Converting a cube message to the log:** x and y unchanged; `z_log = z_cube - arm_base_height_m`; frame name `arm_base` -> `base`.

### Differences
1. **2.4 mm in z.** The format says z is measured from the bottom of the base, but the official model's origin is 2.4 mm
   above the bottom of its base mesh. With the underside at 0.2155 m, the floor is at z = -0.2179 m in the model's frame, not -0.2155 m.
   Needs one agreed definition. We changed nothing. Our bench scripts use z = -0.0024 m for a table under the base, which is the
   model's frame.
2. **Wrist roll.** `dev`'s `arm_kinematics` leaves out the fingertip's 7.9 mm offset from the roll axis. The error is 0 at roll 0
   (the only roll `dev` commands now), up to 9 mm at 69 degrees and 15 mm at the end of travel. It matters once grasps are turned to match yaw.
3. **Workspaces barely overlap.** x from the arm base: cube contract 0.140-0.330 m, masks 0.107-0.362 m, `dev` rig zone
   0.235-0.445 m. Shared by all three: 0.235-0.330 m.
4. **Our planner is for a bench table.** `config/settings.toml` limits it to z >= 0.005 m, so it rejects every target on
   the robot's floor. That is the safe outcome; do not widen it before the arm is mounted and measured.
5. **A table calibration holds for one plane and one camera mount.** The bench calibration cannot be reused on the robot, where
   the camera is tilted and the floor is 0.2155 m below the arm base.

## Grasp log
We do not write `curiosity.grasp_trial/1` yet. A cube estimate from our pipeline fits the schema: `grasp_log.validate` accepted a
sample. `scripts/pickup.py` still writes its own `attempts.jsonl`, which does not validate and should not be mixed in.

| Ours | Shared log |
|---|---|
| millimetres internally, metres in messages | metres |
| cube `yaw_deg`: face normal, 0-360, repeats every 90 | `yaw_rad`, longest side. A cube has none; agree on a rule |
| mask yaw: jaw closing direction, repeats every 180 | `yaw_rad`, longest side: usually 90 degrees away for a long object |
| `captured_s`: receiver's monotonic seconds | `time_utc`: wall clock; cannot be converted afterwards |
| tilt 0 = straight down | example has `pitch_deg` -90 = straight down |
| jaw opening 0-1, over this arm's measured range | `gripper_open` 0-100; the mapping is not measured |
| source `physical` / `synthetic` / `mock` | `real` / `sim` / `dry_run` |
| object `cube` | `other` |
| success in the cube contract: 30 mm for 0.5 s | 100 mm for 2 s. **Results under the two rules cannot be compared** |
| shared error (`cov_shared_mm2`) / random error | `per_trial` / `per_frame` |

`error_model` stays `unknown` until the mounted camera has been checked: averaging only reduces the random part.

## Overlap with `dev`
No file of `dev` is changed. These pairs do similar jobs; which to keep is a joint decision:

| Here | `dev` |
|---|---|
| `scripts/capture_dataset.py`, `annotate.py`, `evaluate_detector.py` | `capture_dataset`, `eval_detector` (no labelling tool) |
| `scripts/table_calibration.py`: flat table, lens distortion, held-out check | `calibrate_handeye`: camera pose, no lens distortion |
| `vision/detector_service.py`: HTTP, presence only | `detector` node: `/vision/target` with a floor position |
| `scripts/pickup.py`, `gesture_service.py`, `teach_path.py`: raw servo bus, locked | `arm_node`, `arm_safety`: LeRobot |

Both arm stacks use the same serial port and neither knows about the other. **Never run both.** Our lock does not stop `dev`'s code.

## Open
- [ ] Bryan and Christopher: settle the z origin (difference 1) and yaw for objects without a longest side.
- [ ] Christopher: fill in the "Christopher's sim" column of `docs/SIM_MATCHING.md`. That simulator and its 144 of 150 result are
      not on this Pi, so nothing was filled in here.
- [ ] No ROS 2 node publishes our estimates, and there is no clock sync with the arm computer.
- [ ] CI runs only `src/trash_vision/test`; run `scripts/run_tests.sh` for this folder.
