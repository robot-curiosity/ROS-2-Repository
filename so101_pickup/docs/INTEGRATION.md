# Frames, grasp log and overlap: perception, grasp planner and `dev`

Audited 2026-12-23 against `dev` (aaad87d) and `christopher/geometry-grasping` (caae6b9, PR #87), including its
`docs/SIM_MATCHING.md`. **Nothing here was measured on the robot.** Offsets marked OPEN are not confirmed; do not build them
into code or calibration. The grasp runner (TODO 55) and gripper bug (TODO 56) stay with Bryan's agent.

## Reference points
All axes: x forward, y left, z up, metres. The points differ.

| | Point | Where it is | Used by |
|---|---|---|---|
| **P** | Pan axis | x = +0.0388 m from O | hand measurements |
| **O** | Model origin, `base` body | 38.8 mm behind P; **2.4 mm above B** in the model | URDF, MuJoCo, all kinematics |
| **B** | Base bottom | underside of the printed base | the log format's text for z |
| **T** | Bench table surface | equals B only if the base stands directly on it | cube message and masks: z = 0 here |
| **F** | Robot floor | 0.2155 m below the arm shelf (CAD) | grasp log on the robot |
| **L** | `base_link` | on the robot; see OPEN 4 | `dev` driving and `/vision/target` |

The gripper also has two reference points:

| | Point | Used by |
|---|---|---|
| **G** | `gripper_frame_link`: tip of the fixed finger, at its inner face | `dev` kinematics, our `kinematics.py` |
| **K** | `pinch`: 12.0 mm from G towards the moving finger, 8.1 mm higher with the gripper straight down | the grasp planner |

K is where the centre of a 24 mm cube sits against the fixed finger. For another object the centre is half its width from that finger.

## What agrees
- x, y and axis directions of the cube message, masks, planner, URDF and log. Planner and URDF use the same model commit (141aea7).
- Kinematics: ours and `dev`'s agree within 0.02 mm at wrist roll 0.
- The interface documents here and in the planner branch have the same text (line endings differ).
- **Our output works with the real planner code** on 20 rendered cubes, offline: `vision_input.decode` accepted 18 and refused 2 as
  out of reach; `MaskSession.propose` accepted all 20 five-frame bursts. Median error: cube 0.12 mm, grasp point 0.13 mm.
  This checks formats and geometry, not camera accuracy.

## OPEN: transformations to settle
| # | Question | Size | Who |
|---|---|---|---|
| 1 | **Is log z measured from O or B?** The text says B; the kinematics use O. With B at 0.2155 m the floor is at -0.2155 m from B but -0.2179 m from O | 2.4 mm | Bryan, Christopher |
| 2 | **Which gripper point does `command.grasp_xyz_m` mean, G or K?** A planner grasp sent to `dev`'s IK unchanged puts the grip centre about 12 mm to the side and 8-9 mm too high | 12 mm, 8-9 mm | both |
| 3 | **Shelf height 0.2155 m** is from CAD. Pads, clamps and tilt are unknown | unknown | measure |
| 4 | **`base_link` height.** The CAD camera numbers put it 0.060 m above the floor; `grasp_bench` and SIM_MATCHING treat it as on the floor. Subtracting (0.115, 0, 0.2155) is right only for the second | 60 mm | Bryan |
| 5 | **Arm position in `base_link`:** x 0.115, y 0 m, no rotation. A placeholder | unknown | measure |
| 6 | **Camera to arm:** none exists until the mount is fitted and calibrated. Moving the camera or arm voids it | - | Saturday |
| 7 | **Joint zeros and directions** of the real arm against the model | unknown | later, needs servo access |
| 8 | **Jaw:** planner radians (0.90 open, -0.15 closed), log 0-100, ours 0-1 over this arm's range. No measured link between them. The planner's "jaw is empty" test needs radians within 0.005 | unknown | later, needs servo access |
| 9 | **Clock** between the Pi and the arm computer | - | both |

**Wrist roll and yaw.** In the model, with the gripper straight down, closing direction = -pan + roll - 2.8 degrees. `dev` always sends
roll 0, so it ignores the planner's yaw. Its kinematics also leave out G's offset from the roll axis: up to 9 mm at 69 degrees.

**Yaw means three things:** cube message = face normal, repeats every 90 degrees; planner = closing direction, every 180; log = longest
side, 90 degrees from the planner's for a long object. A cube has no longest side: rule needed.

## Simulation assumptions against the camera and robot
| Simulation | Here | Consequence |
|---|---|---|
| Base and table at z = 0; planner refuses any z but 0.012 m and keeps its target at or above 0.010 m | robot floor about 0.216 m lower | **The planner works for the bench only.** It refuses a floor target; do not shift z to get past that |
| Camera straight above, 0.60 m up | CAD camera tilted 35 degrees, nearest visible floor 0.69 m ahead of `base_link` | On the robot the arm's pick area is **out of view**, so a fresh 100 ms burst of it is impossible |
| Masks on a plane 12 mm up | we use the real outline height (24 mm for the cube) | At 12 mm our cube grasp error rose from 0.13 to 1.1 mm. Taller objects are worse: a 66 mm can near the edge, about 10 mm |
| Five frames with independent 5 mm errors: 144 of 150 with retries | our rendered errors were the same in every frame | The planner's shared-error or bias case, **132 of 150**, is the safer expectation until measured |
| Frames 20 ms apart, oldest 80 ms | only the 1536x864, 100 FPS mode leaves time (oldest 55 ms) | use that mode |
| Objects 18-30 mm wide | litter: a can is 66 mm | The planner still **proposes** a 67 mm wide grasp without objecting. Whoever moves the arm must check width against the measured jaw opening |
| x 0.140-0.330, y +-0.095 m | our sender uses the same box | Only 69 % of a grid over that box passed the planner's reach check; expect `ik_rejected` |
| Smallest mask: contour area 80 | our limit is 64 cells | the planner may refuse very small masks we send |

x ranges from the arm base: cube message 0.140-0.330, masks 0.107-0.362, `dev` rig zone 0.235-0.445 m. Shared: 0.235-0.330 m.
Our own `pickup.py` planner allows z >= 0.005 m only, so it also refuses floor targets.

## Grasp log
`curiosity.grasp_trial/1` and its validator are identical in both branches. The planner branch already has a writer,
`shared_log.attempt_line`; use it rather than adding another. It always writes `source: sim`, so it cannot log real attempts yet.
- Object `cube` -> `other`; source `physical` / `synthetic` / `mock` -> `real` / `sim` / `dry_run`.
- `captured_s` is a monotonic clock and cannot become `time_utc` later. Record both at capture.
- `error_model` stays `unknown` until the mounted camera is checked.
- Our `attempts.jsonl` does not validate and must not be mixed in.
- **Success rules differ:** planner 30 mm for 0.5 s, log 100 mm and still held after 2 s. The 144 of 150 cannot be converted.

## Duplicate tools
Nothing of `dev` is changed here. Suggestions, not decisions:

| Job | Copies | Suggestion |
|---|---|---|
| Kinematics | `dev` `arm_kinematics`; our `kinematics.py`; planner `CartesianIK` / `YawIK` | settle G or K first, then one shared version with wrist roll |
| Arm control on one serial port | `dev` `arm_node`; our `pickup.py`, `gesture_service.py`, `teach_path.py` | `dev`'s on the robot. **Never run both:** our lock does not stop `dev` |
| Camera calibration | `dev` `calibrate_handeye` (floor, tilted camera, no lens distortion); our `table_calibration.py` (flat table, lens distortion, held-out check) | ours on the bench, `dev`'s on the robot |
| Dataset capture and scoring | `dev` `capture_dataset`, `eval_detector`; our `capture_dataset.py`, `evaluate_detector.py`, `annotate.py` | one image layout; keep `annotate.py`, `dev` has none |
| Detector | `dev` `detector` node; our `detector_service.py` | `dev`'s in ROS, ours for the bench preview |
| Averaging | planner `fuse`; our `temporal.py` | both: masks go to the planner unaveraged, cube messages are averaged here |
| Request checks | planner `vision_input.decode`; our `mock_planner.py` | the planner's decides; ours is for tests |
| Interface documents | here and in the planner branch | keep one copy when the branches meet |
