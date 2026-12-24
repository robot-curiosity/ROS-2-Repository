# Observation / action conventions (for a separate simulation / RL agent)

Status markers: **[verified]** = checked on this Pi/arm today; **[upstream]** = from the pinned
URDF, not yet checked against this arm; **[unverified]** = assumption to be checked.

## Robot model
- URDF: `upstream/SO101/so101_new_calib.urdf`, TheRobotStudio/SO-ARM100 commit
  `141aea7bcac2744d92998e30268c413202a56f96` (Apache-2.0, `upstream/LICENSE`). Identical (joint
  origins + all 13 meshes) to `/ros2_ws/src/so101_description` in the container **[verified]**.
- Use this file in simulation. Do not use arm-sim's calibration/poses (they belong to another arm).

## Joints, ordering, servo IDs
| index | name | servo ID | URDF limits (rad) | notes |
|---|---|---|---|---|
| 0 | shoulder_pan  | 1 | ±1.91986 | ID 1 = base rotation **[user-verified]** |
| 1 | shoulder_lift | 2 | ±1.74533 | ID mapping **[unverified]** |
| 2 | elbow_flex    | 3 | ±1.69    | **[unverified]** |
| 3 | wrist_flex    | 4 | ±1.65806 | **[unverified]** |
| 4 | wrist_roll    | 5 | -2.74385 .. 2.84121 | **[unverified]** |
| 5 | gripper       | 6 | -0.174533 .. 1.74533 (URDF) | see gripper below |

This order (`config.JOINT_ORDER`) is used everywhere in this project. Note that ROS
`/joint_states` publishes joints **alphabetically** (elbow_flex, gripper, shoulder_lift,
shoulder_pan, wrist_flex, wrist_roll) — reorder by name, never by index.

## Units
- Raw servo: encoder **ticks**, 0..4095, 4096 per revolution (STS3215), integer.
- Joint angle: **radians**, URDF axis and sign convention.
  `angle = sign * (ticks - zero_ticks) * 2π/4096`, per joint, from `calibration/joints.json`.
- Cartesian: **metres**, frame `base_link` (URDF). +X = arm forward at pan=0, +Z up, +Y left.
  Pan axis is at (0.0388, 0, ·) and the bottom of the base at z = -0.0024 m **[upstream]**.
- Time: seconds; command rate 50 Hz in this project.

## Zero convention
- `so101_new_calib`: zero of each joint = middle of its range (LeRobot convention). At q=0 the
  TCP is at (0.391, 0.000, 0.227) m, gripper pointing +X **[upstream]**.
- On this arm the zero is currently only a **hypothesis**: zero_ticks = (EEPROM min + max)/2,
  sign = +1 (servo EEPROM holds a lerobot-style calibration) **[unverified]**. Until
  `verify_fk.py fit` passes on holdout points, do not transfer absolute joint targets from sim to
  this arm.

## Gripper representation
- Control/observation in this project: **open_fraction** in [0, 1], 0 = closed, 1 = open, linear
  in ticks between the arm's measured closed/open ticks (until measured, its EEPROM limits **[unverified]**).
- The URDF `gripper` joint angle is NOT used for control (its zero is not measured on this arm).
- A stalled jaw is not evidence of a grasp by itself.

## TCP / end effector
- TCP = `gripper_frame_link`; approach axis = its +Z (points out along the fingers) **[upstream]**.
- 5 DOF: TCP position + approach tilt in the vertical plane through the base; jaw yaw about the
  approach axis only via wrist_roll.

## Suggested observation / action for an RL agent
- obs: `q[0:5]` (rad), `gripper_open_fraction`, optionally `q_dot` (rad/s), and a vision flag
  `trash_present` (bool) + `confidence` — **no object position** (camera is not calibrated to the arm).
- action: bounded **delta** joint targets (rad) per step + gripper target fraction; clip each step to
  `max_vel_deg_s / command_rate_hz` (0.6°/step at the defaults) and to the joint limits. Never
  train on or replay absolute encoder targets on this arm.
- Do not run exploratory RL on the physical arm.

## Today's demo gesture (for reproducing in sim)
Relative to the measured start ticks: approach = shoulder_lift +6°, elbow_flex +6°, jaw to 0.35
open; gripper_close to 0.05; lift = shoulder_lift −4° (from the approach pose); gripper_open
to 0.35; return to the exact start ticks. 7th-order rest-to-rest profile, max 30°/s, 120°/s², 600°/s³.
