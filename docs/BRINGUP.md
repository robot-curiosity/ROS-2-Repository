# Curiosity bring-up guide

Do the steps in order. Each step: wire, fill in `src/trash_vision/config/robot.yaml`
(the only file with hardware values), run, check PASS. After editing the yaml
run `colcon build --packages-select trash_vision` and `source install/setup.bash`
so the Pi uses the new values. Pins are BCM numbers 2..27. A pin plan will be in
`docs/PIN_BUDGET.md` once it exists (item 23); until then pick pins yourself and
let `hardware_check` catch duplicates.

## Safety (every step)

- Wheels OFF the ground (robot on a stand) until step 5 says otherwise.
- Fuse in the 12 V battery line. Check polarity and fuse before connecting the pack.
- Arm clear of people, bag hoop and wiring. Keep the arm at stow.
- A hand on the power switch / battery connector whenever motors or arm can move.
- `behavior.enabled` stays `false` until step 9.

## Bench test (any step, nodes stopped)

`ros2 run trash_vision bench <sonar|drive|arm|camera|all>` opens the hardware directly from
`robot.yaml`. Space bar = software E-stop (not a replacement for the power switch).

- `drive --wheels-off`: asks before each side, runs it forward for 2 s at 20 % duty (Pi GPIO backend only).
- `arm`: number picks a joint, `+`/`-` moves it 2 degrees, `q` ends. Hold the arm before it disconnects.
- `sonar`: live distance per sensor, `q` ends.
- `camera`: 5 frames as a text picture plus detections with `base_x`, `base_y`.

## 0. Power and fuse check

- Wire: 12 V pack -> fuse -> switch -> motor drivers; Pi on its own regulated 5 V.
- Run: multimeter on the fused rail with the switch on.
- PASS: about 12 V at the drivers, 5.0 V (+-0.25) at the Pi, no heat or smell.
- Common failure: reversed polarity or a missing common ground between Pi and drivers. Switch off and fix before going on.

## 1. Sonars

- Wire: 8 HC-SR04, trig and echo each to a GPIO. Echo is 5 V: use a divider or level shifter on every echo pin (Pi pins are 3.3 V only). Sensor order: front_1, front_2, rear_1, rear_2, left_1, left_2, right_1, right_2.
- Fill in: `ultrasonic.trig_pins`, `ultrasonic.echo_pins` (-1 = not fitted).
- Run: `ros2 run trash_vision hardware_check sonar`, then `ros2 launch trash_vision bringup_sonar.launch.py` and, in a second terminal, `ros2 run trash_vision sonar_test` (it reads the node's topics).
- PASS: `[PASS] sonar`; `sonar_test` shows each named sensor changing when you put a hand in front of it, none stuck or swapped.
- Common failure: no echo or stuck at max range (divider wrong, trig/echo swapped), or two sensors swapped in the list.

## 2. Motors (wheels off the ground)

- The wheels run on the Raspberry Pi Pico (decided Dec 25). Put the firmware on it first: [PICO_PROTOCOL.md](PICO_PROTOCOL.md).
- Wire: 2x MDD10A, one PWM and one DIR pin per side **to the Pico**; motors on the driver outputs; Pico to the Pi by USB; Pico ground to the driver ground.
- Fill in: `pico_bridge.serial_port`, the first four of `pico_bridge.pico_pins`, `invert_left`, `invert_right`. Give the four encoder pins their planned numbers too, even if nothing is wired yet.
- First run: `ros2 run trash_vision bench drive --wheels-off` (one side at a time at low power, works without encoders).
- With encoders (step 3) done: `ros2 launch trash_vision bringup_drive.launch.py`, then in a second terminal `ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"`.
- PASS: both wheels turn forward slowly; Ctrl-C or stopping the publisher stops them within 0.5 s.
- Common failure: a wheel turns backwards (flip its `invert_*`); a wheel does not start (raise `min_duty`); the log says `stall` (the wheel was driven for 1 s without encoder counts: stuck, unplugged, or `invert_enc_*` wrong; it clears when the command goes to zero).

## 3. Encoders

- Wire: A and B channel per side to the Pico (3.3 V signals only).
- Fill in: the last four of `pico_bridge.pico_pins`, then `pico_bridge.ticks_per_rev` from the tool below.
- Run: `ros2 run trash_vision calibrate_encoders` (spin each wheel exactly 10 turns by hand; paste the printed line into the yaml). Then `ros2 run trash_vision hardware_check drive`.
- PASS: `[PASS] drive`; with the wheels spinning forward (step 2 command) `ros2 topic echo /odom` shows x increasing.
- Common failure: odom x decreases when the wheel rolls forward (set `invert_enc_left` / `invert_enc_right`); ticks look 4x off (count after the gearbox, per wheel rev).

## 4. Drive calibration

- Fill in: `pico_bridge.wheel_radius_m`, `pico_bridge.track_width_m` (CAD 0.045 for the 90 mm wheels and 0.481 are not measured), `kp`, `ki` if the speed oscillates (`ros2 run trash_vision tune_wheels`, wheels off the ground, measures the response; see `docs/HARDWARE_TESTS.md`).
- Run: `ros2 run trash_vision calibrate_drive`, put the robot on the floor only when the tool asks, clear 2 m ahead, hand on the power. Paste the printed corrections.
- PASS: commanded distance matches the tape measure within about 5 %, and a commanded 360 degree turn comes back within about 10 degrees.
- Common failure: drives a curve (one wheel radius or one invert flag is wrong); turns too little or too much (track width).

## 5. Camera and detector

- Wire: Camera Module 3 on the Pi, stream running at `detector.camera_source`.
- Fill in: `detector.model_path`, `detector.camera_source`, then measure `camera_x_m`, `camera_y_m`, `camera_height_m`, `camera_pitch_deg` (CAD values are not measured).
- Run: `ros2 run trash_vision hardware_check camera`, `ros2 launch trash_vision bringup_camera.launch.py`, `ros2 topic echo /vision/target`. Put a marker at a known distance and run `ros2 run trash_vision calibrate_camera`; `hardware_check camera` prints the floor range the camera sees; with the CAD pose the nearest visible floor point is about 0.69 m ahead of base_link, so a can in the 0.35-0.56 m pick zone is NOT visible and `calibrate_pick_zone` refuses to run (it would read nothing useful). The robot picks through the blind approach (`behavior.blind_approach_enabled: true`): it stores the can position when the can nears the bottom of the image, drives the last stretch from odometry and stops with the can `behavior.blind_pick_x` m ahead of base_link. Measure the nearest visible floor point (stand a can on the floor and move it until the detector just sees it) and set `blind_pick_x` from the arm (`arm_touch_test`). `calibrate_pick_zone` only applies if the camera is pitched down enough to see the pick zone (then set `blind_approach_enabled: false` and use `pick_floor_y`). Camera pitch is Bryan's choice; the defaults are not changed.
- PASS: `[PASS] camera`; a can in view gives a target with `base_x`, `base_y` close to the tape measure (within about 3 cm at the pick spot).
- Common failure: no frames (wrong `camera_source`, stream not running); `base_x` consistently off (pitch or height wrong).
- Detector accuracy (optional, before field trials): with the detector stopped, `ros2 run trash_vision capture_dataset --surface <s> --lighting <l> --litter <type> --distance <m>` saves frames plus metadata JSON (no upload). Label them, then `ros2 run trash_vision eval_detector --model <model> --images <dir>/images` prints precision/recall per class, a confusion table and the F1-best `detector.confidence`. Retraining: [train_detector.md](train_detector.md).

## 6. Arm

- Wire: SO101 on USB, own supply. Arm clear, hand on the arm power.
- Fill in: `arm.port` (`ls /dev/ttyACM*`), then joint limits, gripper open/closed and the five poses. They are placeholders: tune each one at low speed.
- Run: `ros2 launch trash_vision bringup_arm.launch.py`; command stow, pre_grasp, grasp, lift, deposit one at a time via the arm node's pick service/topics.
- PASS: arm reaches each pose without hitting the frame, gripper closes on a can and the can stays held.
- Safety: `dry_run: true` (default) only logs the planned waypoints; set `dry_run: false` to move. Leaving and returning to stow goes via `pose_hover`; poses outside `joint_min/max` are refused; on a timeout or error the arm stows. Set `pick_requires_target: false` to test `/arm/pick` without the detector.
- Common failure: wrong port or permission denied (add user to `dialout`); a pose that collides, lower `max_speed` and re-tune `pose_hover`.

## Arm and camera on the bench (before mounting)

- Set up: arm and camera clamped to the bench, cans on the same surface. Hand on the arm power.
- Fill in the `rig:` group in `robot.yaml`, measured from the ARM BASE (not base_link): `camera_x_m` (ahead, negative = behind), `camera_y_m` (left), `camera_height_m` (lens above the surface), `camera_pitch_deg` (down), `arm_base_height_m` (0 if on the same table), then `camera_pose_measured: true`. Also `arm.port` and `detector.model_path`/`camera_source`.
- Camera pose by calibration instead of a tape measure on the camera: with `rig.launch.py` running, `ros2 run trash_vision calibrate_handeye`. Put one can at a spot measured from the ARM BASE (x forward, y left, metres), type `x y`, Enter; repeat for 6+ spots spread near/far and left/right over the pick zone; empty line to finish. It prints the error per point, the fitted yaw, and the `rig:` lines to paste (plus `detector:` lines for the robot using `arm.ik_mount_x/y`). Samples are saved to `~/curiosity_trials/handeye_*.json` (`--load` re-fits them). If it warns about yaw, turn the camera straight and re-run (the detector has no yaw). Then `ros2 run trash_vision arm_touch_test` (needs `arm.dry_run: false`): the arm hovers above each detected can, type the miss in mm; mean within 15 mm is GOOD.
- Run: `ros2 launch trash_vision rig.launch.py` (detector and arm only, with the rig pose; the arm gets IK on and its mount at the frame origin), then in a second terminal `ros2 run trash_vision rig_pick --dry-run` to see plans, then `ros2 run trash_vision rig_pick`: each detection prints the target in arm-base metres and the joint targets; Enter picks, deposits and stows, `s` skips, `q` quits. Attempts go to `~/curiosity_trials/rig_*.jsonl`, `ros2 run trash_vision trial_summary` reads them.
- The arm still obeys `arm.dry_run` (default true: nothing moves). Set `dry_run: false` only after the dry-run plans look right.
- PASS: printed x/y match a tape measure from the arm base within about 3 cm; the arm grasps the can and deposits it.
- Common failure: `detector_frame_mismatch` (detector not started by `rig.launch.py`); `outside pick zone` (`rig.zone_*`); `target not reachable` (can too far or `ik_grasp_height`/`arm_base_height_m` wrong); grasp misses by a constant offset (`ik_joint_sign`/`ik_joint_offset` not calibrated).

## Grasp test runner (bench tooling, dry run first)

- What it is: `ros2 run trash_vision grasp_runner <command>` runs grasp trials and writes `trials.jsonl` in the shared format ([GRASP_LOG_FORMAT.md](GRASP_LOG_FORMAT.md)), one JSON object per command on stdout, so a person or an AI agent can drive it. Commands: `status`, `move_to X Y Z`, `open`, `close`, `stow`, `photo`, `batch <plan.json>`. Coordinates are metres in the arm base frame of the format document (x forward, y left, z up from the arm base; the table is at z = -`arm_base_height_m`).
- DRY RUN BY DEFAULT: nothing is imported or opened (no LeRobot, no serial port, no camera). `batch` in dry run plans every trial, checks every limit and writes `dry_run` lines. Do this first for every plan: `ros2 run trash_vision grasp_runner batch docs/grasp_plans/pick_reset.json`.
- Plans (one example per type in `docs/grasp_plans/`, at most 20 trials, a longer plan is refused): `reach_map`, `object_fit`, `grip_hold`, `repeatability`, `pick_reset` (sets the object down at the next spot and picks it from there), `aim_error` (0, 5, 10, 20, 30 mm off on purpose). `max_attempts` (1-3) retries a missed or slipped trial under the same `trial_id`; the summary gives first-try and with-retries success apart. `reach_map`, `object_fit` and `repeatability` measure only (no lift), they log `success: false` with a note and are not counted as picks.
- Going live needs ALL of: `grasp_runner.live_unlocked: true` in `robot.yaml` (only Bryan or Christopher set it, an agent or script never does), `--backend lerobot --live`, and `MOVE THE ARM` typed at a terminal. It also refuses while any of these are unset: `arm_base_height_m`, `workspace_x_min_m`, `workspace_x_max_m`, `workspace_y_abs_max_m`, `workspace_z_max_m`, `load_stop`, `temp_stop_c`, `camera_source` (TODO: Bryan to measure; the dry run uses labelled placeholders). Not before Bryan and Christopher agree a time for physical tests.
- Limits that plans and commands cannot change: joint limits, workspace box above the table, speed (20 deg/s), gripper torque (50 percent at most), load and temperature stops, move timeout, camera-lost stop, stop file and Ctrl-C. Any stop ends with one slow stow (gripper command kept) and the batch ends. To stop from another terminal: `touch <stop_file>` (`grasp_runner.stop_file`, default `<output_dir>/STOP`; delete it before the next run). Each live command that moves also stows before it disconnects (disconnecting releases the servos).
- What it records: `trials.jsonl`, a per-sample CSV per attempt (commanded and measured joints, load, temperature, voltage where the servo reports them) and photos before and after each attempt in `output_dir` (default `~/curiosity_trials/grasp`). The rise in a lift is the commanded lift while the grip read as held, not a measured object height. Check a file with `python3 src/trash_vision/trash_vision/grasp_log.py <trials.jsonl>`.
- Common failure: `unset: ...` (fill the values), `outside workspace` (move the point or fix the box), `not reachable by the arm` (closer than x 0.31 m at the table), `the servos do not report load and temperature` (check the LeRobot register names in `LeRobotArm`).

## 7. IMU and GPS

- Wire: BNO055 on I2C (GPIO2/3), GPS on a UART (GPIO14/15) or USB. Keep sonar/motor pins off those GPIOs.
- Fill in: `gps_imu.gps_port`, `gps_imu.imu_model` (`bno055`), `imu_i2c_bus`, `imu_i2c_addr`.
- Run: `i2cdetect -y 1`, `ros2 run trash_vision hardware_check imu_gps`, `ros2 launch trash_vision bringup_imu_gps.launch.py`, `ros2 topic echo /imu/data` and `ros2 topic echo /gps/fix`.
- PASS: `[PASS] imu_gps`; IMU orientation changes when you rotate the robot; GPS fix outdoors.
- Common failure: address not in `i2cdetect` (wiring or address); no GPS fix indoors (take it outside).

## 8. Behavior, disabled

- Run: `ros2 launch trash_vision bringup.launch.py` (wheels off the ground), `ros2 topic echo /behavior/state`.
- PASS: all nodes start, no crash, robot does not move, state is published.
- Common failure: a node idles with a warning naming the unset parameter: fill it in, or start without it (`use_arm:=false`).

## 9. Behavior, enabled

- Run: `ros2 launch trash_vision bringup.launch.py enable_behavior:=true`, wheels off the ground first, then on the floor in an open area with a can and a hand on the power.
- PASS: SEARCH spins slowly, APPROACH turns to the can and drives to it, PICK/DEPOSIT/STOW cycle, a hand in front of a front sensor stops or turns the robot, Ctrl-C stops the motors.
- Common failure: spins away from the can (camera x sign or `invert_*`); never reaches PICK (blind approach: check `behavior/state` shows BLIND, odometry is running, and the failure reason in the trial log, e.g. `blind_no_odometry`; without the blind approach, re-run `calibrate_pick_zone` only if the camera sees the pick zone).

## 10. Before field trials

- Run: `ros2 run trash_vision preflight robot` (or `rig`) from the repo folder. It prints NOT READY while `robot.yaml` values are unset, safety rows in `docs/HARDWARE_TESTS.md` are not PASS, or a sonar or the camera does not report.
- Log trials with `ros2 run trash_vision record_trial`, then `ros2 run trash_vision analyze_trials --out report` for pickup rate with confidence intervals, time per item and failure reasons. Method text for the report is in [REPORT_METHODS.md](REPORT_METHODS.md).
- Auto-start on boot (optional, only after step 9 passes): `sudo deploy/install.sh`; remove with `sudo deploy/uninstall.sh`. Units start with the behavior disabled; see `docs/QUICKSTART.md`.
- PASS: `preflight robot` prints READY.
- Common failure: a safety row still blank in `docs/HARDWARE_TESTS.md`; run its test on the robot and record it with `tools/record_result.py`.
