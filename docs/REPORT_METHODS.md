# Methods: software architecture (draft for the project report)

Draft written from the repository, not from trial results. Every result
number is a placeholder: "TODO: Bryan, from real trials". Hardware values that
have not been measured on the robot are marked as such. Edit freely.

## 1. System overview

Curiosity is a ground robot that finds litter, drives to it, picks it up with
a 6-joint arm and drops it in an on-board bag. The computer is a Raspberry
Pi 5 running ROS 2 Jazzy. The software is one ROS 2 Python package
(`trash_vision`); every decision rule is written as plain Python in a
`*_logic.py` module with no ROS imports, and a thin node wraps each module.
This keeps the rules testable on a laptop without a robot (about 600 unit
tests run in CI on every change).

| Part | Hardware | Node (`ros2 run trash_vision ...`) | Output |
|---|---|---|---|
| Vision | camera, YOLOv8 (NCNN) | `detector` | `/vision/target` (JSON in `std_msgs/String`) |
| Distance sensing | 8 HC-SR04 sonars: 2 front, 2 rear, 2 left, 2 right | `ultrasonic` | `/ultrasonic/<name>` |
| Drive | 12 V JGB37-520 encoder motors, skid steer | `drive` (or `pico_bridge`) | `/odom` |
| Arm | SO101 | `arm` | services `/arm/pick`, `/arm/deposit`, `/arm/stow` |
| Position | GPS and IMU | `gps_imu` | `/gps/fix`, `/imu/data` |
| Decisions | none | `behavior` | `/cmd_vel`, `/behavior/state` |

## 2. Perception

**Detection.** A YOLOv8 model (NCNN export, fine-tuned on litter images,
TODO: Bryan, dataset size and training details) runs on the newest camera
frame at a limited rate (`process_rate_hz`, default 10 Hz). A reader thread
always holds the most recent frame so the detector never works on stale
images.

**Filtering.** A target is reported only after it has been seen in 3 of the
last 5 frames, which removes one-frame false positives. Boxes inside
configured ignore regions (the robot's own bag hoop and arm) are dropped. If
several targets remain, the nearest is chosen, then the most confident.

**Ground-plane projection.** The bottom centre of the box is the point where
the litter touches the floor. With the camera pose (height, downward pitch,
field of view) a pinhole model turns that pixel into a floor position
`base_x`, `base_y` in metres in the robot frame. The pose used so far is from
the CAD model, not measured on the robot (`config/robot.yaml`, `detector:`);
`calibrate_camera` and `calibrate_handeye` fit it from cans placed at known
positions.

**Dataset and evaluation.** `capture_dataset` saves frames with metadata
(surface, lighting, litter type, distance). `eval_detector` scores a model on
labelled images and reports precision, recall and F1 per class and the
confidence threshold that maximizes F1. Detection results: TODO: Bryan, from
real trials.

## 3. Obstacle sensing

HC-SR04 modules hear each other's pings, so the 8 sonars are fired one at a
time with a settle gap. Each front sensor is fired six times as often as each other sensor (the
`front_priority` order). A median filter over the last 3 readings removes
single spikes. Each ping is classified: no echo within range means no
obstacle and is reported at maximum range; a sensor whose echo never rises or
is stuck high is counted as faulty and, after 3 consecutive faults, is
reported as 0.0 m (blocked), so a broken wire stops the robot instead of
hiding an obstacle. A reading that is not refreshed in time is treated as
blocked.

## 4. Behaviour

`behavior` is a finite state machine running at 10 Hz:

SEARCH -> APPROACH -> PICK -> DEPOSIT -> STOW -> SEARCH, with RECOVER entered
after repeated pick failures or when boxed in.

- **SEARCH** drives a lawnmower pattern of parallel rows from wheel odometry
  over a rectangular area (row spacing from the camera field of view and
  detection range), or spins in place if odometry is not wanted.
- **APPROACH** steers with a proportional controller on the normalized
  horizontal error of the target, slows near obstacles and gives up on a
  target after a timeout or when it is lost.
- **PICK** starts when the target is inside the pick zone (a band on the
  floor in front of the arm); it calls the arm and waits for the result.
- **DEPOSIT** and **STOW** drop the item over the bag and return the arm to
  its folded pose.
- **RECOVER** backs up (only if the rear sonars report free space) and
  resumes searching.

Side sonars stop in-place turns from swinging a corner into a wall.

## 5. Motion control

`drive` converts `/cmd_vel` (skid-steer kinematics) to per-wheel speeds,
closes a speed loop with quadrature encoder feedback and publishes `/odom`
from the wheel ticks. Wheel radius and track width are working values from
the CAD model (not measured); `calibrate_encoders` and `calibrate_drive`
measure them. A second implementation runs the wheel loop on a Raspberry Pi
Pico (`pico_bridge`), selectable by a launch argument; the Pi `drive` node
remains the default.

## 6. Arm control

The `arm` node drives the SO101 through LeRobot. Picks use closed-form
inverse kinematics from the floor point to joint targets, through a raised
hover waypoint so the first move from the stowed pose never sweeps through
the bag hoop or camera mast. Safety rules: joint limits from the SO-101 URDF,
speed and acceleration limits, a per-move timeout, a refused target outside
the pick zone, stow on any error, and a `dry_run` mode that logs the planned
joint targets without moving.

## 7. Safety

A separate safety stage sits between `behavior` and the motors and cannot be
bypassed by the behavior code:

- speed and acceleration limits on every command;
- a hard stop when a front sonar reads below the hard-stop distance (reverse
  and turning stay possible so the robot can back away);
- required front sonars: if either has never reported or has gone stale, the
  robot does not move;
- zero velocity if `behavior` stops updating, and when behavior is disabled;
- the robot starts disabled, and a preflight check (`preflight`) refuses to
  say READY until the config is filled in and the safety-critical hardware
  tests have PASS in `docs/HARDWARE_TESTS.md`.

Measured stopping distance: TODO: Bryan, from real trials.

## 8. Test and validation method

**Software.** Pure-Python logic is covered by pytest in CI (build, errors-only
flake8, tests in a ROS 2 Jazzy container). A noisy 2-D simulator
(`sim_mission`, `sweep_sim`) runs the real behavior code on synthetic litter
to compare settings; simulator results are never reported as robot results
and `analyze_trials` ignores them by default.

**Hardware.** Anything that needs the robot is a row in
`docs/HARDWARE_TESTS.md` with exact steps and a PASS/FAIL result.

**Field trials.** Each pickup attempt is logged by `behavior` as one JSON
line (litter type, surface, lighting, start and end time, whether the robot
reached the item, whether the arm held it, whether it ended up in the bag,
and a failure reason). Surface and lighting are set before each run with the
`trial_surface` and `trial_lighting` parameters. An attempt counts as a
success only if the item is deposited in the bag.
`ros2 run trash_vision analyze_trials` computes:

- pickup rate = successes / attempts, by litter type, surface and lighting;
- the Wilson score 95 percent confidence interval for each rate (chosen over
  the normal approximation because it behaves for small samples and rates
  near 0 or 1);
- time per collected item (attempt start to deposit, successful attempts);
- counts of each failure reason.

Trial protocol (number of items, litter types, surfaces, lighting, start
positions): TODO: Bryan.

## 9. Results

| Measure | Result |
|---|---|
| Pickup rate, all trials | TODO: Bryan, from real trials |
| Pickup rate by litter type | TODO: Bryan, from real trials |
| Pickup rate by surface | TODO: Bryan, from real trials |
| Pickup rate by lighting | TODO: Bryan, from real trials |
| Time per item | TODO: Bryan, from real trials |
| Main failure reasons | TODO: Bryan, from real trials |
| Detector precision / recall | TODO: Bryan, from real trials |
| Stopping distance | TODO: Bryan, from real trials |

Paste `trial_report/report.md` and the charts from `analyze_trials` here once
real trials exist.

## 10. Limitations

- Camera pose, wheel radius, track width and sonar positions come from CAD,
  not from measurements, until the calibration tools have been run.
- Sonars see only what is in the beam; thin or soft objects may be missed.
- The ground projection assumes flat floor; slopes and grass height add
  error.
- Cloud vision exists in the code but is off; all reported detection is
  on-device.
