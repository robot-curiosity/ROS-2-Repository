# Curiosity

Autonomous litter-collection robot (LACSEF/ISEF 2026): Raspberry Pi 5, ROS 2
Jazzy, SO101 arm, YOLOv8 detection, 8 HC-SR04 sonars, GPS/IMU, 12 V drive motors.

Branches: `master` is code tested on the real robot, `dev` is where new work lands.
Clone `dev` to try new work, `master` for the tested version.

## Quick start on the Pi

The project's Pi runs Debian 13, which has no ROS 2 Jazzy packages, so ROS runs in Docker (decided Dec 25). The image
is built and tested by GitHub on an ARM machine; **it has not run on the Pi yet**. It needs about 6 GB free, and the
Pi had 2.9 GB on Dec 25, so put in the bigger SD card (64 GB or more) first.

    git clone -b dev https://github.com/robot-curiosity/ROS-2-Repository.git
    cd ROS-2-Repository
    docker/run.sh ros2 launch trash_vision sim.launch.py     # no hardware needed; the first time builds the image
    docker/run.sh ros2 run trash_vision hardware_check

Put `docker/run.sh` in front of every `ros2 ...` command in these docs. `docker/run.sh` alone opens a shell. Run it as the
user `christopherg`, who is in the `docker` group. Edits to `robot.yaml` count at the next start; nothing to rebuild.

- Camera: the container reads the stream at `detector.camera_source`. Start it outside the container:
  `rpicam-vid -t 0 -n --width 1280 --height 720 --framerate 15 --codec mjpeg --autofocus-mode manual --lens-position 1.0 --listen -o tcp://127.0.0.1:8888`.
  For a run without anyone watching, put it in a loop: `while true; do rpicam-vid ...; sleep 1; done`. The detector connects again by itself.
  (The focus is fixed at 1 m so the calibration stays valid.) Only one program can use the camera, so stop Christopher's vision page first.
- Arm: set `arm.so101_pickup_dir: "/repo/so101_pickup"`. Christopher's calibration is mounted read-only.
- Starting on boot (`deploy/`) is for a Pi with ROS installed directly, not for Docker.

Pins and hardware values are not set yet, so every node idles with a warning until you fill in `config/robot.yaml`.

## Without Docker (Ubuntu 24.04 only)

1. Install ROS 2 Jazzy (see https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html), then:

       sudo apt update
       sudo apt install ros-jazzy-ros-base python3-colcon-common-extensions \
           python3-rosdep python3-pip python3-pytest

2. Python dependencies (apt for the GPIO and serial parts, pip for the rest):

       sudo apt install python3-gpiozero python3-lgpio python3-serial python3-yaml \
           python3-opencv python3-requests python3-numpy python3-smbus2
       pip install --break-system-packages ultralytics lerobot

   `ultralytics` (YOLOv8), `lerobot` (SO101 arm) and `smbus2` (IMU) have no rosdep
   key; versions are not confirmed on the robot (TODO: Bryan to confirm).

3. Clone and build:

       mkdir -p ~/curiosity_ws/src && cd ~/curiosity_ws/src
       git clone -b dev https://github.com/robot-curiosity/ROS-2-Repository.git
       cd ~/curiosity_ws
       source /opt/ros/jazzy/setup.bash
       colcon build --packages-select trash_vision
       source install/setup.bash

   Add the two `source` lines to `~/.bashrc` if you want them in every shell.

4. Check the setup (reads `src/trash_vision/config/robot.yaml`):

       ros2 run trash_vision hardware_check

   Unfilled subsystems print `[SKIP]`; a wrong or duplicate pin prints `[FAIL]`.
   Check one part with `ros2 run trash_vision hardware_check sonar`
   (also `drive`, `arm`, `camera`, `imu_gps`).

5. Try it without hardware:

       ros2 launch trash_vision sim.launch.py

After editing `robot.yaml`, run `colcon build --packages-select trash_vision` and
`source install/setup.bash` again.

## Where to find things

- `docs/QUICKSTART.md`: one page with the command for every task.
- [`docs/PROBLEMS.md`](docs/PROBLEMS.md): open problems and decisions needed. [`docs/CHANGELOG.md`](docs/CHANGELOG.md): what changed.
  [`docs/AUDIT.md`](docs/AUDIT.md): the full check of Dec 25.
- `docs/BRINGUP.md`: the order to bring the robot up, step by step. Start here.
- `src/trash_vision/config/robot.yaml`: the only file with hardware values (pins, ports, dimensions).
- Calibration tools (each prints a line to paste into `robot.yaml`):
  `calibrate_encoders`, `calibrate_drive`, `calibrate_pick_zone`, `calibrate_camera`,
  `sonar_test`. Run with `ros2 run trash_vision <name>`.
- Launch files: `bringup.launch.py` (everything), `bringup_drive`, `bringup_sonar`,
  `bringup_arm`, `bringup_camera`, `bringup_imu_gps`, and `sim.launch.py`.
  Use `ros2 launch trash_vision <file>`.
- `ros2 run trash_vision tune_wheels` (wheels off the ground): speed step per side,
  rise/overshoot/settling, CSV and SVG plot, suggested gains (not verified) after a
  run with `kp: 0.0`, `ki: 0.0`. Also `tools/tune_wheels.py`.
- `ros2 run trash_vision record_trial`: ros2 bag recording, parameters, trial log and
  Enter-key marks into `~/curiosity_runs/<date>_runNN` (needs `sudo apt install
  ros-jazzy-rosbag2-storage-mcap` if MCAP is missing). Then `analyze_run <folder>`
  (stopping distance, sonar delay, loop rates, dropped frames) and `replay_run <folder>`
  (feeds the data back through the behavior logic; `--at`, `--set name=value`).
- `ros2 run trash_vision trial_summary`: pickup rate from trial logs; plan in `docs/TRIAL_PLAN.md`.
- `ros2 run trash_vision dashboard`: live web page (sonars, wheels, state, detections, safety stops) on port 8080 of the Pi; read-only unless started with `--allow-write` (no password, trusted networks only).
- `python3 tools/sweep_sim.py` (or `ros2 run trash_vision sweep_sim`): tries behavior settings
  in the pure-Python sim and ranks them (`--param name=v1,v2` grid or `--random N`; a few
  minutes on a PC). Sim-only suggestions that need confirmation on the real robot.
- `python3 tools/status.py`: hardware test progress and unset config values, from the repo only.
- `docs/HARDWARE_TESTS.md`: tests to run on the robot and their results.
- `tools/record_result.py`: `next` shows the next untested row; `pass <n> "note"` or
  `fail <n> "note"` records it (commit and push the file so the agent sees it).
- Nodes (started by the launch files; `ros2 run trash_vision <name>` to run one alone):
  `detector`, `ultrasonic`, `drive`, `pico_bridge`, `arm`, `gps_imu`, `behavior`, `sim`.
- `ros2 run trash_vision bench <sonar|drive|arm|camera|all>`: test one part directly from `robot.yaml`.
- Arm and camera on the bench: `rig.launch.py`, then `rig_pick` (detect, plan, pick),
  `calibrate_handeye` (fits the camera pose from cans at known spots) and `arm_touch_test`
  (hover over each can and type the miss). Steps in `docs/BRINGUP.md`.
- Grasp trials on the bench: `grasp_runner` (dry run by default; going live needs Bryan's or Christopher's
  unlock in `robot.yaml`). Example plans in `docs/grasp_plans/`, format in `docs/GRASP_LOG_FORMAT.md`.
- Detector data: `capture_dataset` saves labelled-later frames with metadata (no upload);
  `eval_detector` scores a model on a labelled folder. Retraining: `docs/train_detector.md`.
- `ros2 run trash_vision preflight [rig|robot]`: go/no-go check before a pick or a drive
  (config set, safety rows in `docs/HARDWARE_TESTS.md` PASS, sonars and camera live).
- `ros2 run trash_vision analyze_trials` (or `python3 tools/analyze_trials.py`): pickup rate with
  95 % intervals, time per item, failure reasons, tables and SVG plots. Method text for the
  report: `docs/REPORT_METHODS.md`.
- Auto-start on the Pi: `sudo deploy/install.sh` / `sudo deploy/uninstall.sh` (see `docs/QUICKSTART.md`).
- `docs/TEST_LOG.md`: one line per agent run of what was tested.
- `docs/PIN_BUDGET.md`, `docs/BOM.md`, `docs/PICO_PROTOCOL.md`, `docs/DECISIONS.md`, `docs/TODO.md`.
- [`docs/TEAM_STATUS.md`](docs/TEAM_STATUS.md): who does what, and the latest results with how far to trust them
- [`docs/PI_SESSION.md`](docs/PI_SESSION.md): what to test on the Pi with the camera and arm on the desk, and the safety rules
- [`docs/ROBOT_GEOMETRY.md`](docs/ROBOT_GEOMETRY.md): frames, wheel size, arm and camera positions; wins over older documents
- [`docs/GRASP_LOG_FORMAT.md`](docs/GRASP_LOG_FORMAT.md): grasp trial log format shared by both sims and the real arm
- [`docs/SIM_MATCHING.md`](docs/SIM_MATCHING.md): assumptions of both grasp sims next to real measurements

## Tests on a PC

    sudo apt install python3-pytest
    PYTHONPATH=src/trash_vision python3 -m pytest src/trash_vision/test \
        -k "not flake8 and not pep257 and not copyright"
