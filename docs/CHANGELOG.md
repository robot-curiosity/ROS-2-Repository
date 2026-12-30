# Change log

What changed on `dev` and why it matters, newest first. Small fixes are only in the git history. `#n` is the pull request.
Decisions are in [DECISIONS.md](DECISIONS.md), open problems in [PROBLEMS.md](PROBLEMS.md).

## Dec 30, 2026

- **Fixed: `so101_pickup` put the fixed jaw on top of the item.** Its reference point is the tip of the fixed jaw, and that was sent to
  the item's centre. It now goes 45 mm beside it (`jaw_offset_m`), as the `arm` node and `arm_aim.py` already do. Simulated only.
- **Fixed: it lost its squeeze before lifting** (P13). It now keeps commanding 3 degrees tighter than where the jaw stopped.
- New: `so101_pickup/scripts/aim_session.py`, camera and arm calibration by pressing Enter at 9 spots each, then the pickup.
- New: [CAMERA_AIM.md](../so101_pickup/docs/CAMERA_AIM.md), the short way from fitted camera to a pickup the detector aims, with a
  printable placement sheet.

## Dec 25, 2026

- **Fixed: the `behavior` node could not run under ROS** since it was written on Nov 13. It overwrote `_clients`, a name ROS uses itself.
  Hundreds of tests passed because they run the logic without ROS. CI now starts the real nodes and waits for a simulated pickup.
- **ROS runs in Docker on the Pi** (`docker/run.sh`, decision D1). The image is built and started on an ARM machine by GitHub.
  Not run on the Pi yet: it needs the bigger SD card.
- **The Pico runs the wheels** (#120, D3). `bench`, `calibrate_encoders`, `calibrate_drive` and `hardware_check` work through it.
- **Wheels stop on a dead encoder** (#120). One second without counts in the driven direction stops both sides.
- **The robot uses Christopher's motor code for the arm** (#119, D2), with a new way of grabbing: jaws open going down, item
  between the jaws, contact means "close here", then hold it up in front. In simulation 0 of 150 became 37 of 150.
- **The arm can be stopped by software** (#119): service `arm/stop`, also when behavior is turned off. It holds and keeps its grip.
- Two LeRobot problems fixed (#119): the import path had changed, and disconnecting switched the motors off, dropping the arm.
- Christopher's camera, calibration and motor code merged (#88). Its tests and those of `arm_session.py` now run in CI.
- Full audit (#118, [AUDIT.md](AUDIT.md)). Fixed: empty frames were not counted in the "3 of 5 frames" rule, and targets ignored the
  age of the picture (5 to 7 cm error while driving).
- `blind_pick_x` 0.40 to 0.48 m, `reach_tolerance` 4 to 6 degrees, `grasp_min_gap` 5 to 2.2 percent (#119).

## Dec 24, 2026

- **First real pickup**: paper ball 1 of 1, crushed bottle 0 of 1. Lessons in [PI_SESSION.md](PI_SESSION.md), log in `real_logs/` (#117).
- `arm_session.py`: slow arm control over SSH with a person at the 12 V switch (#100 to #108).
- Detector measured on real litter: finds 95 to 99.8 percent, but also fires on a light switch and cables (#104).
- Shelf stays at 200.5 mm (#95). One geometry sheet, 90 mm wheels, arm base 0.267 m ahead (#90, #92).

## Before Dec 24

See `git log` and the dated rows in [DECISIONS.md](DECISIONS.md) and [TEST_LOG.md](TEST_LOG.md).
