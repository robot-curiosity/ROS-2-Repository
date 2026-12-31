# Change log

What changed on `dev` and why it matters, newest first. Small fixes are only in the git history. `#n` is the pull request.
Decisions are in [DECISIONS.md](DECISIONS.md), open problems in [PROBLEMS.md](PROBLEMS.md).

## Dec 30, 2026

- **New, simulated only: the arm may stand higher than the litter** (books, the robot's shelf). `aim_session.py surface` measures the height and the
  sheet's place by touching 5 printed spots; camera, target, limits and drop point follow. Without it nothing changes. Steps: `CAMERA_AIM.md`, 3b.
- **New: the fork jaw with a lip** (`so101_pickup/cad/`, Bryan's choice), one setting to switch (`[jaw] fitted`), and a physics simulation of the whole pickup with the
  raised arm and each jaw (`so101_pickup/sim/`). The real arm refuses a jaw whose values are not measured.
- Items lower than 1.8 cm: `pick` now keeps the jaw tip at 9 mm instead of going lower or refusing.
- **First pickups aimed by the detector on the real arm.** Camera and arm calibration passed on the desk, and the arm moved a paper ball in
  3 of 4 tries. Not scored as successes, because rise and hold were not measured. See [PI_SESSION.md](PI_SESSION.md); new problems P16 to P19.
- **Fixed: the jaws closed again right after letting go** (P17), when the grip was "stalled".
- **Changed: the item, not the fixed jaw, goes to the drop point** (P18). The jaw lets go 4 cm beside it, less at the edge of the reach.
- **Fixed: a dry run no longer fails because the real item is still on the table** (P16).
- The grip counts as holding something from 2.5 degrees of jaw gap, not 6, and the squeeze is its own setting (`squeeze_deg`, 5). From six
  tries with a paper ball, so a hint; the camera still decides. None of these four has run on the real arm.
- **Fixed: `so101_pickup` put the fixed jaw on top of the item.** Its reference point is the tip of the fixed jaw, and that was sent to
  the item's centre. It now goes 45 mm beside it (`jaw_offset_m`), as the `arm` node and `arm_aim.py` already do. Simulated only.
- **Fixed: it lost its squeeze before lifting** (P13). It now keeps commanding 3 degrees tighter than where the jaw stopped.
- **Fixed: it dropped items it was holding.** A nearly closed jaw counted as "nothing", and it opened. On Dec 24 the real arm held the
  paper ball at 2.7 percent and read 1.6 empty, so the jaw cannot tell. It now lifts first and lets the camera decide.
- **Fixed: it could refuse items in reach.** It planned with the model's wrist limit, not this arm's. With limits 3.5 degrees tighter,
  0 of 4 test spots could be planned; now 3 or 4 of 4.
- **Fixed: after a miss it could not back out.** With a few degrees of sag the way up was refused 14 of 14 times; now 0 of 28.
- It only aims at items in reach and not at the drop point, joins a bottle and its cap into one item, and checks again after the typed
  "yes" that neither the item nor the limp arm has moved. A dry run that does not finish now ends with an error code.
- `settle_tolerance_deg` 4 to 6: on Dec 24 the shoulder rested 4.2 degrees off, which would have stopped the run.
- The gesture page is reachable from the Pi only when it runs live (P12). All of this is tested in simulation only.
- **Fixed: the robot's detector stayed blind after the camera stream broke**, and died if the camera started later than it did. It now
  connects again by itself. It also joins a bottle and its cap into one item.
- Camera uploads to the map server are off by default (`mapping_enabled`, Q2). Set it to `true` in `robot.yaml` to use the mapping.
- New: `so101_pickup/scripts/aim_session.py`, camera and arm calibration by pressing Enter at 9 spots each, then the pickup.
- New, simulated only: `aim_session.py tags`. A sheet with AprilTags and the outline of the arm base replaces the camera's 9 spots, and
  `pick` looks at it again before every pickup, so a moved camera needs no new calibration. Reads faint prints too.
- `pick` no longer takes the printed sheet for litter: boxes wider than 16 cm both ways are ignored (P19). It lets go at 1.5 cm, not 4.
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
