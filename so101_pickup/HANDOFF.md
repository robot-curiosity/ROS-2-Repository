# HANDOFF: SO-101 pickup (Pi 5)

_Last updated 2026-12-24. Branch `christopher/pi-perception`, based on `dev` (local commits, not pushed)._

## 2026-12-24: reliability, false positives, Saturday rehearsal (no servo access, no movement)
**Where:** this branch is checked out in its own worktree, `~/robot-curiosity/pi-perception-wt`; the main checkout
`~/robot-curiosity/ROS-2-Repository` stays on `so101-pickup-demo` (its copies of yesterday's uncommitted files are untouched).
- **Preserved yesterday's work:** dashboard + camera feasibility study committed (`6cafc28`, plus `6e4e3c9`: `dashboard/core.py` had been hidden by the root `core.*` ignore rule); plots/results.json not committed (generated).
- **False positives:** `so101_pickup/detection_filter.py`: confidence, box size, exclusion regions, static robot self-mask,
  calibrated workspace (floor contact point), temporal consistency. No colour rule. Every rejection keeps a reason.
  Settings: `~/so101-data/config/detection_filter.json` (example in `config/`). Methods and the hard-negative workflow:
  `docs/HARD_NEGATIVES.md`. `scripts/hard_negatives.py status|export`; `scripts/evaluate_detector.py --filter` reports
  `true_objects_rejected` (real trash a filter would hide).
- **Dashboard:** confidence slider and rule switches, raw vs filtered (rejected boxes grey with reasons), region and
  workspace overlays, capture timestamp, dataset sample buttons (unlabelled, meta kept separate). See `docs/DASHBOARD.md`.
  Already there and kept: crop/sensor area, view angle, latency, frame age, calibration status.
- **Saturday:** `scripts/calibration_rehearsal.py` runs checklist sections 3-4 on synthetic pictures with known answers
  (Docker only): PASSED 2026-12-24 08:30, p95 0.14 mm / max 0.15 mm on 60 unseen points, 6 mm bump blocked, dashboard
  refuses synthetic calibration by default. New step `table_calibration.py points` joins marker ids with the measured layout.
- **Not done:** regions drawn on the real view (camera unmounted: they would be invalid after Saturday); pose-driven
  self-mask (needs joints + calibration); live false-positive measurement; no images collected.
- **Tests:** 319 of 319 (`scripts/run_tests.sh`).

### Pi health audit (2026-12-24 08:13, read-only)
| Item | Now | Note |
|---|---|---|
| Throttling | `0x0` (nothing now, nothing since boot) | booted ~08:07 today: the dashboard's historical flags were from the previous boot and are now cleared |
| Power | EXT5V 5.13 V; supply reports 5000 mA; `usb_max_current_enable=1` | good now; the cause of earlier undervoltage is unknown |
| Temperature, cooling | 51.6 °C idle; fan 1215 rpm (cooling state 1 of 4) | benchmarks on 2026-12-23 reached 80.1 °C (sustained 180 s); `hot_c` limit is 80 °C |
| CPU | 2.4 GHz, `ondemand` | not capped now |
| Disk | 3.9 GB free of 29 GB (86 %) | the dashboard refuses to save below 1.5 GB |
| Memory | 6.9 of 7.9 GB available | |
| History | journal is volatile (`/var/log/journal` empty): power events are lost at every reboot | to keep them: persistent journal (`sudo mkdir -p /var/log/journal`) or log `vcgencmd get_throttled` periodically |

Cleanup candidates, **nothing deleted, each needs approval:** stopped container `cleaning-robot` (exited 2 weeks ago,
5.33 GB writable layer; inspect with `docker diff` first: it may hold the vision environment), `~/.bun/install/cache`
(844 MB), `~/.cache/uv` (566 MB), `~/.npm/_cacache` + `_npx` (628 MB), `~/.vscode-server-insiders/cli` (1.2 GB, old versions),
`~/.cache/pip` (103 MB), `hello-world` image. `~/.cache/chroma` (167 MB) may belong to a memory tool: leave it.
Next undervoltage check: run sustained inference with the camera and the servo board powered, then `vcgencmd get_throttled`.

## START HERE (2026-12-23): vision and offline tools; no servo access
**Rules in force:** no servo communication, movement, torque changes or physical calibration. Camera is unmounted; mount due 2026-12-26.
**Changed safety state:** the servo port is locked by `hardware_lock.py` (two operator keys) and all four `[physical]` gates are
false. The older commands below that read or move servos are refused until the operator unlocks them.

| Topic | Read |
|---|---|
| How it fits together, interface rules, what is not connected | `docs/ARCHITECTURE.md` |
| Speed, heat, threads, burst timing | `docs/BENCHMARKS.md` |
| Refinement methods, averaging, error analysis | `docs/PRECISION.md` |
| Reference points, open offsets, grasp log, duplicate tools | `docs/INTEGRATION.md` |
| Camera blind spot, other mounts, error budget (simulation only) | `docs/CAMERA_FEASIBILITY.md` |
| Live view in a browser: camera, detections, system state, recording | `docs/DASHBOARD.md` |
| False positives on the arm and wiring: filter rules, hard-negative collection | `docs/HARD_NEGATIVES.md` |
| **Next step: fitting and calibrating the camera** | `docs/SATURDAY_CHECKLIST.md` |
| Contracts from the arm developer (do not edit) | `../VISION_INTERFACE.md`, `../MASK_INTERFACE.md` |

**Commands**
- `scripts/run_tests.sh`: all tests, about 30 s, no hardware
- `python3 scripts/observe_camera.py [--note TEXT]`: take one photo and print its path, for people and coding agents;
  `--list` shows earlier ones. Images can show the room: keep them on this Pi.
- `python3 scripts/dashboard.py`: read-only dashboard on http://localhost:8092 through SSH forwarding (2026-12-23)
- `python3 scripts/calibration_rehearsal.py`: offline Saturday calibration rehearsal, synthetic, about 1 minute (2026-12-24)
- `scripts/in_vision_container.sh check_burst.py`: rendered cubes through the whole five-frame chain
- `~/robot-arm/.venv/bin/python scripts/gesture_service.py`: simulation, needs no arm; `--sim-pose FILE` sets the start pose

**Known so far:** the software chain works on rendered cubes and against our own mocks. Its messages and masks also
work with the published planner code (PR #87), offline. Real localization and detector accuracy are unmeasured.
**Camera study (2026-12-23, simulation only):** the robot's camera sees 0 % of the arm's reach. About 5 mm error needs a second,
close camera and no driving after the last look; one wide camera gets to about 7 mm. Before any mount decision:
1. Check that the stream uses the full sensor. `scripts/start_camera.sh` got a cropped mode on 2026-12-06 (about 36° x 28°, not 66° x 41°).
2. For Bryan: `dev` pairs detections with a later odometry pose (up to 40 mm while driving) and aims at the object's near edge.
3. Decide between a second camera low beside the arm (recommended) and one wide camera, after checking the space on the robot.
**Blockers:** the mount; labelled images; OpenCV on the host or a frame hand-over to the container for live bursts;
the open points in `docs/INTEGRATION.md`; transport and clock sync with the arm computer.
**Backups:** `~/robot-backups/` (taken before and after this work).

## Earlier work and what is not in this branch
On 2026-12-06 the arm picked up a paper ball once along a hand-taught path, replayed without the camera. The operator watched and
filmed it. No vision-guided grasp has been shown.

The Pi keeps the full history on its local branch `so101-pickup-demo`: the 2026-12-06 log with this arm's servo readings and
taught positions, the original commits, the SO-101 meshes, and `run_sequence.sh`, left out because it answers the operator
prompt by itself. Calibration files, camera images, logs and model weights are in `~/so101-data` and `~/cleaning-robot`.
