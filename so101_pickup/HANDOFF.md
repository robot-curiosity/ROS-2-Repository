# HANDOFF: SO-101 pickup (Pi 5)

_Last updated 2026-12-23. Branch `christopher/pi-perception`, based on `dev`._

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
| **Next step: fitting and calibrating the camera** | `docs/SATURDAY_CHECKLIST.md` |
| Contracts from the arm developer (do not edit) | `../VISION_INTERFACE.md`, `../MASK_INTERFACE.md` |

**Commands**
- `scripts/run_tests.sh`: all tests, about 30 s, no hardware
- `python3 scripts/observe_camera.py [--note TEXT]`: take one photo and print its path, for people and coding agents;
  `--list` shows earlier ones. Images can show the room: keep them on this Pi.
- `scripts/in_vision_container.sh check_burst.py`: rendered cubes through the whole five-frame chain
- `~/robot-arm/.venv/bin/python scripts/gesture_service.py`: simulation, needs no arm; `--sim-pose FILE` sets the start pose

**Known so far:** the software chain works on rendered cubes and against our own mocks. Its messages and masks also
work with the published planner code (PR #87), offline. Real localization and detector accuracy are unmeasured.
**Blockers:** the mount; labelled images; OpenCV on the host or a frame hand-over to the container for live bursts;
the open points in `docs/INTEGRATION.md`; transport and clock sync with the arm computer.
**Backups:** `~/robot-backups/` (taken before and after this work).

## Earlier work and what is not in this branch
On 2026-12-06 the arm picked up a paper ball once along a hand-taught path, replayed without the camera. The operator watched and
filmed it. No vision-guided grasp has been shown.

The Pi keeps the full history on its local branch `so101-pickup-demo`: the 2026-12-06 log with this arm's servo readings and
taught positions, the original commits, the SO-101 meshes, and `run_sequence.sh`, left out because it answers the operator
prompt by itself. Calibration files, camera images, logs and model weights are in `~/so101-data` and `~/cleaning-robot`.
