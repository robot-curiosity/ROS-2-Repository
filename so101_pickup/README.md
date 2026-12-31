# SO-101 perception and pickup tools (Raspberry Pi 5)

Vision, calibration, arm and measuring tools developed on the Pi for the Curiosity robot. They run on their own, outside ROS 2.
How they fit the robot stack in `src/trash_vision`: [integration audit](docs/INTEGRATION.md).

## Status (2026-12-23)
| | |
|---|---|
| Arm | Picked up a paper ball once along a hand-taught path, without using the camera (2026-12-06) |
| Live trash detection | Works in the browser preview; reports presence only |
| Locating a 24 mm cube to 1 mm / 5° | Software done, tested on rendered images only |
| Camera-guided pickup | **Not demonstrated** |

**The servo port is locked and all physical gates are off as shipped.** Read [Safety](#safety) first.

## Architecture
```
camera -> YOLO (NCNN) -> stable selection -> cube refinement -> 1-5 frame average -> curiosity.cube.v1 message
                                                                                  -> 256x256 mask burst
gesture service / planner -> hardware lock -> physical gates -> operator approval -> servo bus
```
| Path | Contents |
|---|---|
| `../VISION_INTERFACE.md`, `../MASK_INTERFACE.md` | contracts with the arm planner; do not edit |
| `so101_pickup/` | library: perception, calibration, scheduling, planning, safety lock |
| `vision/` | OpenCV and YOLO parts, run in a container |
| `scripts/`, `tests/`, `config/` | command-line tools, tests, settings |
| `benchmarks/` | benchmark results (JSON) |
| `upstream/` | SO-101 model from TheRobotStudio/SO-ARM100 (Apache-2.0), without meshes |

Details: [architecture](docs/ARCHITECTURE.md), [benchmarks](docs/BENCHMARKS.md),
[precision](docs/PRECISION.md), [camera mount checklist](docs/SATURDAY_CHECKLIST.md),
[handoff and history](HANDOFF.md).

## Installation
Developed on Raspberry Pi OS (64-bit, Python 3.13) with an IMX708 camera.

    git clone -b christopher/pi-perception https://github.com/robot-curiosity/ROS-2-Repository.git
    python3 -m venv ~/robot-arm/.venv
    ~/robot-arm/.venv/bin/pip install numpy pyserial pytest

The scripts expect the environment at that path. Camera tools use the system Python with `picamera2` and Pillow, and `rpicam-apps`.

Not in this repository, and needed for detection and the `vision/` tools:
- a Docker image `cleaning-robot-ros2:latest` with ultralytics, ncnn and OpenCV in `/opt/vision-venv`;
- the model weights (a YOLO11n NCNN export, one class `trash`).

**Paths are fixed to `/home/christopherg/...`** in `config/settings.toml`, `hardware_lock.py`, `vision/detector_service.py` and the
start/stop scripts. Change them on another machine.

## Usage
From this folder, with `PY=~/robot-arm/.venv/bin/python`. None of these touch the arm.

    scripts/run_tests.sh                                      # all tests, about 30 s, no hardware
    $PY scripts/gesture_service.py                            # simulated arm and web page on port 8091
    $PY scripts/pickup.py --target 18 3 --deposit 12 -10 4    # dry run
    python3 scripts/observe_camera.py                         # take one photo, print its path
    scripts/start_camera.sh; scripts/start_vision.sh          # live detection preview on port 8090
    scripts/in_vision_container.sh check_burst.py             # five-frame chain on rendered cubes
    $PY scripts/table_calibration.py --help                   # calibration and error analysis

The preview pages have no login. Use them only on a trusted network.

## Safety
- The servo port opens only with two operator keys: a setting in `config/settings.toml` and a short-lived unlock file outside
  the repository. Neither is included. Moving the arm also needs four `[physical]` gates; the live gesture service also
  asks for approval of every run.
- The lock covers this project's code only. Other software can still open the port. Only cutting the 12 V supply is certain.
- Never commit an unlock file or a setting that opens the lock or a gate.

## Limitations
- No real accuracy has been measured, for the detector or for localization. Published figures are speed, or rendered images.
- The cube finder needs a surface that contrasts with the cube. Masks have not been tried on irregular trash.
- Five-frame averaging is not connected to the live camera, and gave no gain on rendered images.
- Messages and masks were checked offline against the planner code, on rendered cubes only. There is no transport or clock sync yet.
- Several offsets between camera, arm and robot frames are still open; see the integration audit.
- Calibration belongs to one arm and one camera mount, so it is not included.
