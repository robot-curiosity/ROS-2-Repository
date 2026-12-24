# Curiosity tabletop grasp research

Run from research/christopher_grasp in a separate environment. No ROS or
hardware is needed. See [simulation matching](../../docs/SIM_MATCHING.md)
before comparing scores. The 139/150 first tries and 144/150 cumulative
pickups used a level table and the original lift and contact rule.

## Planner entry point for M4

Only NumPy and OpenCV are needed for this call.

    from phase3.runtime import decide
    history = []
    result = decide([mask], history)
    if result is not None:
        grasp, memory = result
        print(grasp.point, grasp.yaw, grasp.width)

Supply a rectified 256 by 256 uint8 array containing 0 and 1. Pass a burst
newest first for centroid fusion. After a detected failure append memory
to history and reobserve the same object. Clear history for a new object.
None means no proposal. Width is in mm and yaw is the closing axis in
degrees from +X toward +Y modulo 180. X=(107+column)/1000 and
Y=(row-128)/1000 in arm-base metres. The 0.012 m Z is a tabletop reference.
Do not send it as a floor target. At the intended mount, a floor-relative
height h in metres maps to arm Z = h - 0.2155. Recheck IK and clearance.

See [masks](MASK_INTERFACE.md) and [vision](VISION_INTERFACE.md).
[shared_log.py](shared_log.py) loads the repository's
[validator](../../src/trash_vision/trash_vision/grasp_log.py) directly.
For aligned axes arm_xyz subtracts the mount translation in metres.
For rotated frames apply the inverse rotation after subtraction.
Use attempt_line with an independently judged 100 mm lift and 2 s hold,
one trial ID across attempts numbered from 1, and None for unavailable
optional measurements. Unknown verdicts are rejected. counts separates
first_try, with_retries and additional recovered trials. See
[examples](tests/test_shared_log.py) and the [schema](../../docs/GRASP_LOG_FORMAT.md).
Historical results cannot be converted to shared passes.

## Installation and reproduction

Windows PowerShell with Git and Python 3.12, from a fresh checkout.
Setup downloads dependencies and the pinned SO-101 model.

    python -m venv .venv
    ./setup.ps1
    $env:PYTHONPATH = (Resolve-Path ../../src/trash_vision).Path
    .venv/Scripts/python.exe -m pytest -q tests/test_shared_log.py tests/test_phase3.py tests/test_phase2.py tests/test_goals.py ../../src/trash_vision/test/test_grasp_log.py

Optional historical Phase 3 evaluation using fresh output paths

    .venv/Scripts/python.exe -m phase3.integrated runs/new-final
    New-Item -ItemType Directory runs/new-results
    .venv/Scripts/python.exe -m phase3.final_metrics runs/new-final runs/new-results

* [Phase 1](GOAL_REPORT.md) covers goal feedback and wrist alignment.
* [Phase 2](PHASE2_REPORT.md) covers uncertainty, shapes and bandits.
* [Phase 3](PHASE3_REPORT.md) covers mask planning and recovery.

Compact evidence lives under docs. Full run directories, model weights,
local diagnostic archives and vendor assets are excluded. Historical
checkpoint analyses require those local files. The older training launchers
are unnecessary for planner integration. See the [model license](THIRD_PARTY/SO-ARM100-LICENSE.txt).
