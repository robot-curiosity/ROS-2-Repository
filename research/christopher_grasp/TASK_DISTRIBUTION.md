# Task distribution and final evaluation protocol

Verified from the running job's manifest and the source used to launch it on
2026-12-06. Existing worker PID 44476 and supervisor PID 46960 continue; no
training restart, resume, reward change or distribution change was requested.
Hardware deployment remains disabled. Training and evaluation have no robot
transport; shadow mode only reads/writes local files and never transmits actions.

## Object reset distribution

Positions below are **object-center coordinates**, in the fixed simulator base
frame, meters, with Z up and table top Z=0.

| Quantity | Distribution / value |
|---|---|
| X | independent Uniform(0.246, 0.254) m |
| Y | independent Uniform(-0.004, +0.004) m |
| Z before settling | fixed 0.0122 m |
| Z after settling | supported center nominally 0.012 m; actual contact settling determines the per-episode reference height |
| Shape / dimensions | one cube, fixed 0.024 x 0.024 x 0.024 m |
| Mass | fixed 0.025 kg |
| Initial orientation | fixed identity quaternion, axis-aligned |
| Initial velocity | zero, followed by gravity/contact settling |

NumPy uniform uses an upper-exclusive interval. The sampled center spans only
an **8 mm x 8 mm square**, centered at [0.25, 0] m. This is a narrow pickup task
at one location, not broad-workspace grasping. Gravity is allowed to act for
100 physics steps (0.2 s) before the episode starts; supported reference height
is then read from the physical object. The cube can move/rotate through contact
during the episode; those outcomes are not additional reset randomization.

## Other parameters and randomization

Only the object's initial X/Y are randomized by the task. There is **no domain
randomization** of shape, size, mass, initial orientation, table, gravity, contact
friction, restitution/contact solver parameters, robot inertias, actuator gains,
torque limits, latency, camera pose, lighting or observation noise.

- Table: fixed box centered at [0.25, 0, -0.025] m, full dimensions
  [0.70, 0.70, 0.05] m, tabletop Z=0; friction [1, 0.005, 0.0001].
- Cube/finger proxies: friction [1.2, 0.005, 0.0001], condim 4,
  contact solref [0.006, 1]. These are assumptions, not measured hardware properties.
- Gravity: [0, 0, -9.81] m/s^2. Physics timestep 0.002 s;
  policy step 0.02 s, horizon at most 300 steps / 6 s.
- Arm starts from the same IK initialization targeting [0.25, 0, 0.10] m;
  gripper starts at 0.8 rad; joint velocities start at zero before settling.
- Orientation control uses the same downward approach and roll constraint.
- Policy target bounds X=[0.13,0.34], Y=[-0.10,0.10], Z=[0.01,0.23] m
  are controller bounds, **not** the object reset/test distribution.
- Evaluation uses deterministic network actions. SAC exploration during training
  and the random-policy action sampler do not broaden the object distribution.
- Exact object position/velocity and contact state are simulator-privileged
  observations, with no injected sensor noise. No camera perception evaluation.

## Fresh final seeds

Final object-reset seeds **20000-20099** remain reserved and uninspected.
An artifact-only audit found no episode results using those seeds and no final
evaluation directory. The audit did not instantiate an environment, generate
those object positions, run those episodes or inspect their outcomes.

Development checkpoint selection uses validation seeds 10000-10009. Earlier pilot
and intermediate held-out testing used 30000-30099, which must not be presented
as fresh final results. Demonstrations used training seeds 0-19.

At completion, freeze the validation-selected saved policy first, then evaluate
procedural, random and learned policies on the same 100 new 20000-series seeds.
Generate fresh baseline trials for this set; do not reuse the inspected
30000-series baseline rows. Do not use final outcomes to tune rewards, alter the
distribution or select another checkpoint. Report actual episode counts and
matched completed seeds if a deadline interrupts evaluation.

The existing worker already schedules this seed range, so no restart or live
training-code change is needed. The run-specific audit/configuration record is
`runs/overnight/evaluation_protocol.json`. Final results support only this narrow
in-distribution simulation task; broader randomization and hardware transfer
remain untested.
