# Working on Christopher's Pi (camera and arm on the desk)

Plan for remote sessions over Tailscale, Dec 24, 2026 onward. It uses Christopher's `so101_pickup`
tools (PR #88), which are what the Pi runs. Our `grasp_runner` needs ROS 2 and LeRobot, so it is not used here yet.
Commands are run from `so101_pickup/` with `PY=~/robot-arm/.venv/bin/python`.

## Rules

- **An AI agent never creates or edits the keys:** `servo_bus_enabled` and the `[physical]` gates in
  `config/settings.toml`, or `servo_bus_unlock.json`. A person writes them, for that session only (4 hours at most),
  and types every live confirmation. An agent never types a confirmation for them.
- Level 2 and 3 need a person next to the arm with a hand near the 12 V switch.
- Do not stop the dashboard or change files on the Pi without Christopher's OK. Work in a separate folder.
- Stop on any fault, a servo above 55 C, undervoltage, or a tracking error. Do not retry on its own.

## Two Claudes, one Pi

Christopher's Claude works on the Pi and is in charge of it. Bryan's Claude only sends commands over SSH: nothing of
it is installed or left running there.

- **One at a time on the arm and on heavy jobs.** Before using the servo port, stopping the camera or timing the
  detector, check `~/PI_IN_USE.txt`. If it names someone else, stop and ask. Otherwise write who, what and until when, and
  delete it afterwards. An entry past its end time is void only after a person confirms it.
- Bryan's Claude works only in `~/bryan-bench/`, on its own copy of the code. It reads Christopher's files but does not
  change them, and does not restart his services.
- Christopher's Claude does not change `~/bryan-bench/` while the file names Bryan.
- Results go to the repo, so both sides see the same numbers.

## Level 0: no arm (12 V off). Can run remotely

1. Health: `vcgencmd get_throttled`, `vcgencmd measure_temp`, `df -h`, `uptime`.
2. Save anything not pushed yet: code, logs, photos, the CAD study if it is there.
3. Real litter in view, one type at a time (can, bottle, cup, paper ball, wrapper): confidence and misses, near and far.
4. Photos: `python3 scripts/capture_dataset.py --session NAME --notes "..."`. Include the arm in many
   poses with NO litter, since the detector fires on the arm.
5. Label with `scripts/annotate.py`, score with `scripts/evaluate_detector.py`.
6. Speed: `scripts/measure_capture_latency.py`, `scripts/bench_models.py` (leave the Pi alone while it runs).

## Level 1: read the servos, move the arm BY HAND (12 V on, torque off, servo lock opened by a person)

1. `$PY scripts/servo_dump.py`, `$PY scripts/arm_tool.py status`: limits, load, temperature, voltage, faults.
2. `$PY scripts/joint_probe.py`: directions and zero of every joint.
3. `$PY scripts/arm_tool.py gripper-cal`: closed and open jaw values. Measure the opening in mm as well.
4. `$PY scripts/verify_fk.py collect`, then `report`: how far the computed tip is from tape marks. At least 10 points.
5. **Reach at the real height:** stand the arm base 200.5 mm above the surface the litter is on (arm on a clamped box, or
   litter on a lower stool). Hand-guide the jaws to the nearest and farthest floor points and record with
   `$PY scripts/record_ticks.py OUT.jsonl 120`. Expected from the sim, ahead of the arm base: about 6 to 30 cm.

## Level 2: slow powered moves, person at the switch

Before: base **clamped** to something solid (not standing on a book), clear space all round, cables tied back, supply
clear of undervoltage. The arm falls when torque is released: support it first.

1. `$PY scripts/arm_tool.py gripper-test --execute`.
2. Teach a path by hand and replay one stage at a time with `scripts/teach_path.py` (this is how the paper ball
   was picked up on Dec 6).
3. Repeatability: 20 returns to one mark, measure the miss each time.
4. Grip hold: can, bottle, cup held 10 s at the gripper limit in `settings.toml`. Bare jaws, then rubber or TPU pads.

## Level 3: picking litter, person at the switch, batches of 20

1. Taught or tape-measured target (`pickup.py --target`), one lying can. The camera is not calibrated yet, so do not use
   it for aiming before the mount is fitted and calibrated.
2. Same target, moved 5, 10 and 20 mm off on purpose: how much aim error does the real grip forgive?
3. Other objects. Then bare jaws against pads, same positions.
4. After the mount and calibration: the same with the camera choosing the target.

The workspace limits in `settings.toml` are for litter level with the arm base (z at least 5 mm, x 12 to 28 cm). For the
real shelf height the operator has to change them on purpose, after the reach check above.

Log every attempt in `docs/GRASP_LOG_FORMAT.md`, failures too, and check the file with `grasp_log.py`.

## Best use of the first two hours

Level 0 steps 1-4 (30 min), level 1 steps 1-5 (45 min), level 2 steps 1 and 4 (30 min). That gives the numbers both sims
are missing: reach, jaw opening, real holding, arm accuracy, and how well the detector sees real litter.
