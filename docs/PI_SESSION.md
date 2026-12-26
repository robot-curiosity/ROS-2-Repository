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

## Letting Bryan's Claude work with the arm by itself (`tools/arm_session.py`)

A person next to the arm starts this. It lends the arm for up to an hour: bounded moves and jaw commands on the Pi only,
behind a one-time code. The person can stop it with Enter, and it needs a fresh `ok` every 10 minutes.

**Setup, by the operator (Christopher):**

1. Base clamped to its book and the table, solid. Litter goes on the table in front of the book. Area clear for 45 cm in front
   and to both sides. Camera propped up the right way, fixed, seeing the jaws and the table in front of the arm.
2. Get the program: `git fetch origin dev && git show origin/dev:tools/arm_session.py > ~/arm_session.py`
3. Practice without the arm: `~/robot-arm/.venv/bin/python ~/arm_session.py --so101 PATH/so101_pickup`, type `ok`, then
   `quit`. The arm does not move in this mode.
4. In `config/settings.toml`, after really checking each one: the four `[physical]` lines and `servo_bus_enabled` to `true`.
   Create the unlock file described in `so101_pickup/hardware_lock.py` with an expiry within the hour or so.
5. 12 V on, hand near the switch: the same command with `--live`. Type the phrase, then `ok`.
6. Send Bryan the session code that it prints. It works only for this run.

A validated calibration is not needed for this (Bryan, Dec 24). Without it every move is limited to 12 deg/s and positions can
be centimetres off, so the arm first stops low over the table and the ball is put right under the jaws. In simulation, with
joint zeros about 6 deg off, the jaws then drift 7 mm (median) to 15 mm (90th percentile) over the last 7.5 cm. Aiming with the
camera still needs the calibration.

**During:** Enter stops and holds. `ok` resumes. `quit` ends. The 12 V switch beats all of them; the arm then drops.
**After:** support the arm, release it, set the settings back to `false` and delete the unlock file.

**How it stops by itself:** a motor that lags (stall) or draws much more current than it did in free air. In a slow move near
or below the base that is normal: it holds, stops pushing and carries on, which is how it finds the table. Anywhere else
it waits for the operator. It also stops at 55 C or on any servo fault. Speed is at most 25 deg/s, 12 deg/s when low, and
sideways moves happen only 6 cm or more above the base. It may reach below the base, so it ignores `z_min_m` in
`settings.toml`; the rest of that box and the torque limits still apply. On Dec 24 the lag limit
tripped twice, both times while lifting from a folded shoulder, not on a real touch.

**What it is used for:** touch known table points with the jaws to link camera pixels to table positions, then grab, look at the photo,
correct and repeat. First a paper ball, then a crushed bottle, then a whole bottle, 20 tries at most before a review.

**First session, Dec 24.** The arm stood on a book, the camera on the desk looked at it from its right side. Both tries are logged in
`docs/real_logs/2026-12-24-desk.jsonl`. Photos are only on the Pi (`/home/bryan/bryan-bench/runs/grab1`): people are in some of them.

| Item | Result |
|---|---|
| Paper ball | **1 of 1.** Rose about 27 cm, more than 10 cm up for 3.7 s on photos, so it meets our rule. It hung by a fold of paper, and fell behind the arm when the jaws opened |
| Crushed bottle, round end past the book | **0 of 1.** The moving jaw pushed that end down and it tipped off |

Claude chose each target by looking at photos and Christopher placed the items. The detector did not aim anything.

**What we learned**

- **Aim:** the reported joint angles were off by about 1.5 (shoulder), 5.5 (elbow) and 4.5 deg (wrist). Corrected, the tips landed within
  about 5 mm. `tools/arm_aim.py` does this. The 9-dot calibration (`verify_fk.py`) replaces it, and the detector needs it.
- **Where to put the item:** its middle 12 to 14 cm in front of the base's front edge, fully on a surface. Nearer than about 10 cm
  the wrist cannot bend enough. A bottle points away from the arm, because the jaws close from its sides.
- **Jaws:** the moving jaw swings down from above as it closes. The gap was about 8 cm at opening 0.54 and 9 cm at 0.68, with its tip 1.5 to
  3 cm higher than the fixed one. Put the fixed tip about 1 cm above the surface.
- **Do not trust "stalled" alone:** the program said nothing was stalled both times, holding the ball (opening 0.03) and empty (0.02).
  Look at a photo.
- **Lifting:** the shoulder is weak folded fully back, so lift with the elbow and wrist first. Carrying only the ball over its
  head it lagged 8 deg (limit 12). Try nothing heavy that way, such as a full bottle.
- **After any stop or contact,** the jaw relaxes to where it is: close again before lifting.
- **Start pose:** the first move is refused if the wrist is turned past about 162 deg. Turn it back by hand.
- **False heat:** two motors each gave one false reading (70 and 74 C). Three in a row are now needed.
- **People:** press Enter before reaching in. Look at a new photo before every move, and wait while a hand is near the jaws.

**Next:** the bottle fully on the book, the ball 5 to 10 more times to get a real rate, then the 9 dots.

**Dropping behind:** `/behind` carries the item over the arm's own head, about 27 cm behind the base. It leaves the usual box in front, so
the person must not stand behind the arm.

For Christopher's own code: `executor.py` sets `_grip_hold` to the MEASURED jaw position after closing, so the squeeze is
mostly lost for the lift. `arm_session.py` keeps commanding a few degrees tighter instead.

## Best use of the first two hours

Level 0 steps 1-4 (30 min), level 1 steps 1-5 (45 min), level 2 steps 1 and 4 (30 min). That gives the numbers both sims
are missing: reach, jaw opening, real holding, arm accuracy, and how well the detector sees real litter.
