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

## First session aimed by the detector, Dec 30

Both calibrations passed, then four powered picks of a paper ball about 3.8 cm tall, with a person at the 12 V switch.
Log: `docs/real_logs/2026-12-30-desk.jsonl`. Claude ran the commands; Christopher moved the ball and the limp arm.

| Calibration | Result on the held-back spots |
|---|---|
| Camera, 9 spots | RMS 3.3 mm, worst 4.0 mm, `validated=True` |
| Arm, 9 spots | RMS 8.1 mm, worst 9.5 mm, PASS (limit 15). Before the fit the tips were about 45 mm off, mostly the elbow (149 ticks, 13 deg) |

| Pick | Aim | What happened |
|---|---|---|
| 1 | Fixed point, read from the camera beforehand | Slipped out. Default heights, ball against a worn patch on the table |
| 2 | Detector, live | Moved from right to left. Gone from its spot after the lift |
| 3 | Detector box, worn patches left out | Moved from right to left, 1.5 times faster |
| 4 | Same, placed on a chosen point | Moved, came to rest 4.7 cm from that point |

**The ball was moved in 3 of 4 tries, but none counts as a success under our rule:** nobody measured the 10 cm rise or the 2 s hold.
Four tries are far too few for a rate. Next time film it, or keep photos with times.

**Settings that worked** (picks 2 to 4): `object_height_m` 0.038 (measured) and `grasp_height_offset_m` -0.010, so the tips go to about 0.9 cm above
the table. They were used from a copy through `SO101_CONFIG`; `settings.toml` is unchanged. Pick 1 also differed in place and
background, so this does not prove the height was the cause.

**What we learned**

- **The printed sheet is seen as litter** (0.60 to 0.76), and so are pale worn patches on the table (up to 0.93). With the ball on the sheet the
  selector drops the ball as a part of the sheet, so `aim_session.py camera` refused spot 5. Spots 5 to 9 were saved from the ball's own box
  instead. Mark the spots on a dark table and take the sheet away.
- **A bumped camera can be corrected.** It moved 5 to 10 px twice. Matching the wood grain before and after (200 to 600 points, 0.7 px)
  gave the shift, and the 9 points were moved by it and fitted again. That helper is not in the repo. Fix the camera more firmly.
- **Lean:** the spots must be touched with clearly different leans. Close to the base, only leaning the fingers back towards it is easy.
- **Speed:** at 45 deg/s (30 is the default) the joints lagged 9.5 to 10.0 deg; the arm stops at 12. Do not go faster without a new look at that limit.
- **The ball lands to the right of the drop point and too near the base:** by 8 to 10 cm sideways from 4 cm up, by 3.7 cm from 1.5 cm up. The
  drop point is sent to the fixed jaw, not to the ball. That explains part of it; the opening jaw may drag the ball too.
- **Jaw gap:** 1.7 deg when the ball slipped out, 4.8 to 6.9 deg when it was carried. The program called two of those three "empty" (limit 6).

**Next:** film 10 or more picks for a real rate, and correct the drop point for the jaw.

## Second session, Dec 30 afternoon: AprilTag calibration, and a jaw change request

The camera was calibrated again from the AprilTag sheet (10 tags, worst 2.2 mm). The arm still used its calibration from the old sheet.
Log: `docs/real_logs/2026-12-30-desk-afternoon.jsonl`. Not filmed; rise and hold were not measured, so nothing here is a scored success.

| Time | Run by | Aim added forward | Jaw gap | Seen |
|---|---|---|---|---|
| 14:12 | Claude | 0 | 1.8 deg | Missed. Ball pushed 1.9 cm away from the base and 3.0 cm left |
| 14:15 | Claude | 2.7 cm | 1.7 deg | Missed. Ball pushed 1.6 cm towards the base and 3.3 cm left. Reach stretched to 26 cm |
| 14:17 | Claude | 1.2 cm | 10.2 deg | Moved from right to left, about 1 cm from the drop point |
| 14:18 | Claude | 1.2 cm | 11.8 deg | Put back, about 1 cm from the drop point |
| 14:20 | Christopher | 1.2 cm | 10.2 deg | Gripped by the jaw reading; what was seen was not written down |
| 14:23 | Christopher | 1.2 cm | 8.1 deg | Lifted and deposited |
| 14:27 | Christopher | 1.2 cm | 16.2 deg | Lifted and deposited |
| 14:28 | Christopher | 1.2 cm | 8.3 deg | Lifted and deposited |
| 14:29 | Christopher | 1.2 cm | 1.8 deg | Missed |
| 14:30 | Christopher | 1.2 cm | **53.5 deg** | **Missed, but the program called it a candidate success** |
| 14:32 | Christopher | 1.2 cm | 1.8 deg | Missed |

With 1.2 cm added: 6 of 9 gripped. Christopher asks to ignore the three misses at the end. The item in those seven runs was not recorded, and a
roll of tape was on the table at the end. They stay in the table and the log, but do not quote a success rate from this session.

- **The 1.2 cm is a stopgap**, chosen between two misses. The proper fix is `aim_session.py arm --redo` on the tag sheet.
- **The drop fix works:** about 1 cm off in the two measured drops, against 4 to 10 cm in the morning.
- **A large gap is not a grip either.** At 53.5 deg the jaw stopped far from closed and nothing was carried. The grip check had no upper limit; it now has one (`max_grip_gap_deg`).
- **Settings:** as in the morning (14:12 at 45 deg/s, the rest at 30), and `jaw_offset_m` 0.042 from 14:18 on, because at 0.045 the fixed jaw would have left the workspace box.

### Request: a fork-shaped moving jaw

Christopher asks for this: **the moving jaw becomes a fork with two prongs, and the fixed jaw passes between them** as it closes. The fixed jaw stays as it is.

```
seen from the tips          open                 closed

  moving jaw (fork)     ||        ||          ||        ||
                                              ||  [##]  ||
  fixed jaw                  [##]
```

The missed picks are not part of the case for it (Christopher: ignore them; the item was not recorded). What it should bring, not tested: an item is
held at three places instead of two, so it should turn and slide less, and thin items can be gripped because the jaws can close past each other.

Not in the request, but the design has to settle these (Claude's notes):

| Point | Why |
|---|---|
| Gap between the prongs = width of the fixed jaw at its widest overlapping part, plus play on both sides | Not measured, and no 3D model of the jaws is in this repository. Suggested start: 2 mm of play per side |
| How far the prongs go past the fixed jaw, with a hard stop | They swing down as they close and may end lower than the fixed tip, which is only 0.9 cm above the table |
| Prongs stiff enough not to spread or twist | A prong that bends inwards rubs on the fixed jaw or jams |
| Same servo horn, opening at least as wide as now | The ball is 5 to 6 cm wide by the camera; the opening is about 9 cm (seen Dec 24, not measured) |

**Measure first, 12 V off:** width and thickness of the fixed jaw from the tip to where the prongs would reach, the opening at the tips, and the height of
both tips when open and closed.

**After fitting it:** move it by hand through its whole range before any power. Then set the gripper's closed position and limits again, and
`stall_gap_deg`, `max_grip_gap_deg`, `jaw_offset_m` and `held_offset_m`: "closed" is no longer jaw against jaw, so the old empty reading (about 1.7 deg) does not hold. Then
film 10 picks each with the old and the new jaw, same ball, same places.

This reopens the Dec 24 decision to wait with a redesign until pads are tested (`DECISIONS.md`). Bryan and Christopher decide.

## Best use of the first two hours

Level 0 steps 1-4 (30 min), level 1 steps 1-5 (45 min), level 2 steps 1 and 4 (30 min). That gives the numbers both sims
are missing: reach, jaw opening, real holding, arm accuracy, and how well the detector sees real litter.
