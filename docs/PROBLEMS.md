# Open problems and decisions needed

One list, worst first. Updated Dec 30, 2026. When one is solved, move it to [CHANGELOG.md](CHANGELOG.md).
Background for the numbers: [AUDIT.md](AUDIT.md).

## Decisions needed

| # | Question | Who | Why it matters |
|---|---|---|---|
| Q1 | Research question, success criterion, surfaces and lighting for the trials | Bryan, Christopher | Field trials are planned from Dec 30 and these are still empty |
| Q3 | Merge PR #87 (Christopher's grasp planner)? | Christopher | It passes its tests; nothing on the robot uses it yet |
| Q4 | A licence for this public repository | Bryan, Christopher | Without one nobody may reuse it, and it contains other people's parts |
| Q5 | How to describe AI help in the LACSEF report | Bryan, Christopher | AI agents wrote much of the code. Check the fair's rules |

Decided Dec 25: Docker on the Pi (D1), Christopher's motor code for the arm (D2), wheels on the Pico (D3).

## Blocks the robot

| # | Problem | Next step |
|---|---|---|
| P1 | The Pi has 2.9 GB free; the ROS image needs about 6 | Bigger SD card, 64 GB or more |
| P2 | The front sonars may see litter as an obstacle; then the robot gives up before every pick (simulation: 0 of 8 instead of 8 of 8) | Two-minute test in `HARDWARE_TESTS.md` before the mounts are final |
| P3 | The 9-dot joint calibration passed on Dec 30 for `so101_pickup` (worst 9.5 mm). The robot's own arm node does not have it yet and still refuses the real arm | Carry the joint zeros over to the arm node and check them |
| P4 | The camera is calibrated on the desk only (Dec 30, about 60 degrees down, worst 4.0 mm), and it was bumped twice since. On the robot it must be done again. At the planned 35 degrees it cannot see where the arm grabs | Firmer mount, then `so101_pickup/docs/CAMERA_AIM.md` |
| P5 | Arm poses `carry`, `deposit` and the grab come from August, before the arm was recalibrated (joint zeros moved by up to 5 degrees). `deposit` reaches behind the arm | Check slowly with nobody in reach, or teach them again |
| P6 | None of the wheel hardware values are set, and the Pico has never run the firmware | `BRINGUP.md` steps 2 to 4 |

## Makes it worse

| # | Problem | Next step |
|---|---|---|
| P7 | The grab works on 37 of 150 items in simulation (25 percent). By item, best to worst: ball 12 of 21, upright can 10 of 22, cup 8 of 21, bottle 4 of 21, lying can 3 of 22, crushed can and wrapper 0. The wrist does not turn to match the item | Research item: turn the wrist. Meanwhile test with balls, cups and upright cans |
| P8 | The detector is sure about some things that are not litter (light switch 0.92, cables) | Training pictures without litter |
| P9 | The navigation benchmark collects 45 percent in 10 minutes; the goal is 80 | Research M-items |
| P10 | The Pi reported undervoltage and throttling | 5 V 5 A supply, cooler |
| P11 | Jaw friction, jaw opening and bag drop are not measured | Three hand tests in `HARDWARE_TESTS.md`, no power needed |
| P14 | Nothing starts on boot when ROS runs in Docker | After the first field test |
| P18 | Items landed 4 to 8 cm beside the drop point on Dec 30, and 2 to 6 cm too near the base. The sideways part is now corrected by 4 cm (`held_offset_m`, from one low drop); the other part is not explained | Let go at 1.5 cm, not 4. Measure 5 drops, then set `held_offset_m` |
| P19 | The detector takes the placement sheet and pale patches on the table for litter, with up to 0.93 confidence | `pick` now ignores boxes over 16 cm wide both ways (the sheet). Pale patches remain: dark clean surface; training pictures without litter (P8) |
| P20 | The moving jaw lets the ball squirt out when the aim is 1 to 1.5 cm off (2 misses on Dec 30) | Jaw change request in `PI_SESSION.md`; first a taped-on pad and the opening measured |
| P21 | Camera and arm disagree by about 1.2 cm forward since the AprilTag calibration; the arm still has the old sheet's | `aim_session.py arm --redo` on the tag sheet. Until then add 1.2 cm by hand |
| P22 | A jaw stopped far from closed counts as a grip: 53.5 deg on Dec 30 was called a candidate success and was a miss | Add an upper limit to the grip check, from more runs with known items |
| P15 | `master` is far behind `dev`, and no branch is protected | Promote after a hardware test |

## Useful, easy to miss

- **`robot-curiosity/arm-sim`** has Bryan's tested arm code from August: hand-taught poses (`SO101/poses.json`), the working
  sequence (`SO101/macros.json`: grab, close, mid, drop, open, home) and that calibration. The new grab follows that sequence.
- Pico pin GP0 counts as "not set" in `robot.yaml`; use GP1 to GP22 and GP26 to GP28.
