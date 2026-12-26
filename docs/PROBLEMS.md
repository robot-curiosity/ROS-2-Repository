# Open problems and decisions needed

One list, worst first. Updated Dec 25, 2026. When one is solved, move it to [CHANGELOG.md](CHANGELOG.md).
Background for the numbers: [AUDIT.md](AUDIT.md).

## Decisions needed

| # | Question | Who | Why it matters |
|---|---|---|---|
| Q1 | Research question, success criterion, surfaces and lighting for the trials | Bryan, Christopher | Field trials are planned from Dec 30 and these are still empty |
| Q2 | Should camera frames be uploaded to `192.168.0.102:5000` every 2 s (`mapping_enabled`)? It is on by default and not encrypted | Bryan | Privacy, and the address is wrong on any other network. Recommendation: off |
| Q3 | Merge PR #87 (Christopher's grasp planner)? | Christopher | It passes its tests; nothing on the robot uses it yet |
| Q4 | A licence for this public repository | Bryan, Christopher | Without one nobody may reuse it, and it contains other people's parts |
| Q5 | How to describe AI help in the LACSEF report | Bryan, Christopher | AI agents wrote much of the code. Check the fair's rules |

Decided Dec 25: Docker on the Pi (D1), Christopher's motor code for the arm (D2), wheels on the Pico (D3).

## Blocks the robot

| # | Problem | Next step |
|---|---|---|
| P1 | The Pi has 2.9 GB free; the ROS image needs about 6 | Bigger SD card, 64 GB or more |
| P2 | The front sonars may see litter as an obstacle; then the robot gives up before every pick (simulation: 0 of 8 instead of 8 of 8) | Two-minute test in `HARDWARE_TESTS.md` before the mounts are final |
| P3 | Joint calibration is not validated, so the robot's arm node refuses the real arm | `verify_fk.py`, 9 dots |
| P4 | Camera pose is not measured, so the robot's own detector has never aimed a pickup | Christopher's calibration, then `calibrate_camera` |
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
| P12 | Christopher's gesture page listens on every network without a login and can approve a waiting arm move | Bind it to 127.0.0.1 |
| P13 | His pickup program keeps the measured jaw position after closing, which loses the squeeze (the `arm` node keeps the closed command) | Fix in `so101_pickup` |
| P14 | Nothing starts on boot when ROS runs in Docker | After the first field test |
| P15 | `master` is far behind `dev`, and no branch is protected | Promote after a hardware test |

## Useful, easy to miss

- **`robot-curiosity/arm-sim`** has Bryan's tested arm code from August: hand-taught poses (`SO101/poses.json`), the working
  sequence (`SO101/macros.json`: grab, close, mid, drop, open, home) and that calibration. The new grab follows that sequence.
- Pico pin GP0 counts as "not set" in `robot.yaml`; use GP1 to GP22 and GP26 to GP28.
