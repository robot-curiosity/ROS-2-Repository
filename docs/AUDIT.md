# Repository audit, Dec 25, 2026

Scope: `dev` in full, `research` results, every branch, open pull requests, CI, the git history (secrets), and a read-only look
at the Pi. "Run" means it was reproduced by running code; "read" means found by reading. Nothing here was tested on the robot.

**After the audit (same day):** D1, D2 and D3 are decided. H3, H4, H5 and H6 have a fix in the code, H2 too, and M1 and M6 are done. None of the
fixes has run on the robot. H1 is still open. What is left is kept in [PROBLEMS.md](PROBLEMS.md); the tables below are as found.

**In one paragraph:** the code is tidy and well tested, but the tests check it against a simulator that is kinder than the world. As it
stands the robot would probably collect nothing, for reasons that do not show in CI. Of 83 hardware tests, 0 have a result, and 12
required settings are empty. Field trials are planned from Dec 30.

## High: stops the robot from collecting, or is a safety problem

| # | Finding | How known | What to do |
|---|---|---|---|
| H1 | **The front sonars may see the litter as an obstacle.** The last stretch gives up below 0.25 m, and litter is picked about 0.40 m ahead of `base_link`. The simulator's sonars see only walls. With sonars that also see litter it collects **0 of 8** instead of 8 of 8. Whether it happens depends on their mounting height (roughly: below 10 to 15 cm they see a can) | run | Two-minute test, new row in `HARDWARE_TESTS.md`, before the mounts are final |
| H2 | **A dead encoder makes a wheel run too fast.** Asked for 0.10 m/s with one encoder unplugged, the loop reaches 0.33 m/s; with the sign wrong, full speed. Earlier reviews covered only the wrong sign. Same in the Pico firmware | run | Stop when a driven wheel gives no counts. Waits for D3 |
| H3 | **The robot's own arm code has never grasped anything, even in simulation:** 0 of 1680. It aims the jaw tip at the object's centre with the wrist fixed. The Dec 24 pickup used different software (Christopher's motor code plus `arm_session.py`), aimed beside the object with the wrist turned | research R2, real arm | Decision D2 |
| H4 | **ROS 2 is not on the Pi and the README steps cannot work there.** It runs Debian 13; the steps need Ubuntu 24.04. 2.9 GB of disk is free | read on the Pi | Decision D1 |
| H5 | **The wiring plan does not fit.** 28 GPIO needed, 26 usable | read | Decision D3 |
| H6 | **No software stop for the arm.** Turning behavior off stops the wheels; an arm move already running finishes (up to 26 s). Only the 12 V switch stops it | read | Keep a hand on the switch; add a stop with D2 |

**Missed by this audit, found hours later by the first container test:** the `behavior` node, the robot's main program, crashed as soon as
it ran under real ROS (since Nov 13). The audit trusted the unit tests, which replace ROS. CI now runs the real nodes.

## Fixed in this audit

| # | Bug | Effect |
|---|---|---|
| F1 | Empty camera frames were not counted in the "seen in 3 of 5 frames" check | One-frame false hits, even 20 frames apart, added up to a confirmed target |
| F2 | The target position ignored that the picture is about 0.26 s old | The arm would aim 5 to 7 cm too far while driving at 0.2 m/s. In simulation with a 0.3 s delay and a 2 cm grasp tolerance: 2 of 8 before, 8 of 8 after. Any delay inside the camera stream itself is still not known |
| F3 | Documents: shelf height 0.2155 in the grasp log format (is 0.2005), two options missing from the pin plan, sonar firing rate in the report draft, README says which system it needs | |

## Medium

| # | Finding | How known |
|---|---|---|
| M1 | Two arm limits in `robot.yaml` clash with the real arm. `reach_tolerance` is 4.0 deg, but at rest over its head the shoulder was 4.16 deg off, so that move would time out. `grasp_min_gap` is 5 percent, but it held the paper ball at 2.5 to 3 percent, so the robot would report "nothing in gripper" (empty read 1.6) | real arm |
| M2 | The navigation benchmark collects 45 percent in 10 minutes; the target is 80 | research R1 |
| M3 | The detector is sure about some things that are not litter (light switch 0.92, cables) and has no "no litter" training pictures | Dec 24 |
| M4 | Camera frames are uploaded every 2 s to `http://192.168.0.102:5000` by default, unencrypted, on whatever network the Pi joins | read |
| M5 | Christopher's gesture page (PR #88) listens on every network interface with no login, and its button can approve a live arm move that is waiting. Bind it to 127.0.0.1 | read |
| M6 | The tests of `arm_session.py` and most of `arm_aim.py` never run in CI: they need PR #88. 25 tests are skipped | run |
| M7 | The executor in PR #88 keeps the measured jaw position after closing, which loses the squeeze for the lift | read, matches Dec 24 |
| M8 | `trial_surface`, `trial_lighting`, research question and success criterion are still empty | read |

## Low

- `master` is the default branch and 95 commits behind `dev`, so visitors see the November code.
- No branch is protected: any tool with write access can force-push `master`.
- No licence file, in a public repository that includes third-party parts.
- A 25 MB crash dump (`core.158`) is in the history. Checked: turtlesim only, no keys or passwords.
- Old pull requests #2, #33 and #44 are still open; #2 is replaced by newer code.
- The report draft does not mention that AI agents wrote much of the code. Check what LACSEF wants disclosed.
- CI lints only `src`, not `tools` or `firmware` (both are clean today).

## Good

No secrets in any commit. 752 tests pass. PRs #87, #88, #33 and #3 merge without conflicts. All 13 `main` commands point to real code and no
document link is dead. Every setting in `robot.yaml` is used. The robot dashboard refuses public addresses and is read-only by
default. Research results are labelled as simulation and give intervals.

## Decisions (all three taken Dec 25, as recommended)

| # | Question | Recommendation |
|---|---|---|
| D1 | How does ROS run on the Pi? | Docker (it is already installed), because Christopher's working camera and arm code needs this Debian. Needs a bigger SD card or a cleanup first |
| D2 | Which arm software does the robot use? | Christopher's, since it moved the real arm. Merge PR #88, then make the `arm` node call it, with `arm_aim.py`'s side approach |
| D3 | Wheels on the Pi or the Pico? | Pico: it solves the pins (H5) and lost encoder counts. Then add the dead-encoder stop (H2) |

## Suggested order before Dec 30

1. D1 to D3. 2. Wheels off the ground: motors, encoders, encoder sign. 3. Sonars mounted, then the H1 test. 4. Merge PR #88, camera
calibration, the 9 dots. 5. Bottle and ball tries on the desk. 6. One can on the floor, robot standing still. Only then driving.
If time runs out, a robot that stands still and picks what it sees is a real result; a half-tested driving one is not.
