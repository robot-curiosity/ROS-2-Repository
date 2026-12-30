# Team status and split of work

Updated Dec 25, 2026. Short on purpose: who is doing what, and which numbers can be trusted.

**Decided Dec 25:** ROS in Docker, Christopher's motor code for the arm, wheels on the Pico. Open problems: [PROBLEMS.md](PROBLEMS.md).
Changes: [CHANGELOG.md](CHANGELOG.md).

**First pickup aimed from photos: Dec 24.** Claude aimed the real arm by reading photos: paper ball 1 of 1, crushed bottle 0 of 1. **First pickups
aimed by the detector: Dec 30**, on the desk: a paper ball moved in 3 of 4 tries, not scored (rise and hold not measured). Lessons and next steps: `PI_SESSION.md`. Every
powered move still needs a person at the switch.

## CAD study (reported by Christopher, Dec 24; code and logs not in the repo yet)

Run on the STEP assembly with all 394 solids. 180 pickup-to-bag requests at a 200.5 mm shelf.

| Stage | Result |
|---|---|
| Complete collision-free route found | 129 of 180 |
| Object held in the dynamic simulation | 129 of those 129 |
| Ended inside the collection area | 96 of 129 (53 percent of all 180) |
| Passed the strict collision check | 5 of 129 |

| Shelf height | Routes |
|---|---|
| 175.5 mm or lower | 0 of 180 |
| **200.5 mm** | **129 of 180** |
| 225.5 mm | 108 of 180 |

Smallest sampled payload clearance: 17.55 mm.

**Decision: keep the shelf at 200.5 mm** (where it already sits with the 90 mm wheels).

Read these with care:

- "All held" depends on jaw friction, which nobody has measured. In our sim a lying can was
  never held at 0.4 or below (`research/notes/2026-12-23-contact-stiffness.md` on `research`).
  Christopher's Phase 3 sim used 0.55, 0.85 and 1.2; whether this study did too is not known.
- Routes fall from 129 to 0 somewhere between 200.5 and 175.5 mm. A shelf a little low may lose many.
- The bag liner was missing from the model, and the CAD bag is a solid placeholder. That may explain
  both the misses and the strict failures.
- Not known yet: object sizes used, where the 51 failed routes were, which parts touched.

## Measured on the Pi (dashboard, Dec 23, 10:09 PM)

One screenshot, camera on the desk, no calibration, no litter obviously in view.

| Quantity | Value |
|---|---|
| Camera result delay, capture to result | 257 ms (inference 147 ms) |
| Detections per second | 4 (set limit) |
| View, picture size | 66 x 41 degrees (approximate), 1280 x 720 |
| Processor, temperature, memory | 41 percent, 65.5 C, 2.7 of 8.1 GB |
| Free disk | 3.9 of 30.3 GB |
| Since start-up | **undervoltage, throttled, soft temperature limit** (none active at that moment) |
| False detections | 3: arm 27 percent, controller board 32 percent, cord or plastic by the book 54 percent |

At 0.40 m/s the robot moves about 10 cm in 257 ms, so it has to stop before it measures a target. The 54 percent false
detection is above the 45 percent limit in `settings.toml`, so raising the limit a little is not a full fix: ignore the
arm area and train on pictures without litter.

## Detector on real litter (Dec 24, 10:46 to 11:22 AM)

Christopher held the camera over one wood floor indoors. What was in view was checked by eye on photos taken every 8 s;
6749 results were scored. His dashboard log and a separate recording gave the same numbers.

| In view | Results | Found at 45 percent or more | Median confidence |
|---|---|---|---|
| Can, upright and lying | 955 | 99.8 % | 0.93 |
| Crushed can | 786 | 98.6 % | 0.93 |
| Paper ball | 723 | 98.3 % | 0.92 |
| Water bottle | 757 | 99.2 % | 0.93 |
| Crushed bottle | 755 | 99.5 % | 0.91 |
| Wrapper | 721 | 94.9 % | 0.86 |
| **No litter: light switch** | 560 | **99.5 % false** | 0.92 |
| **No litter: desk cables, two scenes** | 732 | **98.9 % false** | 0.67 to 0.93 |
| No litter: same desk, cables moved | 760 | 0 % | |

- Finding litter is good. Telling it apart from other small objects is not: at a limit of 0.80 it still fires on the switch and
  misses about 9 percent of litter results. No limit separates them, so it needs training pictures WITHOUT litter.
- In about a third of the bottle results the cap or a part was boxed as a second object. Merge boxes that lie inside a
  bigger one before choosing a target.
- Close up, the size filter throws away real litter (all but 4 percent of the close can results in the log).
- With the camera still, the box centre moves about 0.5 pixel. Capture to result: median 232 ms, 95th percentile 324 ms, 4 per second.
- One floor, one room, no sun, no grass, one object at a time. Nothing here says how it does outdoors.

## Who does what

| Task | Who | State |
|---|---|---|
| Jaw friction (can tilt test), bag drop test, jaw opening | Bryan and Christopher, by hand | open, rows in `HARDWARE_TESTS.md` |
| Push the CAD study script and logs to a branch | Christopher | open |
| Merge PR #87 (planner) | Christopher | passes CI. #88 (camera code) was merged Dec 25 |
| Bigger SD card for the Pi (64 GB or more) | Bryan, Christopher | open, needed before ROS can run there |
| Camera calibration, Saturday Dec 26 | Christopher | planned |
| Detector failure photos, list below | Christopher | started |
| Pi power: 5 V 5 A supply, active cooler, free disk space | Christopher | open |
| Bench sessions on the Pi, see `PI_SESSION.md` | Bryan, Christopher, Bryan's Claude over SSH | first one done Dec 24; next: bottle, ball 5 to 10 times, 9 dots |
| Benchmark with correct contacts, friction sweep, both planners on real litter sizes | Bryan's agent (M0-M4) | done, on `research` |
| Shelf height tolerance, drop into the bag, collisions by part | Bryan's agent (M6, M7) | queued |
| Reinforcement learning | nobody | paused until the sims match measurements |
| Gripper redesign | nobody yet | change to the moving jaw requested by Christopher on Dec 30, see `PI_SESSION.md`. Was paused until rubber or TPU pads are tested; Bryan and Christopher decide |

## Detector photo checklist

Use the real camera, at the mount height and angle (0.627 m, 35 degrees down) once it is mounted.

- Sun, shade, late afternoon; grass, concrete, dirt.
- Every litter type, near and far, alone and in groups, partly hidden, crushed.
- The robot's own arm and bag hoop in view.
- Scenes with no litter: leaves, rocks, shoes, shadows.
- Write down surface, light, litter type and distance for each set.
- Set aside about one in five **scenes** (not single frames) for the final test. Never train or tune on them.

## Order for the first real pickup

1. Calibrate the camera. 2. Dry run. 3. One lying can, slow, someone at the arm's power switch.
4. Log it in the shared format. 5. Only then more objects.
