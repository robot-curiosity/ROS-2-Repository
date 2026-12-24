# Team status and split of work

Updated Dec 24, 2026. Short on purpose: who is doing what, and which numbers can be trusted.

**No physical autonomous pickup has been done yet.** The arm stays locked until Bryan and
Christopher agree on a time.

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

## Who does what

| Task | Who | State |
|---|---|---|
| Jaw friction (can tilt test), bag drop test, jaw opening | Bryan and Christopher, by hand | open, rows in `HARDWARE_TESTS.md` |
| Push the CAD study script and logs to a branch | Christopher | open |
| Merge PR #87 (planner) and #88 (camera code) | Christopher | both pass CI |
| Camera calibration, Saturday Dec 26 | Christopher | planned |
| Detector failure photos, list below | Christopher | started |
| Benchmark with correct contacts, friction sweep, both planners on real litter sizes | Bryan's agent (M0-M4) | queued |
| Shelf height tolerance, drop into the bag, collisions by part | Bryan's agent (M6, M7) | queued |
| Reinforcement learning | nobody | paused until the sims match measurements |
| Gripper redesign | nobody | paused until rubber or TPU pads are tested |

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
