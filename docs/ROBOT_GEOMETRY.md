# Robot geometry: the one sheet both sims use

Updated Dec 23, 2026. **From CAD, nothing here is measured.** A tape measurement replaces any
value. If another file disagrees with this one, this one wins.

## Frames

- `base_link`: midway between the front and rear axles, on the centreline, **at axle height**.
  x forward, y left, z up.
- `base_footprint`: directly below it on the floor. Same x and y, so z = height above the floor.
- Arm base: origin of the `base` body in the official SO-101 model. The pan axis is 0.0388 m ahead.

`grasp_bench` v1 uses x, y from `base_link` and z from the floor, so it is really in `base_footprint`.

## Values

| Quantity | Value | Source |
|---|---|---|
| Wheel diameter, radius | **90 mm, 0.045 m** | Bryan, Dec 23. Older documents and the V21 CAD say 120 mm |
| Arm base ahead of `base_link` | **0.267 m** | Christopher, from the STEP assembly. `REPO-REVIEW.md` says 0.28 m for "the arm's own base axis", so expect up to 3 cm of doubt until measured |
| Arm base left of `base_link` | 0 m | same |
| Arm shelf top above the floor | **0.2005 m** | CAD 0.2155 m with 120 mm wheels, minus 15 mm |
| Arm shelf size | 0.124 m wide, 0.115 m deep | Christopher, bounding box |
| Camera | x 0.248, y -0.1575 m; 0.582 m above the axle, so **0.627 m above the floor**; 35 degrees down | CAD |
| Wheelbase, track | 0.335 m, 0.481 m | CAD |
| Clearance under the motors | about 25 mm | 40 mm in the CAD, minus 15 mm |

The 15 mm assumes only the wheels change and the axles stay where they are on the frame.

The old arm position of 0.115 m came from the Gazebo drivebase on
`experimental/behaviour-coordinator`, a different robot. It was wrong by about 15 cm.

## What follows from it (simulation and geometry only)

| | Old values | This sheet |
|---|---|---|
| Straight-down reach, tip 3 cm above the floor, ahead of `base_link` | to 0.40 m | 0.325 to 0.57 m |
| Same with the tip at 1.5 cm | not run | 0.34 to 0.555 m |
| Nearest and farthest visible floor | 0.69 to 2.73 m | 0.68 to 2.67 m |
| `grasp_bench` targets in reach (280 tuning cases) | 68 | 262 |
| Of those, lifted and held (`yaw_aligned`) | 2 | 4, all lying cans |
| Top speed with no load (110 rpm motors) | 0.69 m/s | 0.52 m/s |

So the reach problem was mostly our wrong mount position. Gripping full-size litter is still unsolved,
and the camera still cannot see the pick zone.

## Changing the arm height

The CAD brackets clamp to the T-slots of the vertical posts, so the shelf can slide; there are no fixed
hole positions. The CAD notes record why this height was chosen: at 215.5 mm (version V10) the study
found the best balance of collision-free floor picks (603) and drops over the front rail into the bag
(297). Lowering the arm helps floor reach and hurts the drop. An earlier version (V7) had the shelf
80 mm lower in the CAD. Free travel around the sonars, front rail and motors has not been checked.
The smaller wheels lower the arm and the bag together, so they do not change the drop.

## Measure

1. Floor to shelf top, with the 90 mm wheels on.
2. Axle midpoint to the pan axis (then subtract 0.0388 m).
3. Floor to the camera lens, and the camera angle.
