# Matching the two grasp sims to each other and to the arm

The two sims disagree a lot, and today the numbers cannot be compared:

- Christopher's planner: 144 of 150 pickups in his sim (reported Dec 23, code not pushed yet).
- Our best scripted grasp (`yaw_aligned`): 5 of 560 in `grasp_bench` v1. Only 125 of the 560
  targets were reachable. On the reachable lying cans and bottles with no position error it
  won 3 of 9.

Fill in the empty columns before comparing. "Measured" beats both sims.

| Assumption | `grasp_bench` v1 (ours) | Christopher's sim | Measured on the arm |
|---|---|---|---|
| Physics engine, time step | MuJoCo, 2 ms, elliptic cone, impratio 10 | | n/a |
| Arm model | official SO-101 MJCF, pinned commit, jaws split into convex pieces | | n/a |
| Arm base height above floor | 0.2005 m (CAD, 90 mm wheels) | | |
| Arm base ahead of base_link | 0.267 m (CAD, per ROBOT_GEOMETRY.md) | | |
| Target area from arm base | x 0.093-0.293 m (pick zone 0.36-0.56 m ahead of base_link), y +-0.20 m, everything drawn at random | | |
| Farthest floor grasp, straight down, tip 3 cm up | 0.285 m from arm base | | |
| Objects | upright, lying and crushed can, lying bottle, cup, paper ball, flat wrapper, 80 each | | |
| Can mass | 13.5 g empty; 20 percent of cans part full (3-10x) | | |
| Object and jaw friction | 0.3-1.2 at random | | |
| Object stiffness | rigid | | |
| Servo force limit | 3.35 N m x 0.7-1.0 at random, gripper x 0.5 | | |
| Gripper opening | command 50 = 45 degrees (assumed mapping) | | |
| Position error | exactly 0, 1, 2 or 3 cm, one offset per trial | 5 mm "independent": per frame or per trial? | |
| Yaw given to the planner | true yaw (not available from our detector) | | |
| Retries | none | recovery exists: counted in the 144? | |
| Success rule | up 10 cm, still held after 2 s | | |

## Measure first (in this order)

1. Farthest and nearest point the gripper can reach on the floor with the arm base at the height in the sheet (0.2005 m by default).
2. Widest jaw opening in mm, and which litter types fit, in which orientation.
3. Slip: heaviest object held for 10 s at 50 percent torque.
4. Repeatability: 20 returns to the same point.
5. Arm base position relative to `base_link` once it is on the robot.

Physical runs wait until Bryan and Christopher agree on a time. Until then: dry run only.
