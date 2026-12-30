# Matching the two grasp sims to each other and to the arm

The two sims disagree a lot, and today the numbers cannot be compared:

- Christopher's planner: 139/150 first try and 144/150 with retries in the [tabletop study](../research/christopher_grasp/PHASE3_REPORT.md).
- Our best scripted grasp (`yaw_aligned`): 5 of 560 in `grasp_bench` v1. Only 125 of the 560
  targets were reachable. On the reachable lying cans and bottles with no position error it
  won 3 of 9.

Fill in the empty columns before comparing. "Measured" beats both sims.

| Assumption | `grasp_bench` v1 (ours) | Christopher's sim | Measured on the arm |
|---|---|---|---|
| Physics engine, time step | MuJoCo, 2 ms, elliptic cone, impratio 10 | MuJoCo 3.3.7, 2 ms, elliptic, implicitfast, 50 solver iterations, default impratio 1, multi-contact enabled | n/a |
| Arm model | official SO-101 MJCF, pinned commit, jaws split into convex pieces | Same official SO-101 MJCF pin 141aea7b. Jaw and palm collision boxes replace jaw meshes | n/a |
| Arm base height above floor | 0.2155 m (CAD) | 0 m. Base and tabletop at z=0. No elevated shelf | |
| Arm base ahead of base_link | 0.115 m (placeholder) | No chassis transform. World origin = arm base | |
| Target area from arm base | x 0.235-0.445 m, y +-0.20 m, everything drawn at random | x 0.140-0.330 m, y +/-0.095 m, uniform before three-point IK screening. 150 accepted, 59 excluded | |
| Farthest floor grasp, straight down, tip 3 cm up | 0.285 m from arm base | Unknown at 215.5 mm. Original pinch height 22 mm above a level table. No matching 30 mm floor test | |
| Objects | upright, lying and crushed can, lying bottle, cup, paper ball, flat wrapper, 80 each | 25 each of boxes, clipped prisms, bottle proxies, tapers, L-shapes and uneven hulls. Width 18-30, length 32-44, height 18-30 mm | |
| Can mass | 13.5 g empty; 20 percent of cans part full (3-10x) | No cans. Mass uniform 5-32 g independently of shape | |
| Object and jaw friction | 0.3-1.2 at random | Pads and object share sliding coefficient 0.55, 0.85 or 1.2. Table 1.0 | |
| Object stiffness | rigid | Rigid including crumpled proxy, no deformation | |
| Servo force limit | 3.35 N m x 0.7-1.0 at random, gripper x 0.5 | Arm +/-3.35 N m, gripper +/-0.40 N m fixed, no random lag or torque scaling | |
| Gripper opening | command 50 = 45 degrees (assumed mapping) | Open +0.90 rad (51.6 deg), close -0.15 rad (-8.6 deg). No calibrated aperture | |
| Position error | exactly 0, 1, 2 or 3 cm, one offset per trial | Independent 5 mm radius per frame, uniform direction, pixel-rounded. Five centroids averaged per observation. Fixed +X bias tested separately | |
| Yaw given to the planner | true yaw (not available from our detector) | No oracle yaw. Wrist closing axis from projected mask. Object yaw randomized over 360 deg | |
| Retries | none | Up to three attempts with reobservation. 139/150 first, 144/150 by second, 144/150 by third | |
| Success rule | up 10 cm, still held after 2 s | >=30 mm rise, positive force on both pads and no other support throughout final 0.5 s of a 5 s control window | |

## Interpretation of the tabletop result

The two rates have different denominators and different success rules.
R4 recorded 125 attempts among 560 requests, with five successes. Phase 3
recorded 146 first attempts after screening 209 proposals down to 150.
Four rejected estimates stayed in the denominator. Its 144 pickups are
not scores under the shared rule. In [grasp_bench/sim.py](../research/grasp_bench/sim.py)
the last command is held for 2 s before checking for >=100 mm rise and
distance <=100 mm to the gripper frame. That endpoint check differs from
our continuous bilateral force test. No historical results were relabeled.

* Both use SO-ARM100 revision 141aea7bcac2744d92998e30268c413202a56f96.
  Arm-base axes are forward, left and up in metres. With aligned axes,
  subtract (0.115, 0, 0.2155) m from v1 base_link coordinates for the
  shared frame. Only the Z mount is a CAD value. Our table is already in
  arm coordinates. The intended floor is z=-0.2155 m. A pinch 22 mm
  above it is z=-0.1935 m. Our input requires +0.012 m reference Z and
  our [control box](../research/christopher_grasp/phase3/world.py) clips
  Z to +0.010 through +0.230 m. The old controller cannot pick at that
  elevation unchanged. The camera projection, reach checks, waypoints,
  transit clearance and pedestal geometry all need matching.
* MJCF joint ranges in radians, pan through jaw, are +/-1.91986, +/-1.74533,
  +/-1.69, +/-1.65806, [-2.74385,2.84121] and [-0.17453,1.74533].
  Our arm position gains are 998.22 and 2.731, jaw gains 80 and 1,
  with 0.05 rad maximum arm setpoint change per 20 ms manipulation tick.
  The final retry decision checks whether jaw angle is within 0.005 rad
  of fully commanded closure. It does not use the success label.
* [Task geometry](../research/christopher_grasp/so101_rl/scene.py) uses
  a pinch site at (4.1,-0.218,-90) mm in the gripper body. The fixed
  and moving pad box dimensions are 16.2 x 16 x 34 and 12 x 34 x 16 mm respectively,
  with a 54 x 50 x 48 mm palm. Contact dimension 4, torsional/rolling
  coefficients 0.005/0.0001, solref 0.006/1. V1 instead sets jaw sliding
  friction to zero so object friction dominates, uses 0.004/0.0002,
  randomized floor friction 0.4+/-1.0, torque scaling and 0-120 ms lag.
* The [mask planner](../research/christopher_grasp/phase3/runtime.py)
  averages translations of a stationary target, preserving the latest
  grasp direction. A 5 mm offset shared across a burst gave 132/150
  with retries. Persistent +5 mm X bias also gave 132/150. Neither is
  interchangeable with independent frame jitter. No new benchmark runs
  or hardware measurements are claimed here.

## Measure first (in this order)

1. Farthest and nearest point the gripper can reach on the floor with the arm base at 21.55 cm.
2. Widest jaw opening in mm, and which litter types fit, in which orientation.
3. Slip: heaviest object held for 10 s at 50 percent torque.
4. Repeatability: 20 returns to the same point.
5. Arm base position relative to `base_link` once it is on the robot.

Physical runs wait until Bryan and Christopher agree on a time. Until then: dry run only.
