# M6: shelf height tolerance (SIM ONLY, simplified frame, kinematic)

Question (QUEUE.md M6): how fast do pickup-to-bag routes drop as the arm shelf moves from 180 to 225 mm
(Christopher's CAD study: 129 of 180 routes at 200.5, 0 at 175.5 or lower, 108 at 225.5)?

Christopher's study code is not on any branch of this repo, so this is the fallback the item allows: the
frame, front rail, mast and shelf as boxes ("simplified frame", `frame.py`; every assumed number is
labelled there). The arm is the official SO-101 model with grasp_bench's jaw hulls, posed with
`mj_kinematics` and `mj_collision` only. No dynamics: "held" is NOT tested (that is M7 and grasp_bench).

Request = one floor point of a 5 x 5 grid over the pick zone (x 0.35-0.56, |y| <= 0.20). Stages, in order,
and the first that fails is reported:
1. **pickup**: IK for the grasp (gripper frame 3 cm up, pitch 90/75/60/45) and a pre-grasp 10 cm higher; both
   poses and the joint-space path between them are free of frame, shelf and mast.
2. **lift**: the 15 cm lift with a payload sphere (r 0.06 m) on the gripper is free.
3. **release**: some pose with the payload 4 cm above the rail, over the bag mouth, has IK (robot.yaml joint
   limits, pan +-110 degrees) and no collision.
4. **travel**: RRT-Connect in joint space (400 iterations, fixed seed) from the lift pose to one of the four
   nearest release poses, with the payload.

Commands (about 8 minutes per layout group on one core):

    export PYTHONPATH=research:src/trash_vision
    python3 -m shelf_tolerance.run --layouts A_centred,C_fwd35 --out research/results/shelf_tolerance_v1_AC.csv
    python3 -m shelf_tolerance.run --layouts D_fwd40 --out research/results/shelf_tolerance_v1_D.csv
    python3 -m shelf_tolerance.envelope --out research/results/shelf_tolerance_v1_envelope.csv
    python3 research/shelf_tolerance/report.py research/results/shelf_tolerance_v1_AC_summary.csv research/results/shelf_tolerance_v1_D_summary.csv

Decisions (agent's): bin = 420 mm cube of 15 mm bars (STATE.md), shortened when the rail top is below
0.445 m; boxes inflated by 5 mm; the bag is not an obstacle; the mast is a 20 mm post at the camera x, y;
no hoop (`hoop_rise` 0); the payload is a sphere. **TODO: Bryan (or Christopher's CAD): rail height above the
floor, bin position along x, hoop height and position, whether the 110 degree pan limit is the real one.**

`grasp_bench.scene.build` got an optional `extra` callback (default None, v2 episodes unchanged).

Run 2: `reach_map.py` maps which release points are reachable per shelf height without any bin position (see RESULTS.md M6 run 2); `best_rail_x` there is grid-edge limited.
