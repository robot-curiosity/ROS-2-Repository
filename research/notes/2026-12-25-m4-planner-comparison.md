# M4: Christopher's mask planner against ours (Dec 25, one run, SIM ONLY, unfinished)

What was done and what was not. Numbers are in `RESULTS.md` (section M4) and
`research/results/grasp_bench_v2_m4_*.csv`; reproduce with `research/m4_sweep.sh`,
`research/m4_his_sim.py` and `python3 -m grasp_bench.m4_table research/results`.

## His column of `docs/SIM_MATCHING.md`, checked against his code

His branch (`christopher/geometry-grasping`, PR #87, files `so101_rl/scene.py`,
`object_study.py`, `phase3/world.py`, `phase3/camera.py`, `phase3/integrated.py`) agrees with the table he wrote:
MuJoCo 3.3.7, 2 ms, `implicitfast`, elliptic cone, 50 iterations; jaw meshes replaced by boxes (palm
54 x 50 x 48 mm, fixed pad 16.2 x 16 x 34, moving pad 12 x 34 x 16 mm); gripper `forcerange` +-0.4 N m, kp 80; table
and arm base both at z 0 (no 0.2 m drop to a floor); objects are boxes 18-30 x 32-44 x 18-30 mm, 5-32 g, pad and
object friction one value from 0.55 / 0.85 / 1.2; success = 30 mm rise with both pads and no other support for
0.5 s. I found nothing to correct. One thing his table does not say: his camera mask is a ray cast at a 12 mm
plane from 0.60 m above the arm base, a perfect segmentation, as mine is.

## What I ran (all with the same executor)

His planner (`research/christopher_port`, copied from his `phase3/planner.py` and `runtime.py`, only `MaskSession`
removed) picks a point and a closing axis from a 1 mm top-down mask. In `grasp_bench` that mask is drawn from the
TRUE footprint at the position estimate, and the motion is our tuned `yaw_aligned` executor. His own controller
cannot reach a floor 0.2 m below the arm base without a rewrite, so this isolates the planner; it is not his whole system.

| Planner | Our sim (`grasp_bench` v2) | His sim (his code, unchanged) |
|---|---|---|
| ours (`yaw_aligned`, ORACLE yaw) | done (150 full-size, 150 small) | NOT DONE |
| his (`christopher_mask`) | done (150 full-size, 150 small) | done: 139 / 150 first try, 144 with retries, as he reported |

## Which litter widths fit between the jaws (pinch window, `gripper_check.pinch_window`, our hulls, fingertip 30 mm up)

"Window" = how far along the closing axis the object centre may sit and still be pinched. Command 50 is the tuned
`open` of dev, 56 is his 0.9 rad, 100 is the maximum. Width = the dimension across the jaws.

| Object (width across the jaws) | open 50 | open 56 (his) | open 100 |
|---|---|---|---|
| can upright (66 mm) | none | none | none |
| can lying (66 mm across; 121 long) | 36-36 (one point) | 36-46 | 36-50 |
| crushed can (54 mm across) | 30-40 | 30-40 | 30-40 |
| bottle lying (64 mm across) | 34-38 | 34-48 | 34-48 |
| paper cup (80 mm) | none | none | 46-68 |
| paper ball (70 mm) | none | 38-42 | 38-52 |
| flat wrapper (80 mm; 4 mm thick) | none | none | none |
| small box 26 x 38 x 24 mm (across 26) | 14-16 | 14-16 | 14-16 |
| small box 18 wide, 44 long, 30 high | 10-18 | 10-18 | 10-18 |
| small box 30 wide, 44 long, 30 high | 16-24 | 16-24 | 16-24 |
| small boxes only 18 mm high (18 x 32, 30 x 32) | none | none | none |

Read this as "can the hulls take it
at all", not as success rates. The "none" for 18 mm tall boxes comes from the test putting the fingertip 30 mm up:
not tried at a lower tip height. His planner only considers finger contacts 12-38 mm wide, so for EVERY
full-size item it falls back to `short` (centre and short axis of the minimum-area rectangle).

## Largest differences between the sims (what the data says, not a ranking of causes)

* Our sim loses small boxes as jaw friction rises, his does not. Ours, same executor, 150 small cases at 5 mm per
  frame: friction 0.2 / 0.3 / 0.4 / 0.55 / 0.85 / 1.2 gives 112 / 113 / 111 / 110 / 82 / 43 first tries
  (his planner 114 / 118 / 112 / 108 / 89 / 45). His sim, his planner: 89 / 118 / 137 / 139 (0.2 / 0.3 / 0.4 / his set of 0.55-1.2).
  At 0.3 the two sims agree (113-118 against 118); at 0.55-1.2 they do not (110 to 43 against 139). At friction 1.2, 58 of 142 attempted
  small boxes were lifted 10 cm and only 43 held for 2 s; at 0.55 111 were lifted. So at high friction most
  failures happen before the lift (the object does not get lifted at all), not in the hold. WHY is not known. First suspects, none
  tested: the CoACD jaw hulls (larger than the real jaw) against his 16 mm boxes, the 1.675 N m gripper limit
  against his 0.4 N m, and the 2 ms contact settings of M0.
* Full-size litter is the opposite: it scores more with more friction, and 0.2 gives 5 to 6 of 150 (no clear
  difference between planners at any friction).
* Different success rule (>= 100 mm and 2 s hold against his >= 30 mm and 0.5 s), height (his table is level with the base), force
  limit, servo lag and torque scaling (his none) are all differences I did not vary one at a time here.

## Findings

1. Full-size litter, 5 mm per frame: ours 60 of 150 first try (0.33-0.48), his 54 (0.29-0.44). No clear difference at
   0 mm, 5 mm per trial, 5 mm per frame or any friction. His planner's shape search never runs on these sizes, and its short-axis
   rule gives the same closing axis as the oracle (checked: yaw differs by at most 0.5 degrees on lying can, bottle, crushed can, wrapper).
2. Small boxes: 76 against 75 of 150. No difference. These are plain boxes: his set has six shapes (clipped, bottle proxy, taper, L,
   crumpled) and that is where a silhouette search could help. NOT run.
3. Paper ball: his planner 9 of 21, ours 14 of 21 first try (5 mm per frame). It gives a circle's closing axis an arbitrary angle, ours uses the radial
   one. Suggestive only (n = 21, intervals overlap).
4. Opening: with open 56 (his 0.9 rad) instead of 100, full-size drops from 60 to 39 (ours) and 54 to 34 (his): the 0.33-0.48 and
   0.20-0.34 intervals touch. His opening has no pinch window for the cup and only a narrow one (38-42 mm) for the ball.
5. His planner assumes x 0.14-0.33 m, |y| <= 0.095 m (arm frame) in `MaskSession`. Only 48 of our 150 full-size and 61 of the 150 small
   cases are inside that window; the rest (the real pick zone is x 0.083-0.293, |y| up to 0.20) would be rejected by his runtime. I ignored it.
   First tries inside / outside: full ours 26 of 48 / 34 of 102, his 24 / 30; small ours 34 of 61 / 42 of 89, his 34 / 41.

## Run 2 (Dec 25): done

Our planner in his sim is done (`m4_his_sim.py --planner ours`, plus `his_short`; `m4_his_sim_sweep.sh`; table in RESULTS.md M4). No difference between
planners at any friction. Decision, agent's: "ours" there = mean of the 5 mask centroids plus the oracle closing yaw (`case['yaw']` folded), with his executor unchanged.

## Left undone when M4 was closed (run 3, Dec 25; three-run rule, ticked)

1. One-at-a-time ablation in OUR sim on the small set at friction 0.85 and 1.2 (jaw hulls replaced by his pad boxes, gripper
   limit 0.4 N m, success rule 30 mm / 0.5 s), to find what makes the high-friction small-box failures. Do not tune to raise a score.
2. His own shapes (clipped, bottle, taper, L, crumple) in our sim, to give his silhouette search something to do (in his sim it was worth 3 of 150 at most).
3. Full-size litter in his sim (his `size_mm` boxes up to 66 x 121 mm, upright can excluded).
