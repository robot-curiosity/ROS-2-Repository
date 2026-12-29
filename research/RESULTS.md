# Results (sim only, none of this is measured on the robot)

| Item | Method | Benchmark version | Trials | Main metric (95% interval) | Pi 5 / hardware needs | Reproduce with |
|---|---|---|---|---|---|---|
| R1 | `dev_baseline` (dev `BehaviorMachine` + `SafetyStage`, dev commit db3b3bf, robot.yaml as is, blind approach on) | nav_bench v1 (wrong geometry, do not cite) | 120 episodes (4 layouts x 3 litter sets x 10 TEST seeds), 1631 items | 740 of 1631 items collected in 10 min = 0.454 (Wilson 0.430-0.478, items within an episode are correlated so this is too narrow); 0.62 items/min (0.55-0.69, over episodes). SIM ONLY | 8 sonars, wheel encoders, CAD camera, YOLO about 5 Hz on the Pi 5, calibrated `blind_pick_x` | `PYTHONPATH=research python3 -m nav_bench.run --method dev_baseline --seeds test --out research/results/nav_bench_v1_dev_baseline_test.csv` |
| R2 | `dev_baseline` (dev `plan_pick_poses` waypoints + `arm_safety.run_moves`, dev commit db3b3bf, robot.yaml as is) | grasp_bench v1 (wrong geometry, do not cite) | 560 episodes (7 objects x 4 position-error levels x 20 TEST seeds) | 0 of 560 grasps succeeded = 0.000 (Wilson 0.000-0.007). Dev's IK had a solution for 146 of the 560; none of those 146 lifted anything. SIM ONLY | calibrated joint and gripper mapping, arm mount position (dev's x 0.115 m is a placeholder), real jaw pad friction | `PYTHONPATH=research python3 -m grasp_bench.run --method dev_baseline --seeds test --out research/results/grasp_bench_v1_dev_baseline_test.csv` |
| R2 | `control_placed` (benchmark puts the object in the open gripper; NOT a method) | grasp_bench v1 (wrong geometry, do not cite) | 140 episodes (7 objects x 20 TEST seeds, 0 cm error); 80 attempted, 60 not (no pinch window from above) | 0 of 140 = 0.000 (0.000-0.027); 4 of the 80 lifted an object 10 cm and then lost it. SIM ONLY | same | `PYTHONPATH=research python3 -m grasp_bench.run --method control_placed --seeds test --out research/results/grasp_bench_v1_control_placed_test.csv` |
| R3 | geometry study, not a method (current mount, pitch/height/orientation sweeps, second and wrist camera) | camera_gap v1 (wrong geometry, do not cite) | analytic floor visibility; Monte Carlo of 20000 blind drives per cell, seed 12345 | with the current mount the item leaves view 0.76 m ahead of base_link and a blind drive of 0.36 m (1.8 s at 0.2 m/s) follows; with the nav_bench odometry error it ends within 2 cm of the target in 0.89 of drives (median 1.2 cm); with 5 percent scale error and 5 deg/m drift only 0.47. SIM ONLY | none beyond the CAD numbers; real mast height, pitch and the arm mount y need measuring | `PYTHONPATH=research python3 -m camera_gap.run --out research/results` |
| R4 | `scripted_top_down` (straight down, jaws along the arm, parameters tuned on TUNE seeds) | grasp_bench v1 (wrong geometry, do not cite) | 560 episodes (7 objects x 4 position-error levels x 20 TEST seeds), 95 attempted | 2 of 560 = 0.004 (Wilson 0.001-0.013). SIM ONLY | arm mount position (placeholder), calibrated joint and gripper mapping, yaw from the detector (only `yaw_aligned*`) | `PYTHONPATH=research python3 -m grasp_bench.run --method scripted_top_down --seeds test --out research/results/grasp_bench_v1_scripted_top_down_test.csv` |
| R4 | `scripted_angled` (approach 60 degrees below horizontal) | grasp_bench v1 (wrong geometry, do not cite) | 560 episodes (7 objects x 4 position-error levels x 20 TEST seeds), 121 attempted | 0 of 560 = 0.000 (Wilson 0.000-0.007). SIM ONLY | arm mount position (placeholder), calibrated joint and gripper mapping, yaw from the detector (only `yaw_aligned*`) | `PYTHONPATH=research python3 -m grasp_bench.run --method scripted_angled --seeds test --out research/results/grasp_bench_v1_scripted_angled_test.csv` |
| R4 | `scripted_side` (approach 45 degrees, wrist rolled 90 degrees) | grasp_bench v1 (wrong geometry, do not cite) | 560 episodes (7 objects x 4 position-error levels x 20 TEST seeds), 75 attempted | 0 of 560 = 0.000 (Wilson 0.000-0.007). SIM ONLY | arm mount position (placeholder), calibrated joint and gripper mapping, yaw from the detector (only `yaw_aligned*`) | `PYTHONPATH=research python3 -m grasp_bench.run --method scripted_side --seeds test --out research/results/grasp_bench_v1_scripted_side_test.csv` |
| R4 | `scripted_yaw_aligned` (straight down, jaws closed across the long side; ORACLE yaw, not given by the detector) | grasp_bench v1 (wrong geometry, do not cite) | 560 episodes (7 objects x 4 position-error levels x 20 TEST seeds), 125 attempted | 5 of 560 = 0.009 (Wilson 0.004-0.021). SIM ONLY | arm mount position (placeholder), calibrated joint and gripper mapping, yaw from the detector (only `yaw_aligned*`) | `PYTHONPATH=research python3 -m grasp_bench.run --method scripted_yaw_aligned --seeds test --out research/results/grasp_bench_v1_scripted_yaw_aligned_test.csv` |
| R4 | `scripted_yaw_aligned_s20` (same with a 20 degree Gaussian yaw error) | grasp_bench v1 (wrong geometry, do not cite) | 560 episodes (7 objects x 4 position-error levels x 20 TEST seeds), 122 attempted | 3 of 560 = 0.005 (Wilson 0.002-0.016). SIM ONLY | arm mount position (placeholder), calibrated joint and gripper mapping, yaw from the detector (only `yaw_aligned*`) | `PYTHONPATH=research python3 -m grasp_bench.run --method scripted_yaw_aligned_s20 --seeds test --out research/results/grasp_bench_v1_scripted_yaw_aligned_s20_test.csv` |
| R4 | `scripted_sweep` (open jaws dragged 5 cm toward the base, then close) | grasp_bench v1 (wrong geometry, do not cite) | 560 episodes (7 objects x 4 position-error levels x 20 TEST seeds), 75 attempted | 0 of 560 = 0.000 (Wilson 0.000-0.007). SIM ONLY | arm mount position (placeholder), calibrated joint and gripper mapping, yaw from the detector (only `yaw_aligned*`) | `PYTHONPATH=research python3 -m grasp_bench.run --method scripted_sweep --seeds test --out research/results/grasp_bench_v1_scripted_sweep_test.csv` |
| R4 | `scripted_ground_push` (fixed finger dragged along the floor 3 cm, then close) | grasp_bench v1 (wrong geometry, do not cite) | 560 episodes (7 objects x 4 position-error levels x 20 TEST seeds), 75 attempted | 0 of 560 = 0.000 (Wilson 0.000-0.007). SIM ONLY | arm mount position (placeholder), calibrated joint and gripper mapping, yaw from the detector (only `yaw_aligned*`) | `PYTHONPATH=research python3 -m grasp_bench.run --method scripted_ground_push --seeds test --out research/results/grasp_bench_v1_scripted_ground_push_test.csv` |
| R2 | `dev_baseline` (dev `plan_pick_poses` + `arm_safety.run_moves`, dev commit 8c10a67, robot.yaml as is) | grasp_bench v2 | 1680 episodes (7 objects x 4 position-error levels x 20 TEST seeds x jaw friction 0.3, 0.6, 1.0), 1533 attempted | 0 of 1680 = 0.000 (Wilson 0.000-0.002); 7 lifted an object 10 cm, none held it. Dev's IK now has a solution in 1533 of 1680 (v1: 146 of 560). SIM ONLY | arm mount (CAD 0.267 m, not measured), calibrated joint and gripper mapping, jaw friction, yaw from the detector (only `yaw_aligned*`) | `PYTHONPATH=research python3 -m grasp_bench.run --method dev_baseline --seeds test --friction 0.3,0.6,1.0 --out research/results/grasp_bench_v2_dev_baseline_test.csv` |
| R2 | `control_placed` (benchmark puts the object in the open gripper; NOT a method) | grasp_bench v2 | 420 episodes (7 objects x 20 TEST seeds x 3 frictions, 0 cm error); 180 attempted | 37 of 420 = 0.088 (0.065-0.119): friction 0.3 0 of 140, 0.6 10 of 140, 1.0 27 of 140; only lying cans and bottles (13 + 24). SIM ONLY | same | `PYTHONPATH=research python3 -m grasp_bench.run --method control_placed --seeds test --friction 0.3,0.6,1.0 --out research/results/grasp_bench_v2_control_placed_test.csv` |
| R3 | geometry study, not a method (camera 0.627 m, ROBOT_GEOMETRY.md) | camera_gap v2 | analytic floor visibility; Monte Carlo seed 12345 | item leaves view 0.745 m ahead, blind drive 0.345 m (1.7 s at 0.2 m/s); with nav_bench odometry error median 1.19 cm, 91 percent within 2 cm (poor odometry: 50 percent). Whole zone visible only at pitch 64.5-82 degrees (landscape, 0.627 m, zone |y| <= 0.10). SIM/GEOMETRY ONLY | real mast height and pitch, real arm centre | `PYTHONPATH=research python3 -m camera_gap.run --out research/results` |
| R1 | `dev_baseline` (dev `BehaviorMachine` + `SafetyStage`, dev commit 8c10a67, robot.yaml as is) | nav_bench v2 | 120 episodes (4 layouts x 3 litter sets x 10 TEST seeds), 1631 items | 732 of 1631 items collected in 10 min = 0.449 (Wilson 0.425-0.473, too narrow: items within an episode are correlated); 0.61 items/min (0.54-0.68, over episodes). SIM ONLY. v1 said 0.454 with the older dev commit | 8 sonars, camera, odometry | `PYTHONPATH=research python3 -m nav_bench.run --method dev_baseline --seeds test --out research/results/nav_bench_v2_dev_baseline_test.csv` |
| R4 | `scripted_top_down` (straight down, jaws along the arm, tuned on TUNE seeds at jaw friction 0.8) | grasp_bench v2 | 1680 episodes (7 objects x 4 position-error levels x 20 TEST seeds x jaw friction 0.3, 0.6, 1.0), 1557 attempted | 207 of 1680 = 0.123 (Wilson 0.108-0.140); by jaw friction 22 / 79 / 106 of 560 at 0.3 / 0.6 / 1.0; by position error 100 / 67 / 25 / 15 of 420 at 0 / 1 / 2 / 3 cm. SIM ONLY | arm mount (CAD 0.267 m, not measured), calibrated joint and gripper mapping, jaw friction, yaw from the detector (only `yaw_aligned*`) | `PYTHONPATH=research python3 -m grasp_bench.run --method scripted_top_down --seeds test --friction 0.3,0.6,1.0 --out research/results/grasp_bench_v2_scripted_top_down_test.csv` |
| R4 | `scripted_yaw_aligned` (straight down, jaws across the long side; ORACLE yaw, not given by the detector) | grasp_bench v2 | 1680 episodes (7 objects x 4 position-error levels x 20 TEST seeds x jaw friction 0.3, 0.6, 1.0), 1512 attempted | 361 of 1680 = 0.215 (0.196-0.235); by jaw friction 36 / 155 / 170 of 560; by position error 161 / 113 / 53 / 34 of 420; 0 for can_upright and flat_wrapper. SIM ONLY | arm mount (CAD 0.267 m, not measured), calibrated joint and gripper mapping, jaw friction, yaw from the detector (only `yaw_aligned*`) | `PYTHONPATH=research python3 -m grasp_bench.run --method scripted_yaw_aligned --seeds test --friction 0.3,0.6,1.0 --out research/results/grasp_bench_v2_scripted_yaw_aligned_test.csv` |
| R4 | `scripted_yaw_aligned_s20` (same with a 20 degree Gaussian yaw error) | grasp_bench v2 | 1680 episodes (7 objects x 4 position-error levels x 20 TEST seeds x jaw friction 0.3, 0.6, 1.0), 1512 attempted | 299 of 1680 = 0.178 (0.160-0.197); by jaw friction 33 / 125 / 141 of 560. SIM ONLY | arm mount (CAD 0.267 m, not measured), calibrated joint and gripper mapping, jaw friction, yaw from the detector (only `yaw_aligned*`) | `PYTHONPATH=research python3 -m grasp_bench.run --method scripted_yaw_aligned_s20 --seeds test --friction 0.3,0.6,1.0 --out research/results/grasp_bench_v2_scripted_yaw_aligned_s20_test.csv` |
| R4 | `scripted_angled` (approach 60 degrees below horizontal) | grasp_bench v2 | 1680 episodes (7 objects x 4 position-error levels x 20 TEST seeds x jaw friction 0.3, 0.6, 1.0), 132 attempted | 1 of 1680 = 0.001 (0.000-0.003). SIM ONLY | arm mount (CAD 0.267 m, not measured), calibrated joint and gripper mapping, jaw friction, yaw from the detector (only `yaw_aligned*`) | `PYTHONPATH=research python3 -m grasp_bench.run --method scripted_angled --seeds test --friction 0.3,0.6,1.0 --out research/results/grasp_bench_v2_scripted_angled_test.csv` |
| R4 | `scripted_side` (approach 45 degrees, wrist rolled 90 degrees) | grasp_bench v2 | 1680 episodes (7 objects x 4 position-error levels x 20 TEST seeds x jaw friction 0.3, 0.6, 1.0), 30 attempted | 1 of 1680 = 0.001 (0.000-0.003). SIM ONLY | arm mount (CAD 0.267 m, not measured), calibrated joint and gripper mapping, jaw friction, yaw from the detector (only `yaw_aligned*`) | `PYTHONPATH=research python3 -m grasp_bench.run --method scripted_side --seeds test --friction 0.3,0.6,1.0 --out research/results/grasp_bench_v2_scripted_side_test.csv` |
| R4 | `scripted_sweep` (open jaws dragged 5 cm toward the base, then close) | grasp_bench v2 | 1680 episodes (7 objects x 4 position-error levels x 20 TEST seeds x jaw friction 0.3, 0.6, 1.0), 162 attempted | 0 of 1680 = 0.000 (0.000-0.002). SIM ONLY | arm mount (CAD 0.267 m, not measured), calibrated joint and gripper mapping, jaw friction, yaw from the detector (only `yaw_aligned*`) | `PYTHONPATH=research python3 -m grasp_bench.run --method scripted_sweep --seeds test --friction 0.3,0.6,1.0 --out research/results/grasp_bench_v2_scripted_sweep_test.csv` |
| R4 | `scripted_ground_push` (fixed finger dragged along the floor 3 cm, then close) | grasp_bench v2 | 1680 episodes (7 objects x 4 position-error levels x 20 TEST seeds x jaw friction 0.3, 0.6, 1.0), 300 attempted | 1 of 1680 = 0.001 (0.000-0.003); 57 hard floor contacts. SIM ONLY | arm mount (CAD 0.267 m, not measured), calibrated joint and gripper mapping, jaw friction, yaw from the detector (only `yaw_aligned*`) | `PYTHONPATH=research python3 -m grasp_bench.run --method scripted_ground_push --seeds test --friction 0.3,0.6,1.0 --out research/results/grasp_bench_v2_scripted_ground_push_test.csv` |
| M3 | `dev_baseline` (dev waypoints, dev commit 8c10a67) | grasp_bench v2, common set (`research/cases/`) | 150 reachable cases (200 with 50 unreachable), 3 attempts per trial, 5 mm error, per trial and per frame (5 frames) | 0 of 150 first try and with retries in both forms (0.000-0.025); 140-142 of 150 attempted | none on the robot; Pi 5 only plans waypoints | `bash research/m3_sweep.sh`, then `python3 -m grasp_bench.m3_table research/results` |
| M3 | `scripted_top_down` | grasp_bench v2, common set | same | per trial 36 first try, 41 with retries of 150 (0.24 = 0.18-0.31, 0.27 = 0.21-0.35); per frame 40 and 40 (0.27 = 0.20-0.34); 0 mm 43 and 44 | same as R4 | same |
| M3 | `scripted_yaw_aligned` (ORACLE yaw) | grasp_bench v2, common set | same | per trial 60 first try, 64 with retries of 150 (0.40 = 0.33-0.48, 0.43 = 0.35-0.51); per frame 60 and 63 (0.34-0.50); 0 mm 65 and 68 | same as R4, plus a yaw estimate the detector does not give | same |
| M3 | `scripted_yaw_aligned_s20` (20 degree yaw error) | grasp_bench v2, common set | same | per trial 50 first try, 56 with retries of 150 (0.33 = 0.26-0.41, 0.37 = 0.30-0.45); per frame 57 and 57 (0.31-0.46); 0 mm 59 and 62 | same | same |
| M3 | `scripted_angled`, `scripted_side`, `scripted_sweep`, `scripted_ground_push` | grasp_bench v2, common set | same | 0 to 1 of 150 in every setting (angled 10 attempted, side 0, sweep 13-14, ground_push 23-24); the one success is `ground_push` per trial | same | same |
| M4 (unfinished) | `christopher_mask` (Christopher's mask planner picks point and closing axis from a perfect top-down mask; our tuned `yaw_aligned` motion executes) | grasp_bench v2, M3 common set + new small-box set (`research/cases/small_150_reachable.json`), run once | 150 full-size and 150 small cases, 3 attempts, 5 mm per frame (x5) | full-size 54 of 150 first try (0.29-0.44), 56 with retries; ours (oracle yaw) 60 (0.33-0.48) and 63: no clear difference. Small boxes 75 against 76 (0.42-0.58 / 0.43-0.59). SIM ONLY | a segmentation MASK (the detector gives a box), arm mount and jaw opening calibration | `bash research/m4_sweep.sh`, then `python3 -m grasp_bench.m4_table research/results` |
| M4 | his planner in HIS simulator (his `phase3.integrated.run_path`, unchanged, mujoco 3.3.7, table level with the arm base, 18-30 mm boxes) | his `library(33401, 150)`, level `offset5` (5 mm per frame) | 150 cases, 59 of 209 proposals screened out by his IK check | 139 of 150 first try (0.87-0.96), 144 with retries (0.92-0.98): his reported numbers reproduced. Jaw and object friction 0.4: 137 / 142, 0.3: 118 / 125, 0.2: 89 / 97. His success rule (30 mm, 0.5 s), NOT the shared rule. SIM ONLY | same as his own report | `research/m4_his_sim.py` (header has the setup) |
| M8 | `dev_baseline` with dev's NEW grab (dev commit 22d5af4: jaws open going down, item between the jaws, contact closes, `carry`; `robot.yaml` values) | grasp_bench v2 | 1680 episodes (7 objects x 4 position-error levels x 20 TEST seeds x jaw friction 0.3, 0.6, 1.0), 1464 attempted | 146 of 1680 = 0.087 (0.074-0.101); common set, 5 mm per trial: 27 of 150 first try (0.127-0.249), 32 with retries. The old grab scored 0 of 1680 and 0 of 150. SIM ONLY | arm mount, joint and gripper calibration, jaw friction (0.3: 7 of 560, 1.0: 83 of 560) | `bash research/m8_sweep.sh common closing`; `PYTHONPATH=research python3 -m grasp_bench.run --method dev_baseline --seeds test --friction 0.3,0.6,1.0 --out ...` |
| M8 | `dev_wrist_oracle` (dev's new grab, wrist turned across the item's long axis from the TRUE yaw) | grasp_bench v2 | same 1680 TEST episodes | 249 of 1680 = 0.148 (0.132-0.166); common set 34 of 150 first try (0.167-0.300). ORACLE, the detector gives no yaw. SIM ONLY | detector yaw, wrist-roll calibration | `bash research/m8_sweep.sh test closing` |
| M8 | `dev_wrist_s10`, `dev_wrist_s20` (same with a 10 / 20 degree Gaussian yaw error) | grasp_bench v2 | same | s10 242 of 1680 = 0.144 (0.128-0.162); s20 208 = 0.124 (0.109-0.140); common set 34 and 33 of 150 | a yaw estimate good to 20 degrees | same |
| M8 | `dev_wrist_box` (long axis snapped to x or y from the bounding-box sides only; no yaw) | grasp_bench v2 | same | 193 of 1680 = 0.115 (0.101-0.131), overlaps the baseline; common set 26 of 150 first try (0.121-0.242) against 27 for the baseline: NO CLEAR DIFFERENCE. SIM ONLY | detector box in base_link coordinates | same |
| M7 (unfinished) | `scripted_yaw_aligned` (ORACLE yaw) then carry to a bag mouth, release, 2 s settle; bag `none` / `hard` / `soft` | grasp_bench v2 + drop (ILLUSTRATIVE bag layout, not from the CAD) | 1680 requests per bag variant (7 objects x 4 position-error levels x 20 TEST seeds x jaw friction 0.3, 0.6, 1.0), default release settings, run once | held at release 323 of 1680 = 0.192 (0.174-0.212); in the bag 323 hard, 323 soft, 319 none (no clear difference); in the bag with no hard contact 306 / 306 / 302 (0.182, 0.164-0.201). Of 400 items held after the lift, 77 were lost on the way to the release pose. SIM ONLY | bag mouth position, rim height and hoop (Bryan to measure), gripper calibration, yaw from the detector | `bash research/m7_sweep.sh test` |
| R5 | `yaw_aligned` tuned per object, 30 evaluations each: CMA-ES / Bayesian optimization / random search (ORACLE yaw) | grasp_bench v2 | 1680 TEST episodes per setting (7 objects x 4 position-error levels x 20 seeds x jaw friction 0.3, 0.6, 1.0), run once | CMA-ES 399 = 0.237 (0.218-0.258), Bayesian 410 = 0.244 (0.224-0.265), random 347 = 0.207 (0.188-0.227), R4 grid 361 = 0.215 (0.196-0.235): all four intervals overlap, so no clear difference overall. Per object: can_upright 0 -> 31 (CMA) and can_crushed 65 -> 120 (Bayesian) are clear gains, can_lying fell 84 -> 65-69 (intervals overlap, but the tuning gain did not carry over) and paper_cup and bottle_lying did not gain: probable overfitting to 12 tuning episodes. SIM ONLY | arm mount (CAD, not measured), calibrated joint and gripper mapping, jaw friction, yaw from the detector (`yaw_aligned` only) | `PYTHONPATH=research python3 -m grasp_bench.r5 tune --out research/results/r5`, then `... r5 test ...` and `... r5 table ...` (about 27 min tuning and 28 min test on 2 cores) |
| R5 | `yaw_aligned` one shared setting for all objects, 30 evaluations: CMA-ES / Bayesian / random (ORACLE yaw) | grasp_bench v2 | same, one setting for all objects | CMA-ES 343 = 0.204 (0.186-0.224), Bayesian 375 = 0.223 (0.204-0.244), random 361 = 0.215 (0.196-0.235), R4 361: no clear difference, tuning did not beat the grid. SIM ONLY | same | same |
| R5 | `top_down` (no yaw needed) one shared setting, 30 evaluations: CMA-ES / Bayesian / random | grasp_bench v2 | same | CMA-ES 166 = 0.099 (0.085-0.114), Bayesian 228 = 0.136 (0.120-0.153), random 207 = 0.123 (0.108-0.140), R4 207: no clear difference (CMA-ES is clearly lower only against Bayesian). SIM ONLY | arm mount, calibrated joint and gripper mapping, jaw friction | same |
| R6 | `feedback_retry_search` / `feedback_retry_same` / `feedback_retry_search5`: `yaw_aligned` (ORACLE yaw) that decides from gripper position and load only; empty close or empty lift -> open, move to the next point (estimate, then a 1 cm and a 2 cm ring) or the same point, up to 3 (5) tries | grasp_bench v2, common set | 150 reachable cases, 5 mm per trial (and 0 mm), run once; one judge, 2 s after the last lift | 5 mm: no retry 60 of 150 (0.40 = 0.33-0.48), same point 64 (0.43 = 0.35-0.51), ring 3 tries 66 (0.44 = 0.36-0.52), ring 5 tries 67 (0.45 = 0.37-0.53); 0 mm: 65, 70, 72, 73. All intervals overlap: NO CLEAR DIFFERENCE. Retries cost about 7 s of 12 s per trial (1.9 tries). SIM ONLY | gripper position and LOAD from the STS3215 bus (load is new to dev), closed-on-air reading calibrated per robot, a load threshold measured with and without an item | `PYTHONPATH=research python3 -m grasp_bench.r6 run --modes none,retry_same,retry_search,retry_search5 --cases research/cases/common_150_reachable.json --err-mm 5 --out /tmp/x.csv` (80 s) |
| R8 | trajectory generators on four arm tasks (approach, descend 10 cm, lift 15 cm, carry to a bag mouth): `joint_stepped` (dev: constant speed), `joint_minjerk`, `cartesian_minjerk` (straight gripper line), `rrt_minjerk` (RRT-Connect only when the joint path is blocked) | `research/trajectory` (kinematic MuJoCo + `mj_inverse`, simplified frame, ILLUSTRATIVE bin) | 57 tasks (7 approach, 7 descend, 7 lift over a 3 x 3 pick grid with 2 points lacking IK, 36 carries over two bin layouts) x 4 methods, one deterministic run, RRT seed 1, same 30 deg/s peak joint speed limit for all | no success rate (no dynamics, nothing grasped): min-jerk takes 1.875 times as long for the same peak speed and needs 0.73 times the peak torque (median of 57 paired tasks); a straight line keeps the gripper within 0.2 mm of the line (median joint-path deviation 2-54 mm) but was found for only 31 of 57 tasks, took 1.4 times as long and had 8.6 times the peak jerk (31 paired); RRT-Connect found a route for 5 of 7 blocked joint paths (the other 2 collide at the pose itself). SIM ONLY | dev's IK already exists; the frame boxes (rail, hoop, bin) need real measurements; servo-side acceleration limit unknown | `PYTHONPATH=research:src/trash_vision python3 -m trajectory.run --out research/results/r8_trajectory.csv` |
| R14 | coverage patterns replacing only dev's search path (`expanding_square`, `frontier`, `cells`, `random_bounce`, `spiral_in`, `perimeter_rows`, `lawnmower`; dev approach, blind drive, avoidance and safety unchanged) | nav_bench v2 | 120 episodes per pattern (4 layouts x 3 litter sets x 10 TEST seeds), 1631 items | items/min: `expanding_square` 0.82 (0.74-0.89), `frontier` 0.80 (0.72-0.88), `cells` 0.78 (0.69-0.87), `random_bounce` 0.70 (0.63-0.78), `spiral_in` 0.63 (0.56-0.70), `lawnmower` 0.61 (0.53-0.68), `perimeter_rows` 0.60 (0.53-0.67); dev baseline 0.61 (0.54-0.68). SIM ONLY | odometry only (`cells` also uses the front sonars); no new hardware | `bash research/r14_sweep.sh` then `python3 research/r14_report.py` |
| R15 | belief-map search replacing only dev's search path (`belief:find=4,scan=1` chosen on TUNE; ablations `belief`, `find=4`, `scan=1`, `edge=2`; dev approach, blind drive, avoidance and safety unchanged) | nav_bench v2 | 120 episodes per variant (4 layouts x 3 litter sets x 10 TEST seeds), 1631 items | items/min: `find=4` 0.90 (0.81-0.98), `find=4,scan=1` 0.86 (0.78-0.94), `scan=1` 0.84 (0.75-0.92), `belief` 0.80 (0.72-0.88), `edge=2` 0.76 (0.69-0.83); R14 `expanding_square` 0.82 (0.74-0.89), dev baseline 0.61 (0.54-0.68). SIM ONLY | odometry only; a camera floor-view model (CAD); no new hardware | `bash research/r15_sweep.sh` then `python3 research/r15_report.py` |
| R16 | order of pickup: a memory of every reported item in the odometry frame and a policy for which one to go for next (`order:nearest`, `order:tour` 2-opt, `order:orient` orienteering with the time left, `order:row` finish the row then collect; shared setting `ms=2` chosen on TUNE; dev approach, blind drive, avoidance and safety unchanged) | nav_bench v2 | 120 episodes per policy (4 layouts x 3 litter sets x 10 TEST seeds), 1631 items | items/min: `tour` 0.76 (0.67-0.84), `nearest` 0.75 (0.67-0.83), `orient` 0.74 (0.66-0.82), `row` 0.56 (0.48-0.64); dev baseline 0.61 (0.54-0.68). Paired against dev (same world and seed): `tour` +0.15 (+0.08 to +0.21), `nearest` +0.14, `orient` +0.13, `row` -0.05 (-0.12 to +0.02). SIM ONLY | odometry only plus the detector's reports; no new hardware | `bash research/r16_sweep.sh tune`, then `bash research/r16_sweep.sh test <policy>` for each policy, then `python3 research/r16_report.py` |
| R17 | local avoidance with 8 slow sonars: a sonar point map (optional 2 s memory) and a planner that turns dev's WANTED twist into the twist to drive, in SEARCH and APPROACH only: `potfield`, `vfh` (simplified VFH+), `dwa`, `pursuit` (brake and turn away), `mppi`, and a stop-only `filter` control; dev's other rules and safety stage unchanged | nav_bench v2 | 120 episodes per method (4 layouts x 3 litter sets x 10 TEST seeds), 1631 items; 60 episodes per method with a 2.1 times slower sonar cycle | items/min: `potfield` 0.85 (0.77-0.93), `vfh` 0.84 (0.76-0.93), `dwa` 0.71 (0.64-0.78), `pursuit` 0.63 (0.55-0.70), `mppi` 0.61 (0.54-0.68), `filter` 0.66 (0.59-0.73); dev 0.61 (0.54-0.68). Paired against dev: `potfield` +0.24 (+0.17 to +0.31), `vfh` +0.23 (+0.16 to +0.31), `dwa` +0.10 (+0.03 to +0.17), the others no clear difference. Collisions per episode: dev 17.7, `potfield` 1.6, `vfh` 3.1, `dwa` 5.7, `mppi` 5.8, `pursuit` 8.5, `filter` 9.8. SIM ONLY | the same 8 sonars and odometry; numpy only; 0.2-1.4 ms per call for 40 points in this container (Pi 5 not measured, R24) | `python3 research/r17_pick.py tune`, `mem`, `test`, `stress`, then `python3 research/r17_report.py` |
| R18 (run 2 of 3, finished) | global planning for the SEARCH legs: an evidence grid in the odometry frame (`map=sonar`, built from the 8 sonars only, or `map=prior`, a drawn map of walls and obstacles), A*, Theta*, RRT*, D* Lite and hybrid A* path to the current search waypoint when the straight line is blocked, then R17's potential-field layer; dev's state machine and safety stage unchanged | nav_bench v2 | 120 episodes per method (4 layouts x 3 litter sets x 10 TEST seeds), 1631 items | items/min: A* 0.88 (0.80-0.95), Theta* 0.88 (0.81-0.96), RRT* 0.88 (0.80-0.96), A* with a drawn map 0.88 (0.80-0.96), with a 0.2 m and 10 degree start-pose error in the map 0.88 (0.80-0.96), D* Lite 0.88 (0.80-0.96), hybrid A* 0.86 (0.78-0.94); R17 `potfield` alone 0.85 (0.77-0.93); dev 0.61 (0.54-0.68). Paired against `potfield`: +0.01 to +0.04, every interval includes 0. No clear difference. SIM ONLY | the 8 sonars and odometry; numpy and heapq only; one plan 16 ms (A*), 170 ms (Theta*), 20 ms (RRT*), 190 ms (D* Lite, first plan; 57 ms to repair after a move and a change), 150 ms (hybrid A*) on a 140 x 140 grid in this container (Pi 5 not measured, R24); a drawn map needs the start pose set by hand | `bash research/r18_sweep.sh tune`, `bash research/r18_sweep.sh test`, `python3 research/r18_report.py` |
| R19 | final approach into the pick zone, replacing dev's steering in APPROACH and BLIND (`turn`, `polar`, `pursuit`, `pid`), dev's stop rule tightened (`tolx=0.01,ltol=0.015`), a stop-and-relook with and without an item gate, an earlier or from-first-sighting blind stretch, `lat=1` (dev's `seen_pose`) | nav_bench v2 + pick-pose log | 120 episodes per row (4 layouts x 3 litter sets x 10 TEST seeds), 1631 items, 14 rows | dev 0.61 (0.53-0.68), dev + `seen_pose` 0.62 (0.55-0.69), tight stop 0.60 (0.52-0.67) with picks within 2 cm of the aim point 0.26 (0.23-0.29) against 0.06 (0.04-0.08); `turn` 0.54, `polar` 0.54, `pursuit` 0.50 (all clearly lower), `pid` 0.61, gated relook 0.63 (no clear difference), ungated relook 0.30, blind from first sight 0.37. SIM ONLY | detector `frame_age_s` for `lat=1`; real drive stopping repeatability for the tight stop | `python3 research/r19_pick.py tune`, `gate`, `test`, then `python3 research/r19_report.py` |
| R20 | position tracking: dev's behavior fed an estimated pose instead of wheel odometry (`trk:gyro`, `gyro+gps`, `gyro+tags`, `gyro+tags8`, `gyro+gps+tags`, `gps`, `vo`, `gyro+vo`; one EKF; dev's machine, search, avoidance and safety unchanged) | nav_bench v2 (+ `sensors.py`; other methods see an identical sim) | 120 episodes per row (4 layouts x 3 litter sets x 10 TEST seeds), 1631 items | items/min: odom 0.61 (0.53-0.68), gyro 0.80 (0.72-0.89), paired +0.20 (0.14-0.26); mean position error 2.29 m (odom) to 0.54 m (gyro) to 0.36 m (gyro+tags8); sensor error levels are ASSUMED. SIM ONLY | a gyro (IMU is listed, model TODO: Bryan); GPS listed, model TODO: Bryan; AprilTags NOT owned; VO not built and Pi 5 cost not timed | `research/r20_sweep.sh test`, then `python3 research/r20_report.py test` |
| R22 | end to end: dev's behavior plus the best layer of each area (`stack:` = gyro pose R20 + expanding-square search R14 + nearest-first item memory R16 + potential-field avoidance with 2 s sonar memory R17 + tight stop rule R19); the same with one layer removed; belief search instead of the square | nav_bench v2 | 120 episodes per row (4 layouts x 3 litter sets x 10 TEST seeds), 1631 items, run once | FULL 1287 of 1631 items collected = 0.79 (Wilson 0.77-0.81), 1.07 items/min (0.97-1.17) against 0.61 (0.53-0.68) for dev, paired +0.46 (0.38-0.55); without the gyro 0.77, without item memory 0.96, without the square search 1.02, without the potential field 1.05, without the tight stop rule 1.07. SIM ONLY | IMU (gyro) with a bias estimate, 8 sonars, camera and detector as dev; Pi 5 cost of the whole stack NOT timed (R24) | `research/r22_sweep.sh test`, `python3 research/r22_report.py test` |
| R24 | `pi_bench.py`, a timing script, not a method (times the step() of the 8 nav finalists, dev's `plan_pick_poses`, and any `--onnx` file) | nav_bench v2 episodes (dense litter, 4 layouts, TUNE seed 1000) | 0 Pi 5 trials: the script has NOT been run on the Pi. One cloud dry run (x86_64 VM, not a Pi) only shows it works | no Pi number exists yet. Cloud dry run, NOT Pi: every nav step() p99 under 0.5 ms against a 100 ms budget, `plan_pick_poses` p99 0.07 ms. SIM ONLY / wrong machine | numpy, onnxruntime (only for `--onnx`), pyyaml; no policy exists to time | `cd research && python3 pi_bench.py` |
| R25 | `research/SUMMARY.md`, a write-up, not a method | none | no trials: collects R1-R24 and M-item results | no new number; every figure in it is copied from the rows above. SIM ONLY | none | read `research/SUMMARY.md` |

## R25: summary (writing only, run 1 of 1)

Result in two sentences: `research/SUMMARY.md` collects what to use now, what to try later, what to drop, the evidence and a shortest real test per area, plus methods not run and proposals for `dev`. No new experiment was run and no new number was produced; the biggest message is that navigation gains (gyro, item memory, potential field) are clearer than any grasp gain, and the grasp is still the bottleneck.

## R24: `pi_bench.py`, timing on the Pi 5 (script written, NOT yet run on a Pi, run 1 of 1)

Result in two sentences: there is no Pi 5 number yet, because the script has to be run by Bryan on the Pi (`cd research && python3 pi_bench.py`, about 1 minute, writes a JSON file under `research/results/pi_bench/`). A dry run on a cloud x86_64 VM (NOT a Pi, 2 cores) shows every nav finalist's `step()` costs well under 1 ms at p99 against the 100 ms control period, so the planners are very unlikely to be the Pi's bottleneck, but that is a statement about this VM until the Pi run confirms it.

What it times: the method `step()` inside real nav_bench episodes (dense litter, all four layouts, TUNE seed 1000, 120 s of sim time each, 4800 steps per method), for `dev_baseline`, the R22 full stack, the stack with belief search, R20 `trk:gyro`, R17 potential field, R16 nearest-first memory, R15 belief search and R18 A*. Plus dev's closed-form `plan_pick_poses` over a 15 x 15 grid of pick-zone targets (84 percent reachable), and any ONNX file given with `--onnx` (zero input, 500 runs after 10 warm-ups). Output: p50, p95, p99, max in ms, and p99 as a percent of the control period. The JSON also records the machine (model string, `is_pi5`, governor, temperature, `vcgencmd get_throttled` if available), so a number from a laptop cannot be mistaken for a Pi number.

Dry-run numbers (cloud VM, NOT a Pi, `research/results/pi_bench/pi_bench_cloud_dryrun_2026-12-29.json`; step time in ms, p50 / p99 / max): dev_baseline 0.020 / 0.077 / 0.22; stack (full) 0.090 / 0.42 / 0.84; stack with belief 0.069 / 0.27 / 11.9; trk:gyro 0.038 / 0.10 / 0.24; potfield 0.025 / 0.21 / 0.43; order:nearest 0.030 / 0.14 / 0.29; belief 0.038 / 0.083 / 11.9; glob:astar 0.049 / 0.47 / 12.1. `plan_pick_poses`: 0.014 / 0.068 / 0.16 per call. The 12 ms maxima are the belief-map and A* replans; a Pi 5 is several times slower than this VM, so expect those to be the tail to look at, still far below 100 ms unless the Pi is much slower than expected.

NOT done / NOT timed (the script says so too): the YOLO detector, camera and sonar nodes, ROS 2 overhead, and everything that needs MuJoCo or scipy (R4/R5 scripted grasps, R8 trajectories, IK in `grasp_bench`): the README limits this script to numpy and onnxruntime, and those parts run on the Pi only as dev's closed-form IK, which is timed. No policy exists to time (the RL items R9-R13 and R21 are paused), so the ONNX part is untested on a real model; the tests only check that a missing file is reported as an error and does not stop the run. A concurrent detector at 4 Hz will slow the Pi's cores; run once idle and once with the detector running (`--note "detector running"`).

Real robot (README rule 9): a Pi 5 with numpy, onnxruntime and pyyaml, nothing else. Biggest risk: the idle-Pi number is optimistic when the detector, camera and ROS run next to it.

Reproduce: `cd research && python3 pi_bench.py --note "idle"` on the Pi; the dry run is the same command on the VM.


## R22: end to end (nav_bench v2, SIM ONLY, nothing retuned, TEST seeds run once, run 1 of 1)

Result in two sentences: stacking the best layer of every area takes dev from 0.61 to 1.07 items per minute (paired +0.46, interval 0.38-0.55; 45 percent to 79 percent of all items collected in 10 minutes; collisions per episode 17.8 to 1.5), and the gain is NOT the sum of the parts: the gyro pose (-0.30 when removed) and the item memory (-0.11) keep their value inside the stack, while the search pattern, the potential field and the tight stop rule add no clear items per minute once the others are there (the potential field still removes about 9 collisions per episode). Even the full stack, with every pick that has an item in the pick zone counted as a success, would only turn about 0.14 items per minute into grasped items if the R4 grasp success curve (an upper bound: oracle yaw, first try) is applied to where the items end up, so the grasp, not the navigation, is what limits pickups in the sim.

What was run (`research/nav_bench/method_stack.py`, `python3 -m nav_bench.run --method 'stack:...'`; rows by `research/r22_sweep.sh tune|test`, tables by `research/r22_report.py`, output in `research/results/r22/`; tests in `research/tests/test_stack.py`). Dev's `BehaviorMachine`, `SafetyStage`, approach, blind drive and pick are the pinned dev snapshot and unchanged. The layers are exactly the ones earlier items measured, with the settings those items chose on TUNE seeds; nothing was retuned for the stack and no TUNE seed was used except a 2-seed sanity run (`tune_tables.md`):
* pose: `pose=gyro` (R20 `trk:gyro`, 2 s standstill at the start charged to the row) or `odom`.
* search: `square` = R14 `expanding_square` (dev's row spacing), or `belief` (R15 belief map without the find bump), or `lawn` = dev's lawnmower.
* order: `nearest` = R16 `order:nearest,ms=2`, or `none`. The goal is driven to by `GoalSearch`, a wrapper that makes any search object go to a remembered item (R16 did this only for the lawnmower).
* avoid: `potfield` = R17 `local:potfield,k_rep=0.016,mem=2` or `dev` = dev's stop, slow and spin rules.
* appr: `tight` = dev's `blind_tolerance` 0.01 and `blind_lateral_tolerance` 0.015 (R19), or `dev`. R19's `lat=1` (use the pose at the time of the picture) is NOT in the stack, so this row is not the R19 row.
`stack:pose=odom,search=lawn,order=none,avoid=dev,appr=dev` equals `dev_baseline` (tested). The dev row used for the stack rows was rerun with the current code (729 of 1631, 0.61 items/min); R14, R16 and R17 rows in the table are the CSVs of their own items (paired against the dev row of that time, 732 of 1631), R19 and R20 against the rerun, which equals their own dev row.

Results (TEST seeds, 120 episodes per row, items per minute with the 95 percent interval over episodes; full table `research/results/r22/tables.md`):

| Row | items/min | paired vs dev | collisions/ep |
|---|---|---|---|
| dev_baseline | 0.61 (0.53-0.68) | - | 17.8 |
| FULL stack | 1.07 (0.97-1.17) | +0.46 (0.38-0.55) | 1.5 |
| full without pose (odom) | 0.77 (0.69-0.84) | +0.16 (0.09-0.23) | 1.6 |
| full without item memory | 0.96 (0.88-1.05) | +0.35 (0.28-0.43) | 2.4 |
| full without search (dev lawnmower) | 1.02 (0.93-1.12) | +0.42 (0.34-0.49) | 2.1 |
| full without avoidance (dev rules) | 1.05 (0.96-1.15) | +0.44 (0.36-0.52) | 10.7 |
| full without the tight stop rule | 1.07 (0.98-1.17) | +0.47 (0.39-0.55) | 2.5 |
| full with belief search instead of the square | 1.07 (0.97-1.17) | +0.46 (0.39-0.54) | 1.6 |

What each layer adds inside the stack (full minus the row without it, paired, items/min): gyro +0.30 (0.23-0.38), item memory +0.11 (0.05-0.17), square search +0.05 (-0.01-0.11), potential field +0.02 (-0.03-0.07), tight stop rule 0.00 (-0.05-0.04). Alone on dev the same layers gave +0.20, +0.14, +0.20, +0.24 and -0.01. The full stack beats every single layer alone on dev by +0.22 (potential field, the best single layer) to +0.48 (0.16-0.29 and 0.40-0.56). By layout the full stack is above dev everywhere (open yard 1.29 against 0.90, yard with obstacles 0.80 against 0.48, walls and corners 1.11 against 0.42, corridor 1.09 against 0.64).

How to read it: the layers overlap. Search patterns, the potential field and the memory all mostly fix the same thing, wasted time from odometry drift and wedging against obstacles, and the gyro removes most of that drift; once it is there, the other layers find less to fix. Belief and square search are indistinguishable in the stack (same 1287 collected by coincidence; collisions and coverage differ slightly). Where a layer clearly matters is safety rather than speed: dev's own rules with the rest of the stack collide 10.7 times per episode, the potential field 1.5.

Grasp link (not simulated in nav_bench, which grasps with 100 percent success when the item is in the pick zone): the column "grasp-adjusted items/min" applies R4's `scripted_yaw_aligned` first-try success against position error (161, 113, 53, 34 of 420 at 0, 1, 2, 3 cm, held at the 3 cm value beyond) to the true item position at every pick (`pick_errors`). It is an UPPER bound (oracle yaw, first try, picks on a false detection count as zero) and exists only for rows that log `pick_errors` (R19, R20, R22 rows): dev 0.07 (0.06-0.08), gyro alone 0.13, full stack 0.14 (0.13-0.16), full without the tight stop rule 0.15 (0.14-0.17). So the stack roughly doubles the grasp-adjusted rate, the stop rule gives nothing measurable on top, and nothing in navigation brings it near the 1.07 items per minute that reach the pick zone.

NOT done: (1) no grasp method swapped inside the loop (grasp_bench and nav_bench are not coupled; only the upper-bound curve above); (2) the layers were not retuned together (for example potfield gap or memory with the gyro pose, square spacing with item memory); (3) R19's `lat=1`, a stop-and-relook, the R15 find bump, R18 global planning (no gain alone) and tags (R20: need a jump-free correction first) are not in the stack; (4) only leave-one-out rows, so interactions between two layers are not separated; (5) 10 TEST seeds, intervals over episodes only; (6) Pi 5 compute of the stack was not timed (R24).

Real robot (README rule 9): an IMU gyro with a short standstill for the bias (IMU model not confirmed, TODO: Bryan), the 8 sonars, camera and detector as dev, and a Pi 5 that runs the detector at 4 Hz plus the item memory, search and potential field (not timed; the sim assumes 5 Hz). Biggest sim-to-real risks: the 0.85 turning-loss factor and the gyro noise are assumptions, so the gyro's value could be smaller or larger; the sonar cone and dropout model; and the detector range curve and false hits, which the item memory trusts after 2 sightings.

Proposed for `dev`, for Bryan to approve (nothing was changed on dev): use an IMU yaw (the largest gain, needs the IMU wired and a bias calibration), then item memory (+0.11), then a potential-field avoidance if collisions matter more than speed. Search pattern and the tight stop rule have no measured benefit in the stack.

Reproduce: `bash research/r22_sweep.sh test; python3 research/r22_report.py test` (about 30 minutes on 2 cores), plus `python3 -m nav_bench.run --method dev_baseline --seeds test --out research/results/r22/test_dev.csv` for the dev row.


## R20: position tracking (nav_bench v2 + `sensors.py`, SIM ONLY, sensor error levels ASSUMED, TEST seeds run once, run 1 of 1)

Result in two sentences: a gyro is the one addition that clearly helps (items per minute 0.61 to 0.80, paired +0.20 (0.14-0.26); mean position error 2.29 m to 0.54 m, return-to-item error after 120 s 1.71 m to 0.46 m), and GPS adds nothing on top of it (0.80, paired +0.19) with a plain receiver error of about 1.5 m. Floor tags and VO lower the position error much further (gyro+tags8 0.36 m, modelled VO 0.13 m) but did NOT raise items per minute above the gyro row (paired against gyro: tags -0.06 to -0.10, VO -0.07, intervals just below zero), so a smaller pose error is not enough by itself and I did not find out why.

What was run (`research/nav_bench/sensors.py`, `tracking.py`, `method_tracking.py`; `python3 -m nav_bench.run --method trk:gyro+tags`; rows by `research/r20_sweep.sh tune|test`, tables by `research/r20_report.py`, output in `research/results/r20/`). Dev's `BehaviorMachine`, `SafetyStage`, search, avoidance, approach and pick are the pinned dev snapshot and are unchanged; the ONLY change per row is the pose they are given: an extended Kalman filter over (x, y, yaw) in the odom frame, fed the wheel-odometry increments plus the sources named in the row. `trk:odom` is dev's behavior on raw odometry and reproduces `dev_baseline` exactly (tested); its row here is the baseline, because the committed `dev_baseline` CSV is from an older snapshot (checked: the unmodified sim and the new sim give the same episode). Sensors draw from their own random stream and exist only for methods that ask for them, so no earlier row changes.

Sensor models (every level is an assumption, none is measured; IMU model, GPS module, tag size and the camera's tag range are TODO: Bryan):
* gyro: true yaw rate (it sees the skid-steer turning loss that the wheels cannot: the sim turns 0.85 times what the wheels say) + bias (start 0.3 deg/s, walk 1e-4 rad/s per sqrt s) + white noise. The filter learns the bias while the wheels stand still; the robot stands still for the first 2 s of every row that uses the gyro (charged to the row, 2 of 600 s).
* gps: plain receiver, 1 Hz, error = slow part (1.5 m, 60 s correlation) + 0.3 m white, in the odom frame. The start pose in the arena is assumed known (the robot is placed on a mark); a real GPS gives no heading, so a start heading from a mark or a compass would be needed.
* tags: flat tags on the floor at the 4 corners (`tags`) or corners plus side middles (`tags8`), 0.5 m in from the edge, surveyed to 3 cm. Seen only inside the camera's real floor footprint (the dev camera model, margin 0.05), within 3 m, 80 percent per picture, base_link position with 2 cm + 3 percent of the range noise, delivered after the detector's 0.2 s delay (the filter applies the correction using its own estimate from the time of the picture). Benches and walls do not hide tags.
* vo: MODELLED, not implemented. Distance and yaw change of each 0.1 s interval from the true motion with a per-episode scale error (1.5 percent), 1 percent distance noise, 2 percent yaw noise, and a 50 percent dropout when the robot turns faster than 0.8 rad/s (then the filter uses the wheels for that interval). This is the least trustworthy row: it assumes a visual odometry that works on the yard floor.
* Filter noise levels follow these models and were NOT tuned on results (the TUNE run was a sanity check on 2 seeds, 24 episodes per row; nothing changed after it). GPS update noise 2 m (inflated for the correlated error); chi-square gate 9.21 on GPS and tags.

Metrics (logging only, the method never sees them): every 5 s the error of the pose the method was GIVEN (raw odometry for `odom`) against the true pose in the odom frame; position error mean/max/final, yaw error, and the return-to-item error at a lag L = the mean over times of |e(t+L) - e(t)|, which is how far a robot that remembers a spot at time t and drives back to it at t+L misses it (the constant part of the error cancels). Items per minute and coverage are the usual nav_bench metrics (coverage is the true camera coverage).

TEST (10 TEST seeds, 120 episodes per row, run once; intervals over episodes; paired = same world and seed against `odom`):

| row | items/min | collected | paired vs odom | coverage | collisions/ep |
|---|---|---|---|---|---|
| `trk:odom` | 0.61 (0.53-0.68) | 729/1631 | - | 0.71 | 17.8 |
| `trk:gyro` | 0.80 (0.72-0.89) | 966/1631 | +0.20 (0.14-0.26) | 0.83 | 16.4 |
| `trk:gps` | 0.63 (0.57-0.70) | 759/1631 | +0.03 (-0.03 to 0.08) | 0.81 | 17.0 |
| `trk:gyro+gps` | 0.80 (0.72-0.88) | 959/1631 | +0.19 (0.13-0.25) | 0.82 | 15.8 |
| `trk:gyro+tags` (4) | 0.71 (0.63-0.78) | 851/1631 | +0.10 (0.05-0.16) | 0.78 | 13.8 |
| `trk:gyro+tags8` | 0.74 (0.67-0.82) | 894/1631 | +0.14 (0.08-0.19) | 0.80 | 13.4 |
| `trk:gyro+gps+tags` | 0.72 (0.64-0.80) | 862/1631 | +0.11 (0.05-0.17) | 0.79 | 14.2 |
| `trk:vo` (modelled) | 0.74 (0.66-0.82) | 884/1631 | +0.13 (0.07-0.19) | 0.77 | 13.8 |
| `trk:gyro+vo` (modelled) | 0.74 (0.66-0.82) | 891/1631 | +0.13 (0.08-0.19) | 0.77 | 16.7 |

Pose error and return-to-item error (m; yaw in degrees; the full table with intervals and the by-layout table are in `research/results/r20/tables.md`):

| row | mean position error | final | mean yaw error | return error after 30 s | 120 s | 300 s |
|---|---|---|---|---|---|---|
| odom | 2.29 | 3.59 | 26.8 | 0.69 | 1.71 | 2.68 |
| gyro | 0.54 | 1.13 | 6.2 | 0.17 | 0.46 | 0.80 |
| gps | 1.20 | 1.78 | 21.5 | 0.67 | 1.43 | 1.70 |
| gyro+gps | 0.62 | 1.14 | 6.7 | 0.25 | 0.62 | 0.89 |
| gyro+tags | 0.40 | 0.88 | 4.0 | 0.15 | 0.38 | 0.58 |
| gyro+tags8 | 0.36 | 0.85 | 3.8 | 0.12 | 0.31 | 0.55 |
| gyro+gps+tags | 0.55 | 0.98 | 5.0 | 0.20 | 0.53 | 0.89 |
| vo (modelled) | 0.13 | 0.23 | 1.0 | 0.04 | 0.11 | 0.18 |
| gyro+vo | 0.32 | 0.61 | 5.4 | 0.11 | 0.29 | 0.47 |

What the numbers say, and what they do not:
* Raw wheel odometry is wrong mostly in yaw (26.8 degrees mean error): the sim's skid-steer turns 15 percent less than the wheels report, and a position error follows from the heading error. A gyro removes most of it (6.2 degrees). That is the largest, clearest step, and the gyro row is also the best row in items per minute and coverage (0.71 to 0.83).
* GPS alone barely helps (paired +0.03, not clear): it corrects position but not the heading, and its own error (1.5 m) is as large as the drift it fixes in a 8 x 8 m yard. On top of the gyro it makes the pose worse (0.54 to 0.62 m mean error; items/min unchanged). A plain GPS is no help in a yard this small; RTK was not modelled.
* Tags lower the error (0.54 to 0.40 m with 4, 0.36 m with 8) but items per minute are below the gyro row (-0.10 and -0.06 paired against gyro, intervals -0.15 to -0.04 and -0.11 to -0.01). The VO rows have the smallest errors and also stay at 0.74. So in this sim a smaller pose error does not give more items. I did not test why. Two candidates, both unchecked: the tag and GPS corrections move the pose in jumps that disturb dev's waypoint following; and the 2 s standstill plus a different turn behaviour may matter. Do not read "tags hurt" as a result: it may be a property of how dev's behavior takes a pose that jumps.
* The error is largest in `open_yard` and `yard_obstacles` for odometry (3.59 and 2.69 m) because long straight rows and many turns accumulate drift; walls and corridors are lower (1.08 and 1.80 m); I did not check why.
* Return-to-item (what R16's item memory would see): after 120 s odometry misses by 1.71 m, a gyro by 0.46 m, gyro+tags8 by 0.31 m. The robot's pick zone is 0.21 m long and 0.2 m wide, so only the modelled VO (0.11 m at 120 s) stays inside it for two minutes; every real source here would still need the camera to find the item again.

Needs on the real robot: wheel encoders (the drive node has them); a calibrated gyro (IMU model and axis TODO: Bryan); a start mark with known heading for any absolute source; GPS only helps with a better receiver than the one modelled; tags (NOT owned: print 4-8 tags of a known size, survey them, measure the camera's real detection range on the floor); VO needs an implementation and a timing on the Pi 5 (NOT done; `research/pi_bench.py` of R24 is the place). Biggest sim-to-real risk: the gyro bias and the skid-steer turn ratio (0.85 is an assumption from `SimParams`, the real value decides how much the gyro gains) and the whole VO model.

Not done (no second run is planned; the item is ticked): a real VO or SLAM implementation (the VO row is a noise model); wheel-slip detection from motor current; a magnetometer for the start heading; RTK GPS; tags occluded by benches; tuning the filter or the tag layout; the open question above of why tags and VO do not raise items per minute (try logging pose jumps against the waypoint controller). Every number above is SIM ONLY.

## R19: final approach into the pick zone (nav_bench v2, SIM ONLY, TUNE seeds for one setting per law and the relook gate, TEST seeds run once, run 1 of 1)

Result in two sentences: tightening dev's own stop rule (`blind_tolerance` 0.03 to 0.01 m, `blind_lateral_tolerance` 0.05 to 0.015 m) is the only change that clearly improves where the item ends up, with no clear change in items per minute: picks that finish within 2 cm of the stand-off point go from 0.06 (0.04-0.08) to 0.26 (0.23-0.29), within 3 cm from 0.32 to 0.58, the median radial error from 3.5 to 2.7 cm, and false picks fall by 0.84 per episode (-1.34 to -0.35), while items per minute stay at 0.60 against 0.62 for dev with `seen_pose` (paired -0.03, -0.08 to +0.02); replacing dev's steering with turn-then-drive, a polar controller or pure pursuit lowers items per minute clearly (paired -0.08, -0.08, -0.12 against dev with `seen_pose`, intervals -0.13 to -0.03, -0.14 to -0.03, -0.17 to -0.07) and only turn-then-drive also puts more picks within 3 cm (0.57, 0.53-0.60). A PID on the image error (paired -0.02, -0.06 to +0.03) and a stop-and-relook that keeps only detections of the same item (+0.01, -0.03 to +0.06) make no clear difference; the first relook (no gate) halved items per minute (0.30), and driving blind from the first sighting is clearly worse (0.37, 8.8 false picks per episode).

What was run (`research/nav_bench/approach.py`, `method_approach.py`; `python3 -m nav_bench.run --method appr:polar,ka=3,lat=1`, rows and settings in `research/r19_pick.py`, tables by `research/r19_report.py`). Dev's `BehaviorMachine`, `SafetyStage`, search, sonar avoidance rules, the blind-stretch trigger and give-up limits, pick and recover are the pinned dev snapshot. What `ApproachMethod` changes, per row:
1. `law`: the twist in APPROACH and BLIND (`dev` = dev's own; `turn` = stop, turn until the item is within `tol` rad of straight ahead, then drive straight, turn again above 0.25 rad; `polar` = Aicardi controller to the stand-off pose, rho and alpha from the stand-off point, beta from the approach direction fixed at the first sighting, `k_rho` 0.8, `k_beta` -0.4, `ka` set; `pursuit` = pure pursuit along the line that ends at the stand-off point, look-ahead `ld`, turn in place if the look-ahead point is behind or beyond 1 rad; `pid` = PID on the detector's normalized horizontal error in APPROACH only, `kp` 2, `ki` 0.2, `kd` set, BLIND stays dev's). Speeds are dev's (`approach_speed` 0.2, `blind_speed` 0.12), the twist is scaled by dev's front-sonar rule (dev's avoid turn is kept when that rule says stop) and dev's safety stage comes last. The item position comes from the detector's `base_x`, `base_y`; dev's arrival test (item within `blind_tolerance` of `blind_pick_x` 0.48 m and `blind_lateral_tolerance` sideways) decides when PICK starts for every row, and every law ends with dev's turn-in-place correction.
2. `lat=1`: item position converted with the pose at the time of the picture (now minus 0.2 s, the sim's detector delay; the Pi 5 measured 0.257 s). Dev's real node does this with `seen_pose` (`behavior_node._on_target`), but `dev_baseline` in nav_bench never did, so `lat=0` is the baseline every earlier R-item used (`appr:dev,lat=0` reproduces `dev_baseline` episode for episode, tested) and `lat=1` is dev as deployed. All other rows use `lat=1`.
3. `relook=3`: on entering BLIND stop, wait 0.5 s, take the median of 3 new detections (at most 2 s), drive from that estimate. `gate`: keep only detections within `gate` of the estimate held at the stop. `tolx`/`ltol`: dev's `blind_tolerance` and `blind_lateral_tolerance` ("tight stop" = 0.01 and 0.015). `trig`: `blind_trigger_floor_y` (dev 0.90, here 0.80 = blind stretch starts earlier, farther away). `full=1`: blind from the first sighting (trigger 0, limits raised to 4 m and 60 s). `bspeed`: `blind_speed` 0.2.
4. The metric (new in the sim, logging only, no random numbers, nothing the methods see): the TRUE position of the remaining item nearest to (0.48, 0) in base_link when each pick finishes (the robot has stood still for the pick, so wheel coast is over); picks with no item within 1 m (a pick on a false detection) are counted as false picks and are not in the pick-error table. The sim's own accept test (item inside 0.35-0.56 m ahead and 0.10 m sideways, evaluated when the pick starts) is unchanged, so items per minute are not affected by the new log.
Budget: each law has one setting with two values (same budget), chosen by the root-mean-square pick error over the first 2 TUNE seeds (24 episodes): `turn` tol 0.05, `polar` ka 3, `pursuit` ld 0.6, `pid` kd 0.3; the relook gate 0.10 or 0.25 m the same way (0.10). RMS is dominated by a few picks of the wrong item, so the TEST tables also give the median and the 90th percentile.

How the run went, for honesty: the first `relook` row was run on TEST before I looked at why it halved items per minute. One episode (a TEST seed) showed the cause: the detector reports ONE of the items in view per picture, so the three pictures taken while stopped could show different items and their median was a wrong position (1.29 m ahead instead of 0.62 m). I added the gate (a fix of the method, not a tuned number; its size was chosen on TUNE) and ran the two gated rows once on TEST; the ungated rows stay in the table as they were run. Nothing else was changed after the TEST rows were seen.

TUNE (first 2 TUNE seeds, 24 episodes per value, lat=1): RMS pick error in m, lower is better

| law | setting | values tried: RMS error m | chosen |
|---|---|---|---|
| turn | tol | tol=0.05: 0.0733, tol=0.12: 0.1635 | tol=0.05 |
| polar | ka | ka=1.5: 0.1496, ka=3.0: 0.1332 | ka=3 |
| pursuit | ld | ld=0.3: 0.1463, ld=0.6: 0.1254 | ld=0.6 |
| pid | kd | kd=0.3: 0.0573, kd=0.8: 0.1719 | kd=0.3 |
| relook 3 | gate m | gate=0.1: 0.0879, gate=0.25: 0.0911 | gate=0.1 |

TEST (10 TEST seeds, 120 episodes per row, run once; items/min with 95% over episodes):

| row | method name | items/min | collected | picks per episode | false picks per episode |
|---|---|---|---|---|---|
| dev_baseline (lat=0) | `appr:dev,lat=0` | 0.61 (0.53-0.68) | 729/1631 | 10.1 | 3.9 |
| dev + seen_pose | `appr:dev,lat=1` | 0.62 (0.55-0.69) | 747/1631 | 10.5 | 4.2 |
| turn | `appr:turn,tol=0.05,lat=1` | 0.54 (0.48-0.61) | 650/1631 | 8.9 | 3.5 |
| polar | `appr:polar,ka=3,lat=1` | 0.54 (0.48-0.60) | 648/1631 | 9.8 | 4.3 |
| pursuit | `appr:pursuit,ld=0.6,lat=1` | 0.50 (0.44-0.56) | 601/1631 | 9.4 | 4.4 |
| pid | `appr:pid,kd=0.3,lat=1` | 0.61 (0.53-0.68) | 726/1631 | 9.9 | 3.8 |
| dev, tight stop | `appr:dev,lat=1,tolx=0.01,ltol=0.015` | 0.60 (0.52-0.67) | 714/1631 | 9.4 | 3.4 |
| dev, relook 3 (first version, no gate) | `appr:dev,lat=1,relook=3` | 0.30 (0.26-0.35) | 365/1631 | 6.7 | 3.6 |
| dev, relook 3, tight stop (first version, no gate) | `appr:dev,lat=1,relook=3,tolx=0.01,ltol=0.015` | 0.29 (0.25-0.33) | 353/1631 | 6.2 | 3.3 |
| dev, blind from 0.80 | `appr:dev,lat=1,trig=0.8` | 0.68 (0.60-0.75) | 810/1631 | 10.8 | 4.0 |
| dev, blind from first sight | `appr:dev,lat=1,full=1` | 0.37 (0.32-0.42) | 440/1631 | 12.5 | 8.8 |
| dev, blind speed 0.2 | `appr:dev,lat=1,bspeed=0.2` | 0.63 (0.56-0.70) | 753/1631 | 10.9 | 4.6 |
| dev, relook 3, gated | `appr:dev,lat=1,relook=3,gate=0.1` | 0.63 (0.56-0.71) | 761/1631 | 9.9 | 3.5 |
| dev, relook 3, gated, tight stop | `appr:dev,lat=1,relook=3,gate=0.1,tolx=0.01,ltol=0.015` | 0.60 (0.52-0.67) | 714/1631 | 9.2 | 3.2 |

Paired difference in items/min against dev_baseline (lat=0) (same world and seed):

| row | items/min | false picks per episode |
|---|---|---|
| dev + seen_pose | +0.02 (-0.03 to +0.06) | +0.31 (-0.17 to +0.79) |
| turn | -0.07 (-0.11 to -0.02) | -0.46 (-0.95 to +0.03) |
| polar | -0.07 (-0.12 to -0.01) | +0.40 (-0.04 to +0.84) |
| pursuit | -0.11 (-0.16 to -0.06) | +0.42 (-0.03 to +0.86) |
| pid | -0.00 (-0.05 to +0.05) | -0.15 (-0.56 to +0.26) |
| dev, tight stop | -0.01 (-0.07 to +0.04) | -0.53 (-0.96 to -0.11) |
| dev, relook 3 (first version, no gate) | -0.30 (-0.36 to -0.24) | -0.29 (-0.74 to +0.15) |
| dev, relook 3, tight stop (first version, no gate) | -0.31 (-0.38 to -0.25) | -0.68 (-1.17 to -0.20) |
| dev, blind from 0.80 | +0.07 (+0.01 to +0.12) | +0.08 (-0.40 to +0.57) |
| dev, blind from first sight | -0.24 (-0.30 to -0.18) | +4.87 (+4.15 to +5.59) |
| dev, blind speed 0.2 | +0.02 (-0.03 to +0.07) | +0.66 (+0.11 to +1.21) |
| dev, relook 3, gated | +0.03 (-0.02 to +0.07) | -0.41 (-0.89 to +0.07) |
| dev, relook 3, gated, tight stop | -0.01 (-0.06 to +0.04) | -0.73 (-1.22 to -0.25) |

Paired difference in items/min against dev + seen_pose (same world and seed):

| row | items/min | false picks per episode |
|---|---|---|
| dev_baseline (lat=0) | -0.02 (-0.06 to +0.03) | -0.31 (-0.79 to +0.17) |
| turn | -0.08 (-0.13 to -0.03) | -0.77 (-1.24 to -0.30) |
| polar | -0.08 (-0.14 to -0.03) | +0.09 (-0.46 to +0.64) |
| pursuit | -0.12 (-0.17 to -0.07) | +0.11 (-0.43 to +0.65) |
| pid | -0.02 (-0.06 to +0.03) | -0.46 (-0.98 to +0.06) |
| dev, tight stop | -0.03 (-0.08 to +0.02) | -0.84 (-1.34 to -0.35) |
| dev, relook 3 (first version, no gate) | -0.32 (-0.38 to -0.26) | -0.60 (-1.07 to -0.13) |
| dev, relook 3, tight stop (first version, no gate) | -0.33 (-0.39 to -0.27) | -0.99 (-1.56 to -0.43) |
| dev, blind from 0.80 | +0.05 (+0.00 to +0.10) | -0.23 (-0.70 to +0.25) |
| dev, blind from first sight | -0.26 (-0.32 to -0.20) | +4.56 (+3.81 to +5.30) |
| dev, blind speed 0.2 | +0.00 (-0.04 to +0.05) | +0.35 (-0.13 to +0.83) |
| dev, relook 3, gated | +0.01 (-0.03 to +0.06) | -0.72 (-1.22 to -0.21) |
| dev, relook 3, gated, tight stop | -0.03 (-0.07 to +0.02) | -1.04 (-1.56 to -0.52) |

PICK POSE ERROR: true item position in base_link when a pick finishes, against the stand-off point (0.48, 0), over picks with an item within 1 m (picks on a false detection are not in this table). ex = forward, ey = sideways (left +) mean in cm; radial error in cm; share within 1 / 2 / 3 cm; "R4 upper bound" = mean R4 `scripted_yaw_aligned` success at that radial error (held at the 3 cm value beyond 3 cm):

| row | picks | mean ex | mean ey | RMS | median | 90th pct | <= 1 cm | <= 2 cm | <= 3 cm | outside sim pick window | R4 upper bound |
|---|---|---|---|---|---|---|---|---|---|---|---|
| dev_baseline (lat=0) | 792 | -1.9 | -3.4 | 13.6 | 3.7 | 8.8 | 0.03 (0.02-0.04) | 0.11 (0.09-0.13) | 0.34 (0.31-0.37) | 62 | 0.102 |
| dev + seen_pose | 782 | +1.3 | -1.9 | 13.5 | 3.5 | 6.5 | 0.00 (0.00-0.01) | 0.06 (0.04-0.08) | 0.32 (0.29-0.36) | 34 | 0.092 |
| turn | 691 | +1.5 | +0.5 | 15.6 | 2.9 | 6.4 | 0.01 (0.00-0.02) | 0.15 (0.12-0.18) | 0.57 (0.53-0.60) | 41 | 0.105 |
| polar | 721 | +0.5 | -0.1 | 18.8 | 4.8 | 9.4 | 0.00 (0.00-0.01) | 0.02 (0.01-0.04) | 0.15 (0.12-0.18) | 62 | 0.086 |
| pursuit | 651 | +0.9 | -0.2 | 18.3 | 4.2 | 8.1 | 0.00 (0.00-0.01) | 0.02 (0.01-0.03) | 0.12 (0.10-0.15) | 45 | 0.084 |
| pid | 763 | +1.5 | -1.8 | 13.7 | 3.5 | 6.4 | 0.00 (0.00-0.01) | 0.06 (0.05-0.08) | 0.33 (0.30-0.37) | 37 | 0.092 |
| dev, tight stop | 751 | +0.3 | -1.9 | 11.3 | 2.7 | 6.7 | 0.04 (0.03-0.06) | 0.26 (0.23-0.29) | 0.58 (0.55-0.62) | 36 | 0.119 |
| dev, relook 3 (first version, no gate) | 418 | -2.6 | -3.3 | 22.5 | 3.7 | 23.8 | 0.00 (0.00-0.01) | 0.07 (0.05-0.10) | 0.29 (0.25-0.34) | 53 | 0.093 |
| dev, relook 3, tight stop (first version, no gate) | 396 | -2.8 | -3.4 | 21.5 | 2.8 | 23.9 | 0.05 (0.03-0.07) | 0.27 (0.23-0.31) | 0.55 (0.50-0.60) | 44 | 0.122 |
| dev, blind from 0.80 | 859 | +2.3 | -1.8 | 12.3 | 3.8 | 7.7 | 0.00 (0.00-0.01) | 0.05 (0.04-0.07) | 0.25 (0.22-0.28) | 48 | 0.090 |
| dev, blind from first sight | 813 | +0.8 | -0.5 | 22.3 | 9.2 | 23.3 | 0.00 (0.00-0.01) | 0.01 (0.01-0.02) | 0.06 (0.05-0.08) | 358 | 0.083 |
| dev, blind speed 0.2 | 802 | +1.0 | -2.7 | 16.5 | 3.5 | 7.2 | 0.00 (0.00-0.01) | 0.06 (0.04-0.08) | 0.34 (0.30-0.37) | 48 | 0.092 |
| dev, relook 3, gated | 797 | +0.6 | -2.2 | 15.1 | 3.4 | 6.6 | 0.00 (0.00-0.00) | 0.06 (0.05-0.08) | 0.35 (0.32-0.39) | 35 | 0.093 |
| dev, relook 3, gated, tight stop | 744 | +0.4 | -2.1 | 12.2 | 2.7 | 5.5 | 0.06 (0.05-0.08) | 0.31 (0.27-0.34) | 0.59 (0.56-0.63) | 30 | 0.128 |


What this says (SIM ONLY):
* Where the item ends up is limited by dev's stop rule, not by the steering law. Dev starts the pick as soon as the item is within 3 cm forward and 5 cm sideways of the aim point, so the 90th percentile error is 6-9 cm and only 6-11 percent of picks finish within 2 cm. A tight stop costs nothing in items per minute (the robot only creeps the last centimetres) and moves 26-31 percent of picks within 2 cm. Even then only 4-6 percent are within 1 cm and the median stays at 2.7 cm: what is left is the detector's position noise (pixel noise of 1 percent of the image at 0.7-2.7 m) and odometry, which no steering law removes.
* The grasp side matters more than this part: R4's best scripted grasp (`yaw_aligned`, ORACLE yaw) succeeds 0.38 at 0 cm error and 0.08 at 3 cm, so the "R4 upper bound" column moves only from 0.09 to 0.12-0.13 for the tight stop. Approach precision is a second-order gain until the grasp itself is better.
* Dev with `seen_pose` (`lat=1`) halves the sideways bias (-3.4 to -1.9 cm, forward -1.9 to +1.3 cm) and makes no clear difference in items per minute (+0.02, -0.03 to +0.06 against the old baseline).
* Turn-then-drive gives the most picks within 3 cm among the laws (0.57) and has no sideways bias (+0.5 cm), but loses 0.08 items per minute (probably the time of the in-place turns; not tested). Polar and pursuit have the largest errors (within 3 cm 0.15 and 0.12); a likely reason is that they fix the approach direction at the first sighting (1-2.7 m away, where the position noise is largest) while dev keeps re-aiming (not tested).
* Blind from 0.80 (an earlier hand-over) gives +0.05 (0.00 to +0.10) items per minute against dev with `seen_pose`: the interval touches 0, so it is not a clear difference; its pick error is a little larger (within 3 cm 0.25). Blind from the first sighting loses the target in turns and drives to nothing: 358 of 813 picks end outside the sim's pick window.
* Not tested because the camera cannot see the pick zone (README): any visual servoing in the last 0.69 m. That needs a camera change (R3).

What the real robot needs and the biggest sim-to-real risk: the tight stop needs nothing new (two values in `robot.yaml`) but it only helps if the real drive and odometry can stop within about 1 cm; the sim's wheel lag (0.25 s), skid-steer turn ratio (0.85) and odometry noise are assumptions, so the 1 cm target may be below the real robot's stopping repeatability, and the real stand-off point depends on the arm calibration (`blind_pick_x`, TODO Bryan). `lat=1` needs the detector to report `frame_age_s` (dev's node already uses it). The relook needs only the camera. Pi 5 compute: every law is a few arithmetic operations per 10 Hz tick.

Proposed change for `dev`, for Bryan to approve (nothing was changed on `dev`; features are frozen until Bryan says otherwise): `blind_tolerance: 0.01` and `blind_lateral_tolerance: 0.015` in `config/robot.yaml`, after a hardware test that the robot reaches them without hunting (stop-and-go in the last centimetres). Keep dev's steering; none of the laws beats it on items per minute.

NOT done: both tolerances were changed together (which of the two matters is not separated); one setting with two values per law; the approach with obstacles near the item and sonar avoidance in APPROACH (R17's layer was not combined, that is R22); a stop-and-relook before the blind trigger (only at its start); a larger tuning budget; the effect of detector noise and latency values other than the sim's (R23); real measurements of the stopping repeatability.

## R14: coverage patterns (nav_bench v2, SIM ONLY, TUNE seeds for spacing, TEST seeds run once, run 1 of 1)

Result in two sentences: with dev's approach, blind drive, avoidance and safety unchanged, three search paths beat the current
lawnmower in this sim: the expanding square (0.82 items/min, 0.74-0.89, against 0.61, 0.54-0.68, for dev; the intervals do not overlap),
frontier-based (0.80, 0.72-0.88, also clear of dev) and boustrophedon cells (0.78, 0.69-0.87, touching dev's interval at its edge). Spiral in, perimeter then rows and
the lawnmower at a tuned spacing are indistinguishable from dev (0.60-0.63), and random bounce sits between (0.70, overlaps both groups).

What was run (`research/nav_bench/patterns.py`, `method_patterns.py`; `python3 -m nav_bench.run --method pat:<pattern>[@spacing]`):
only `BehaviorMachine._search` is replaced, so every row differs from `dev_baseline` in the search path alone. Same area, 0.3 m edge margin, waypoint
tolerance and speed (0.2 m/s) as dev. Patterns:

* `lawnmower`: dev's own waypoints (a test checks they equal dev's); only the spacing is tuned.
* `spiral_in`: rectangular loops from the edge inward, ending at the centre.
* `expanding_square`: square spiral outward from the start pose (legs s, s, 2s, 2s, ...), points clipped into the area.
* `perimeter_rows`: one loop of the edge, then lawnmower rows inside it.
* `random_bounce`: a random heading, driven to the area edge, then a new heading (legs under 1 m redrawn).
* `frontier`: believed coverage grid (0.25 m cells, odometry pose, the camera wedge 1.5 m x 66 degrees); next waypoint = nearest unseen cell with a small turn penalty; the grid restarts when all is seen.
* `cells`: boustrophedon rows split into 0.5 m cells; cells where the front sonar saw something under 1.2 m ahead are marked occupied and skipped. This is a simple form: it skips a blocked cell but does not plan around it, dev's reactive avoidance still steers.

Tuning budget (rule 3): each pattern with a spacing was run at 1.0, 1.56 (dev's derived value) and 2.2 m on the first 2 TUNE seeds (24 episodes per value; `results/r14/tune_summary.csv`),
and the best items/min was used on TEST (ties go to the smaller spacing: lawnmower tied at 1.0 and 1.56, so 1.0 was used). Patterns without a spacing (`random_bounce`, `frontier`) had no tuning.
Two TUNE seeds are few: differences of 0.1 items/min between spacings are noise, so the spacing hardly matters here and was not studied further.
TEST: 10 seeds, run once per pattern (`results/r14/test_*.csv`); dev row from R1 v2.

| method | items/min (95%) | collected | coverage | outside s | distance m | turning rad | collisions | near miss | final err m |
|---|---|---|---|---|---|---|---|---|---|
| dev_baseline | 0.61 (0.54-0.68) | 732/1631 = 0.449 | 0.72 | 79 | 35 | 77 | 17.7 | 6.8 | 3.9 |
| lawnmower | 0.61 (0.53-0.68) | 727/1631 = 0.446 | 0.70 | 79 | 36 | 75 | 17.8 | 6.0 | 4.7 |
| spiral_in | 0.63 (0.56-0.70) | 755/1631 = 0.463 | 0.74 | 89 | 38 | 75 | 15.6 | 6.0 | 3.5 |
| expanding_square | 0.82 (0.74-0.89) | 978/1631 = 0.600 | 0.82 | 26 | 33 | 85 | 14.4 | 6.7 | 3.3 |
| perimeter_rows | 0.60 (0.53-0.67) | 724/1631 = 0.444 | 0.73 | 99 | 38 | 74 | 15.6 | 6.4 | 3.6 |
| cells | 0.78 (0.69-0.87) | 937/1631 = 0.574 | 0.79 | 50 | 35 | 85 | 16.4 | 5.3 | 4.3 |
| random_bounce | 0.70 (0.63-0.78) | 844/1631 = 0.517 | 0.75 | 65 | 35 | 81 | 15.8 | 6.6 | 3.9 |
| frontier | 0.80 (0.72-0.88) | 955/1631 = 0.586 | 0.81 | 52 | 33 | 91 | 17.8 | 6.5 | 3.7 |

Items per minute by layout (mean, 95% over 30 episodes):

| method | corridor | open_yard | walls_corners | yard_obstacles |
|---|---|---|---|---|
| dev_baseline | 0.52 (0.41-0.63) | 0.90 (0.76-1.05) | 0.45 (0.33-0.56) | 0.57 (0.44-0.70) |
| lawnmower | 0.64 (0.50-0.77) | 0.90 (0.74-1.06) | 0.40 (0.30-0.51) | 0.48 (0.37-0.60) |
| spiral_in | 0.59 (0.45-0.73) | 0.92 (0.78-1.06) | 0.43 (0.33-0.53) | 0.58 (0.45-0.71) |
| expanding_square | 0.72 (0.58-0.86) | 1.11 (0.94-1.27) | 0.83 (0.68-0.99) | 0.60 (0.49-0.72) |
| perimeter_rows | 0.59 (0.45-0.73) | 0.89 (0.76-1.01) | 0.43 (0.33-0.53) | 0.51 (0.38-0.64) |
| cells | 0.70 (0.54-0.86) | 1.02 (0.83-1.20) | 0.73 (0.57-0.89) | 0.67 (0.51-0.84) |
| random_bounce | 0.78 (0.62-0.94) | 0.88 (0.73-1.04) | 0.58 (0.47-0.68) | 0.57 (0.42-0.73) |
| frontier | 0.71 (0.56-0.87) | 1.01 (0.84-1.17) | 0.78 (0.62-0.94) | 0.68 (0.55-0.81) |

Why (hypotheses, NOT tested): (1) the dev lawnmower spends 79 s per episode outside the area against 26 s for the expanding square, because odometry turning loss (assumed 0.85) rotates its long rows; the expanding square makes short legs and clips them to the area. (2) The sim starts the robot near the arena centre
and keeps litter 0.8 m from the start, so a pattern that begins at the start and moves outward meets the nearest items first; this favours `expanding_square`, and the real field start may differ.
(3) `frontier` and `cells` use odometry-based coverage knowledge (and sonar for `cells`) to avoid rechecking, which helps most in walls_corners (0.78 and 0.73 against 0.45). In `yard_obstacles` every pattern is 0.48-0.68 and the intervals overlap, so no pattern is clearly best there.

Not done: a sweep over `search_speed` and waypoint tolerance, a pattern started from a corner against from the centre (hypothesis 2), real odometry drift (the sim's turning loss 0.85 is an assumption: R23), `cells` with real planning around obstacles (R18), search by belief (R15).
Real robot needs: wheel odometry (all), the front sonars (`cells`), a start at a known place in the search area (all; `expanding_square` needs the start to be inside it). Biggest sim-to-real risk: the assumed turning loss and the start position near the centre.
Nothing is proposed for dev: features are frozen until the field trials end; if Bryan wants it afterwards, `expanding_square` is the smallest change (one waypoint generator in `search_pattern.py`), and its real test is to run it and the lawnmower on the same marked field with the same litter.
Commands: `bash research/r14_sweep.sh` (about 25 min tune + 35 min test on 2 cores), `python3 research/r14_report.py`; tests `research/tests/test_patterns.py`.

## R15: search by belief map (nav_bench v2, SIM ONLY, TUNE seeds for choosing, TEST seeds run once, run 1 of 1)

Result in two sentences: a search that drives to the place with the most expected finds per second, using a map of what the camera has already looked at, collects 0.80-0.90 items/min
(95% intervals 0.72-0.98) against 0.61 (0.54-0.68) for dev's lawnmower, so it is clearly better than dev but no clear difference from R14's `expanding_square` (0.82, 0.74-0.89) or `frontier` (0.80, 0.72-0.88).
Adding "litter lies near the last find" helps a little (0.80 -> 0.90 overall, 0.86 -> 1.06 in the clustered litter sets, intervals overlap slightly), stop-and-scan against drive-and-look makes no clear difference (0.84 against 0.80, and 0.86 against 0.90 with the finds prior), and a wrong "litter collects at the edge" prior costs a little (0.76, no clear difference).

What was run (`research/nav_bench/belief.py`, `method_belief.py`; `python3 -m nav_bench.run --method belief:find=4,scan=1`): only `BehaviorMachine._search` is replaced, as in R14.
The search keeps a 0.25 m grid over the area. Each cell holds `prior * look`: the prior is 1 (plus a bump around every successful pick, plus an optional edge term), and `look` drops to `1 - p` when the camera floor view (the real footprint with its 0.69 m near limit, detection chance 0.90 up to 1.5 m falling to 0.35 at 2.8 m, copied from the sim as the method's own assumption) covers the cell.
Next waypoint = the point on a 0.75 m grid with the largest (expected finds from looking along the straight drive there) / (drive time at 0.2 m/s + turn time). When under 12 percent of the belief is left, everything is reopened (a new lap).
Variants: `find=G` adds a Gaussian bump (peak G, sigma 0.8 m) of prior at the pick spot (0.45 m ahead of the robot) and re-opens 70 percent of the look factor there; `scan=1` turns 360 degrees (odometry) at every waypoint at 0.6 rad/s, and counts the disc view in the score (about 10 s extra cost); `edge=E` adds `E * exp(-distance to edge / 0.7 m)` to the prior.

Tuning budget (rule 3): the four candidates (`belief`, `find=4`, `scan=1`, `find=4,scan=1`) and the edge test were each run on the first 2 TUNE seeds (24 episodes; the same budget R14 gave each spacing; `results/r15/tune_*.csv`). The best candidate on TUNE was `find=4,scan=1` (1.00 items/min against 0.85, 0.97, 0.90, edge 0.80), so that is the headline row. Then every variant was run once on the 10 TEST seeds, as ablations, not to choose again. `find=4` (no scan) came out better on TEST than the TUNE-chosen one; this is not used as a selection and the two overlap. The gain G=4 was set by hand and not tuned.
TEST (`results/r15/test_*.csv`, tables in `results/r15/test_tables.md`; dev and R14 rows are from R1 v2 and R14, same bench version):

| method | items/min (95%) | collected | coverage | outside s | distance m | turning rad | collisions | near miss | final err m |
|---|---|---|---|---|---|---|---|---|---|
| dev_baseline | 0.61 (0.54-0.68) | 732/1631 = 0.449 | 0.72 | 79 | 35 | 77 | 17.7 | 6.8 | 3.9 |
| expanding_square (R14) | 0.82 (0.74-0.89) | 978/1631 = 0.600 | 0.82 | 26 | 33 | 85 | 14.4 | 6.7 | 3.3 |
| frontier (R14) | 0.80 (0.72-0.88) | 955/1631 = 0.586 | 0.81 | 52 | 33 | 91 | 17.8 | 6.5 | 3.7 |
| belief | 0.80 (0.72-0.88) | 961/1631 = 0.589 | 0.83 | 23 | 34 | 87 | 15.9 | 6.7 | 3.1 |
| belief:find=4 | 0.90 (0.81-0.98) | 1074/1631 = 0.658 | 0.80 | 19 | 35 | 89 | 12.4 | 6.0 | 3.3 |
| belief:scan=1 | 0.84 (0.75-0.92) | 1003/1631 = 0.615 | 0.83 | 50 | 29 | 101 | 10.2 | 6.2 | 4.1 |
| belief:find=4,scan=1 (TUNE choice) | 0.86 (0.78-0.94) | 1034/1631 = 0.634 | 0.78 | 30 | 28 | 105 | 10.6 | 6.4 | 3.1 |
| belief:edge=2 | 0.76 (0.69-0.83) | 913/1631 = 0.560 | 0.81 | 34 | 34 | 85 | 16.4 | 6.7 | 3.9 |

By layout and by litter set: see `results/r15/test_tables.md`. In short: `find=4` is best in `walls_corners` (0.97, 0.78-1.17) and `yard_obstacles` (0.73), no variant differs clearly from `expanding_square` or `frontier` in any layout, and in the sparse litter sets everything sits at 0.40-0.42 (the robot rarely meets items, so what it remembers rarely matters).
Stop-and-scan drives 28-29 m against 34-35 and has 10-11 collisions against 12-16, but turns more (101-105 rad against 87-89): the time spent turning is what it pays for the fewer collisions.

Why (hypotheses, NOT tested): (1) the belief search is a frontier search with an expected-gain score, so it lands where `frontier` does (0.80 each); the extra it adds is the find-bump. (2) The find-bump only matters when litter is clustered, and the sim only has clusters in one of its three litter sets; real litter may or may not cluster. (3) The sim places litter uniformly, so the wall and bench priors cannot help here; `edge=2` shows what a wrong prior costs (small). Whether litter at the real field lies along edges is a question for photos of past runs, not for this sim.

Not done: obstacle and bench priors (the sim has no such bias, so a result would only say that the prior is wrong), learning the detector's range curve from the run itself (the method uses the sim's curve), tuning the bump gain, sigma and relook factor, a start in a corner (R14 hypothesis 2), a search that plans around obstacles (R18), real odometry drift (the sim's 0.85 turning loss is an assumption; the scan counts odometry yaw, so it really turns about 300 degrees).
Real robot needs: wheel odometry and the pick-success signal (both exist); a measured detection-range curve for the camera (the method assumes one); a known search area. Biggest sim-to-real risk: the clustering of real litter (the find-bump gain), and the odometry yaw during a scan. The compute is small (about 100 candidate waypoints per decision, a few ms with numpy; not measured on the Pi, R24 will).
Nothing is proposed for dev: features are frozen until the field trials end. If Bryan wants a smarter search afterwards, the smallest step is `expanding_square` (R14); the find-bump is the one idea here that is not already in R14, and its real test is to compare the lawnmower with the same lawnmower plus "revisit around the last find" on a field with a litter cluster.
Commands: `bash research/r15_sweep.sh` (about 6 min tune + 17 min test on 2 cores), `python3 research/r15_report.py`; tests `research/tests/test_belief.py`.

## R16: order of pickup (nav_bench v2, SIM ONLY, TUNE seeds for one shared setting, TEST seeds run once, run 1 of 1)

Result in two sentences: a robot that remembers every item the detector has reported and then goes for the nearest remembered one collects 0.74-0.76 items/min (95% intervals 0.66-0.84) against 0.61 (0.54-0.68) for dev, which forgets everything except what it sees now; the plain intervals overlap by a hair, but the same worlds and seeds paired give +0.13 to +0.15 items/min (intervals about +0.07 to +0.21), so the gain is real in the sim and comes from the memory.
Nearest first, a 2-opt tour and orienteering make no clear difference from each other (0.75, 0.76, 0.74), and "finish the row, then collect" is worse than dev (0.56, 0.48-0.64; paired -0.05, -0.12 to +0.02, so not clearly worse than dev, clearly worse than the other three).

What was run (`research/nav_bench/order.py`, `method_order.py`; `python3 -m nav_bench.run --method order:tour,ms=2`): dev's `BehaviorMachine` and `SafetyStage` are unchanged. The method keeps an item memory in the odometry frame: every valid detection (its `base_x`, `base_y` turned into odometry coordinates with the pose from 0.2 s earlier) is merged into an item if it is within 0.3 m of one, and an item counts once it has been reported `ms` times. An item that is in the camera image within 1.5 m on a frame with no detection at all gets a miss, 4 misses drop it, a sighting resets the count. When the behavior is searching, a policy picks a goal item among the confirmed ones and keeps it until it is picked, dropped, or 45 s have passed (then it is skipped for 60 s). While a goal is chosen: if it is inside the image, the behavior is given a target (the real detection when it is within 0.4 m of the goal, otherwise one built from the memory), so dev's own approach, blind stretch and pick run as always; if it is outside the image, the behavior gets no target and dev's search path is replaced by "turn, then drive at the item" (closer than 1.4 m: first go to a viewing point 1.3 m from the item, because the camera cannot see the first 0.69 m, then turn to face it). A finished pick removes the nearest item within 0.6 m of the pick spot. Policies: `nearest` (straight-line distance from the robot), `tour` (first item of a 2-opt open tour from the robot over all confirmed items), `orient` (the same tour, dropping the item whose removal saves the most time until the tour plus 15 s per item fits in the time left; 15 s is the sim's pick plus deposit plus stow, which the method is assumed to know), `row` (keep dev's lawnmower and suppress all detections until a waypoint is reached, then collect remembered items nearest first until none is left; with no detection for 10 s and no movement of 0.5 m, detections are let through for 10 s, see the finding below).
The goal is chosen once and kept (no re-planning mid-approach), so `tour` and `orient` differ from `nearest` only in which item they start with.

Tuning budget (rule 3): one shared setting for all four policies, `ms` (sightings before an item counts), 2 against 3, run with `nearest` on the first 2 TUNE seeds (24 episodes each, `results/r16/tune_*.csv`): `ms=2` 0.84 items/min (0.66-1.02) against 0.78 (0.58-0.98) for `ms=3`; the intervals overlap, 2 was taken because it was higher. Merge radius 0.3 m, 4 misses, 1.5 m view range, goal timeout 45 s and the viewing distance 1.3 m were set by hand and not tuned. Then each policy was run once on the 10 TEST seeds; the dev row is the R1 v2 file.
TEST (`results/r16/test_*.csv`, tables in `results/r16/test_tables.md`):

| method | items/min (95%) | collected | false picks | distance m | m per item | collisions | near miss | coverage |
|---|---|---|---|---|---|---|---|---|
| dev_baseline | 0.61 (0.54-0.68) | 732/1631 = 0.449 | 4.1 | 35 | 5.8 | 17.7 | 6.8 | 0.72 |
| order:nearest | 0.75 (0.67-0.83) | 898/1631 = 0.551 | 4.1 | 35 | 4.6 | 12.5 | 6.3 | 0.73 |
| order:tour | 0.76 (0.67-0.84) | 907/1631 = 0.556 | 3.9 | 34 | 4.5 | 12.6 | 7.2 | 0.74 |
| order:orient | 0.74 (0.66-0.82) | 891/1631 = 0.546 | 4.0 | 34 | 4.6 | 12.7 | 7.2 | 0.74 |
| order:row | 0.56 (0.48-0.64) | 670/1631 = 0.411 | 2.1 | 35 | 6.3 | 18.5 | 8.2 | 0.67 |

(false picks, distance, collisions, near misses are means per episode; "m per item" is total distance over total items.) Paired difference in items/min against dev, same world and seed, mean over 120 episodes: `nearest` +0.14 (+0.07 to +0.20), `tour` +0.15 (+0.08 to +0.21), `orient` +0.13 (+0.07 to +0.20), `row` -0.05 (-0.12 to +0.02); `nearest` beats dev in 53 percent of the episodes and loses in 27.
By litter set: the memory policies gain in clustered (0.66 -> 0.89-0.97) and dense (0.84 -> 0.96-1.00) litter and make no difference in sparse litter (0.33 -> 0.34-0.35, where the robot rarely sees two items at once). By layout: the largest gains are in `walls_corners` (0.45 -> 0.64-0.67) and `corridor` (0.52 -> 0.65-0.68); `open_yard` 0.90 -> 0.99-1.00 and `yard_obstacles` 0.57 -> 0.65-0.70 are inside each other's intervals. Full tables: `results/r16/test_tables.md`.

Why (hypotheses, NOT tested): (1) the gain is the memory, not the order: the detector in the sim reports one item per frame, so only a few items are confirmed at any time, and a tour over two or three points is nearly the same as nearest first. A test would be to give the sim a detector that reports every box (a benchmark change, so every row would have to be rerun) and to log how many confirmed items the memory holds. (2) Dev loses items because it forgets: an item that was seen, then dropped out of view while the robot approached another one, is found again only by luck of the search path; the memory goes back to it. (3) `row` loses because it spends the time between waypoints driving past items it has already seen, and because its collection trips start from the end of a row; it also suppresses the detections that free dev's search from obstacles.
Finding about dev, not about this item (for Bryan; `research/r16_wedge_check.py`, `results/r16/wedge_check.csv`): with the detector switched off, dev's search alone drives only 4.1 m and 2.7 m in 300 s in two dense `yard_obstacles` worlds (80 and 40 contacts), 12.8-18.8 m in three other obstacle or wall worlds (19-42 contacts), against 53 m and no contact in `open_yard` (6 episodes, `results/r16/wedge_check.csv`). In the first case (traced by hand, seed 1000) one front sonar reads 0.13 m and the robot spins at the obstacle without moving or skipping the waypoint, and `boxed_in_reverse_after` does not trigger because the spin is not refused. In normal runs a detection moves it away, which hides this. It is a sim result with the sim's contact and sonar models, not a measurement, but it is worth a look on the robot: run the search with the camera covered next to a bench. `order:row` hit exactly this before the release rule was added (0 items in a dense world).

Not done: the same policies on top of the R14/R15 search patterns (the best pattern with the best order is R22), a detector that reports every box, items of different value or difficulty (a crushed can is harder than an upright one), a memory that corrects its drift (R20: AprilTags, GPS), a re-plan during the approach, giving up on items that were near an obstacle, tuning the merge radius, miss count and goal timeout, a nearest rule by driving time (turning included) instead of straight distance, and a cap on the number of remembered items.
Real robot needs: odometry (exists), the pick result (exists), a detector that gives `base_x`, `base_y` for the item it is looking at (exists) and ideally for every item in the frame. Biggest sim-to-real risk: odometry drift and yaw loss move the remembered positions (the sim's turning loss of 0.85 is an assumption: R23), and false positives that last for seconds could become remembered items. Compute: a memory of tens of points and a tour over them, microseconds to milliseconds; not measured on the Pi (R24 will).

## R18: global planning on a sonar-built grid and on a drawn map (nav_bench v2, SIM ONLY, TUNE seeds for one setting, TEST seeds run once, runs 1 and 2 of 3, finished)

Result in two sentences: putting a grid planner (A*, Theta* or RRT*) between dev's search waypoints and R17's potential-field layer gives 0.88 items/min for each of them (intervals 0.80-0.96) against 0.85 (0.77-0.93) for the potential field alone, paired +0.03 to +0.04 with every interval including 0, so there is no clear difference between the planners, and none from adding a global planner; giving A* a drawn map of the walls and obstacles (exact geometry, aligned at the start pose, odometry drift left in) also makes no clear difference (0.88, paired +0.03, -0.01 to +0.08). The collisions per episode are 0.8-1.0 against 1.6 and the coverage is 0.88-0.90 against 0.87, but those paired intervals include 0 as well; D* Lite and hybrid A* are in the run 2 section below: no clear difference either.

What was run (`research/nav_bench/gridplan.py`, `method_global.py`; `python3 -m nav_bench.run --method glob:astar,inflate=0.30`):
1. `GlobalMethod` is the R17 method with `potfield` (`k_rep` 0.016) and 2 s of sonar memory, the settings R17 chose, so with no obstacle in the way it equals that row. Dev's `BehaviorMachine`, `SafetyStage`, approach, blind stretch, pick and recover are the pinned dev snapshot.
2. An evidence grid, 0.1 m cells, in the odometry frame (search area plus 2 m). Each new echo frees the cells along its ray (-0.3 per echo, floor -4) and marks the echo cell (+2, cap 6; occupied above 1). A no-echo reading clears only the first 1 m at -0.15, because the sim (and the real sensor) misses oblique walls and a miss must not erase a wall seen once. Unknown cells count as free. Sensor poses are the sim's guess (TODO: Bryan).
3. `map=prior` fills the grid before the episode from `info.prior_map` (new in the sim: `Episode._drawn_map`, True inside an obstacle or outside a walled arena, exact geometry, no litter) and still adds echoes. It is a best case: the map is perfect and the robot knows its start pose in it, so only odometry drift (about 18 percent over-report of every turn in this sim) misplaces it. A real map drawn by hand and a start pose set by hand would be worse than this; a localisation method is R20.
4. Only in SEARCH: the current search waypoint is `bm.search.target`. If the straight line from the robot to it crosses the grid inflated by the planning radius (0.30 m, see TUNE), plan a path (A*: 8-connected, no corner cutting; Theta*: line-of-sight parents; RRT*: 250 samples, step 0.8 m, rewire radius 1.6 m, seeded) and steer along it with the same turn-then-drive rule as dev's search toward a point 0.6 m ahead on the path. With a clear line the behavior's own twist passes through. The path is replanned when a cell on it becomes blocked, when the waypoint changes or after 3 s; a failed plan waits 3 s; a search is given up after 4000 expanded cells. No path: dev's twist is used. Dev's waypoint skip after 10 s without progress stays.
5. R17's local layer (swept-body check, escape) and dev's safety stage run after the path follower, as in R17.

Tuning budget (rule 3): each of the four variants was run at planning radius 0.30 and 0.40 m on the first TUNE seed (12 episodes per cell) and the better was kept (`results/r18/tune_*.csv`): A* 1.04 / 0.97, Theta* 0.95 / 0.92, RRT* 1.02 / 0.92, A* with a drawn map 0.92 / 0.84, so 0.30 m for all. 12 episodes per cell is little: differences below about 0.1 items/min are noise. Every other number was set by hand and not tuned.

TEST: each method once on the 10 TEST seeds (`results/r18/test_*.csv`; the dev and R17 rows are the existing v2 TEST files). Collisions, near misses and distance are means per episode.

| method | items/min (95%) | collected | collisions | near miss | distance m | coverage |
|---|---|---|---|---|---|---|
| dev_baseline | 0.61 (0.54-0.68) | 732/1631 = 0.449 | 17.7 | 6.8 | 35 | 0.72 |
| R17 potfield (mem 2) | 0.85 (0.77-0.93) | 1019/1631 = 0.625 | 1.6 | 1.4 | 41 | 0.87 |
| A*, radius 0.30 | 0.88 (0.80-0.95) | 1054/1631 = 0.646 | 0.8 | 0.9 | 46 | 0.90 |
| Theta*, radius 0.30 | 0.88 (0.81-0.96) | 1062/1631 = 0.651 | 1.0 | 0.8 | 47 | 0.90 |
| RRT*, radius 0.30 | 0.88 (0.80-0.96) | 1054/1631 = 0.646 | 0.9 | 0.7 | 45 | 0.88 |
| A* with a drawn map, radius 0.30 | 0.88 (0.80-0.96) | 1057/1631 = 0.648 | 1.6 | 0.7 | 45 | 0.90 |

Paired difference against R17 `potfield` in items/min (mean over 120 episodes, 95%): A* +0.03 (-0.02 to +0.08), Theta* +0.04 (-0.01 to +0.08), RRT* +0.03 (-0.02 to +0.08), A* with a drawn map +0.03 (-0.01 to +0.08). Collisions per episode: -0.8 (-2.0 to +0.4), -0.7, -0.7, -0.1 (all include 0). Full tables: `results/r18/tables.md`.

By layout (items/min; `open_yard` has no obstacle, so a path is never needed and every method is 0.90-0.91): `walls_corners` potfield 0.87 (0.72-1.01), A* 0.99 (0.84-1.14), Theta* 1.00, RRT* 1.00, A* with a drawn map 0.95; `corridor` 0.95, 0.94, 0.97, 0.96, 0.98; `yard_obstacles` 0.67, 0.69, 0.67, 0.65, 0.70. The only layout with a visible gap is `walls_corners` (+0.12 to +0.13), and its intervals overlap, so it is a hint to test with more seeds, not a result.

When is no global planner needed? In this sim, an extra planner changes nothing measurable in the open yard (no obstacle), the corridor (local avoidance plus the straight waypoint rows already work) and the bench yard. The R17 local layer is what removed the collisions; the paths only matter, if at all, behind the interior walls of `walls_corners`.

How often it engaged (a one-episode probe on TEST seed 2000, `dense`, A*, NOT a result row): the planner steered 858 of 1276 guarded search ticks in `walls_corners` (44 plans, 2 with no path), 613 of 736 in `yard_obstacles` (29 plans) and 184 of 3049 in `corridor` (78 plans, 66 with no path; the cause was not checked, probably the 4000-cell search limit or waypoints beside the walls). So the corridor row is mostly the R17 behavior.

Cost in this container (not the Pi 5, R24; `python3 research/r18_timing.py`, 140 x 140 cells, one wall): A* 16 ms median (23 worst), Theta* 170 ms (290 worst), RRT* 20 ms (25 worst). A path is only planned about once per 3 s, so all three are affordable; Theta* is the slowest in pure Python.

What each needs on the real robot: the 8 sonars and odometry for `map=sonar` (nothing new); for `map=prior` a map drawn by hand (Bryan) and the start pose set in it by hand, which is not built; numpy and heapq on the Pi. Biggest sim-to-real risk: the grid is built from the sim's sonar noise model (3 % dropouts, 1 % spikes, 60 % misses on oblique walls) and the sonar poses are guesses; real sonar ghosts (cross-talk, floor echoes) would mark cells occupied and block paths. The evidence weights were set once and not tuned.

NOT done (run 1): D* Lite (it gives the same paths as A* when it replans, so in this sim it differs from A* only in compute time, not tested), hybrid A* (the robot turns in place, so its curvature limit adds nothing here, not tested), a map drawn with a position error or a wrong start pose, the global planner for APPROACH, a larger TUNE budget, a Pi 5 timing. Continue from here: D* Lite and hybrid A* as rows in `method_global.py` (`gridplan.plan` takes a `kind`), then a prior map with a start-pose error of 0.2 m and 10 degrees.

### R18 run 2 (Dec 28): D* Lite, hybrid A*, a drawn map with a start-pose error (nav_bench v2, SIM ONLY)

Result in two sentences: D* Lite (0.88 items/min, 0.80-0.96), hybrid A* (0.86, 0.78-0.94) and A* on a drawn map that is placed 0.2 m and 10 degrees wrong (0.88, 0.80-0.96) all land with the other planners and with R17's potential field alone (0.85, 0.77-0.93); paired against `potfield` they are +0.03 (-0.02 to +0.08), +0.01 (-0.04 to +0.06) and +0.03 (-0.02 to +0.08), so there is no clear difference and no sign that the pose error hurts in this sim. D* Lite gives the same items per minute as A* (it solves the same graph, so equal paths were expected) and costs more compute in pure Python, hybrid A* is the lowest of the new rows (+0.01 over `potfield`; its arcs are followed by a turn-then-drive rule that ignores the curvature, which may be why), and none of this changes the run 1 conclusion that a global planner adds nothing measurable over R17's local layer here.

What was added (`research/nav_bench/gridplan.py`, `method_global.py`; unit tests in `research/tests/test_gridplan.py`):
1. `DStarLite` (Koenig and Likhachev 2002): search from the goal back to the robot on the same 8-connected, no-corner-cutting graph and octile costs as A*, repaired when the robot moves (key offset `km`) or cells change (the changed cells and their 2-cell neighbourhood are updated); more than 1500 changed cells, a new goal, an unreachable start or more than 4000 expansions start over. The path is read out by walking the robot virtually to the goal and repairing after each step, because D* Lite only guarantees the first step of a greedy descent. A unit test checks that its path costs the same as A* on 12 random grids and after a change and a move, and that the repair expands fewer vertices than the first search.
2. `hybrid_astar`: states (x, y, heading in 15 degree bins), forward arcs of 0.3 m with curvature -1/r, 0, +1/r (r = 0.5 m, an assumption: the robot turns on the spot, so this is a smoothness setting; TODO Bryan if the real turning limit matters), cost 1 per metre straight and 1.2 on a turn, a heuristic of the cell distance around obstacles (Dijkstra from the goal over the whole grid) and at least the straight distance, point collision checks on the INFLATED grid every 0.1 m of arc, success within 0.3 m of the goal with a free straight segment to it. The path is followed with the same turn-then-drive rule as the other planners (a point 0.6 m ahead), so the arcs are not tracked as arcs.
3. `perr=0.2,pyaw=10` for `map=prior`: the drawn map the robot believes in is the true one shifted by 0.2 m in a random direction and rotated by 10 degrees about the start (random sign), drawn once per episode from its own random stream, so the robot's start pose in the map is wrong by that much. Echoes still update the grid with run 1's evidence weights.

Tuning budget (rule 3): the same as run 1, each new row at planning radius 0.30 and 0.40 m on the first TUNE seed (12 episodes per cell, `results/r18/tune_*.csv`), the better one kept: D* Lite 0.88 / 0.96, hybrid A* 0.83 / 0.88, drawn map with pose error 0.93 / 1.00, so 0.40 m for all three (run 1's four rows kept 0.30 m). The ranking of the radii on 12 episodes is noise-level (see run 1), so the 0.30 against 0.40 m difference between rows is not a finding. The run 1 row `A* with a drawn map` was not rerun at 0.40 m.

TEST (10 TEST seeds, 120 episodes per method, run once; the first six rows are run 1 and are unchanged; collisions, near misses and distance are means per episode):

| method | items/min (95%) | collected | collisions | near miss | distance m | coverage |
|---|---|---|---|---|---|---|
| dev_baseline | 0.61 (0.54-0.68) | 732/1631 = 0.449 | 17.7 | 6.8 | 35 | 0.72 |
| R17 potfield (mem 2) | 0.85 (0.77-0.93) | 1019/1631 = 0.625 | 1.6 | 1.4 | 41 | 0.87 |
| A*, radius 0.30 | 0.88 (0.80-0.95) | 1054/1631 = 0.646 | 0.8 | 0.9 | 46 | 0.90 |
| Theta*, radius 0.30 | 0.88 (0.81-0.96) | 1062/1631 = 0.651 | 1.0 | 0.8 | 47 | 0.90 |
| RRT*, radius 0.30 | 0.88 (0.80-0.96) | 1054/1631 = 0.646 | 0.9 | 0.7 | 45 | 0.88 |
| A* with a drawn map, radius 0.30 | 0.88 (0.80-0.96) | 1057/1631 = 0.648 | 1.6 | 0.7 | 45 | 0.90 |
| D* Lite, radius 0.40 | 0.88 (0.80-0.96) | 1054/1631 = 0.646 | 0.7 | 0.9 | 45 | 0.90 |
| hybrid A*, radius 0.40 | 0.86 (0.78-0.94) | 1031/1631 = 0.632 | 1.3 | 0.9 | 48 | 0.91 |
| A* with a drawn map placed 0.2 m / 10 deg wrong, radius 0.40 | 0.88 (0.80-0.96) | 1057/1631 = 0.648 | 1.1 | 0.8 | 45 | 0.88 |

Paired difference against R17 `potfield` in items/min (mean over 120 episodes, 95%): D* Lite +0.03 (-0.02 to +0.08), hybrid A* +0.01 (-0.04 to +0.06), drawn map with a pose error +0.03 (-0.02 to +0.08). Collisions per episode: -0.9 (-2.0 to +0.2), -0.4 (-1.4 to +0.7), -0.6 (-1.8 to +0.6), all including 0. By layout (items/min): `walls_corners` D* Lite 0.95, hybrid 0.90, drawn map with error 0.90 (0.79-1.01) against `potfield` 0.87 and A* 0.99; `corridor` 0.97, 0.95, 1.03; `yard_obstacles` 0.70, 0.69, 0.70 against 0.67. Every interval overlaps `potfield`'s. Full tables: `results/r18/tables.md`.

Does a wrong start pose hurt? Not measurably here: with a 0.2 m and 10 degree error the drawn-map row is 0.88 (0.80-0.96) against 0.88 with an exact map and 0.88 with no map at all. The probable reason is that the sonar echoes update the grid and the local layer avoids what the sonars see, so the map matters little in this sim; a 10 degree rotation about the start moves a wall 4 m away by about 0.7 m, a larger error than the planning radius, and the result did not change. This does NOT show that a hand-drawn map is safe on the real robot (the real map would also lack the obstacles that move, and the sonar ghosts are not in this sim).

Cost in this container (not the Pi 5, R24; `python3 research/r18_timing.py`, 140 x 140 cells, one wall, `results/r18/timing_run2.txt`): D* Lite first plan 187 ms (with the virtual walk), hybrid A* 147 ms, A* 16 ms, RRT* 19 ms, Theta* 167 ms. D* Lite kept between calls: a plan after the robot moved 0.5 m and 1 m of wall appeared took 57 ms (291 expansions in the repair), against 16 ms for A* from scratch, so in this implementation and grid size the repair does not pay; D* Lite is worth its complexity only on grids much larger than these 140 x 140 cells or with a planner that is rerun many times a second.

When is no global planner needed? The same answer as run 1, now with five planners and a drawn map with or without a pose error: in the open yard, the corridor and the bench yard the R17 local layer alone is within noise of every planner (all paired differences +0.01 to +0.04, all intervals include 0). A hint, not a result, remains in `walls_corners` (A*, Theta*, RRT* 0.99-1.00 against 0.87); it needs more seeds. If one is added on the robot, A* is the simplest and cheapest of the tested ones.

What each needs on the real robot: as run 1; hybrid A* needs the robot's real minimum arc if a path follower with limited turning is ever used (not on dev, which turns in place). Biggest sim-to-real risk: unchanged, the grid is built from the sim's sonar noise model and guessed sonar poses.

NOT done (after run 2): the global planner for APPROACH, a larger TUNE budget (the 0.30 against 0.40 m choice is a 12-episode comparison), a pose error larger than 0.2 m and 10 degrees or a map with missing or extra obstacles, an arc-tracking controller for hybrid A*, a Pi 5 timing (R24), more seeds in `walls_corners`.

## R17: local avoidance with 8 slow sonars (nav_bench v2, SIM ONLY, TUNE seeds for one setting per planner and the sonar memory, TEST seeds run once, run 1 of 1)

Result in two sentences: with dev's state machine, search, approach and safety stage unchanged, a potential field and a simplified VFH, both fed from a 2 s memory of sonar echoes, collect 0.85 (0.77-0.93) and 0.84 (0.76-0.93) items/min against 0.61 (0.54-0.68) for dev's reactive rules (paired +0.24, +0.17 to +0.31, and +0.23, +0.16 to +0.31) and cut collisions per episode from 17.7 to 1.6 and 3.1; the gain is in the walled and obstacle layouts (`walls_corners` 0.45 to 0.87-0.88, `corridor` 0.52 to 0.95-0.96) and nil in the open yard. A dynamic window gains less (0.71, paired +0.10), and braking along the wanted arc (pure-pursuit style) and MPPI make no clear difference in items per minute (0.63, 0.61) although MPPI has 5.8 collisions per episode; the control row `filter`, which only stops the robot with the swept-body check and escapes, reaches 0.66 (paired +0.05, not clear) with 9.8 collisions, so part of the collision reduction in every row comes from that shared check and escape and not from the planner.

What was run (`research/nav_bench/local.py`, `method_local.py`; `python3 -m nav_bench.run --method local:potfield,k_rep=0.016,mem=2`). Dev's `BehaviorMachine`, `SafetyStage`, search path, approach, blind stretch, pick and recover are the pinned dev snapshot. Only while the machine is in SEARCH or APPROACH is its own obstacle handling replaced:
1. the behavior is run with its front and side sonar readings masked, so its output is the twist it WANTS (waypoint tracking or approach), without dev's slow, stop and spin rules;
2. `SonarMap` turns each echo into a point (sensor pose from the sim's `SONAR_POSE`, a guess, TODO Bryan) in the odometry frame; a reading of 3.5 m or more (no echo) clears that sensor's older points inside its 15 degree cone; `mem` seconds of echoes are kept (0 = only the newest echo of each sensor, for at most dev's stale timeout);
3. the planner turns the wanted twist and the points (body-frame, within 1.6 m, at most 48) into the twist to drive. Nothing closer than 0.9 m to the body: the wanted twist passes through unchanged;
4. a swept-body check shared by ALL planners (the sim's 0.50 x 0.56 m rectangle, CAD, not measured; 0.9 s ahead; every body-to-point gap must stay at least 0.15 m, or at least the present gap if that is smaller) replaces a failing twist by half speed, then turn only, then zero;
5. one shared escape: 2 s at standstill although motion is wanted, then 2 s of reversing at 0.1 m/s if the check allows it, else a turn (direction alternates);
6. dev's safety stage (speed and acceleration limits, front hard stop at 0.12 m, stale-sonar stop) is applied last, on the real front readings.
In BLIND, RECOVER and the arm states dev's own rules run unchanged on the real readings. Planners (all `numpy`, no new package):
* `filter`: no steering, wanted twist through steps 4-5 only (the control);
* `potfield`: attraction along the wanted heading (heading error = turn rate / 1.5, the search's gain), repulsion from each point inside 0.5 m of the body, `k_rep` gain; a wanted turn in place is left to the check;
* `vfh`: simplified VFH+: 72 sectors of 5 degrees, a point blocks the sectors within asin(`enlarge` / distance) of its bearing (points within 1.2 m), steer to the free sector nearest the wanted heading (small pull toward straight ahead), speed falls with the nearest point in that direction. No hysteresis thresholds and no trajectory-based masking (full VFH+ has both);
* `dwa`: 5 speeds (0 to the wanted speed) x 14 turn rates (-1 to 1 rad/s and the wanted one), 1.5 s arcs, only arcs that stay at least the gap away, cost = distance from the wanted twist + `w_clear` x lack of clearance;
* `pursuit`: follow the wanted arc and brake so that it can stop (deceleration `brake`) before the first point on it; if stopped, turn away from the side of the nearest point like dev. Pure pursuit is a path tracker with no sidestep, and dev's search already tracks waypoints, so this is the only form of it that is an avoidance method; a real pure-pursuit test needs a path around the obstacle (R18);
* `mppi`: 96 sampled sequences of 10 steps of 0.15 s around the wanted twist (half of them at a random fraction of its speed so that braking is among the options), cost = distance from the wanted twist + clearance + 100 per step inside the gap, softmax weights with temperature `lam`, warm start.

Tuning budget (rule 3): every planner was run with two values of ONE setting on the first 2 TUNE seeds (24 episodes each), the better items/min was kept; then sonar memory 0 or 2 s was chosen the same way (`results/r17/chosen.json`, tables in `results/r17/tables.md`). The check gap (0.15 m), the horizon, the escape timings and every other number were set by hand and not tuned. 24 episodes per value is little: differences below about 0.1 items/min are noise. TUNE:

| planner | setting tried: items/min | chosen | memory 0 s / 2 s: items/min | chosen |
|---|---|---|---|---|
| potfield | `k_rep` 0.004: 0.75, 0.016: 0.76 | 0.016 | 0.76 / 0.93 | 2 s |
| vfh | `enlarge` 0.40: 0.69, 0.55: 0.83 | 0.55 | 0.83 / 0.89 | 2 s |
| dwa | `w_clear` 0.5: 0.77, 2.0: 0.79 | 2.0 | 0.79 / 0.76 | 0 s |
| pursuit | `brake` 0.25: 0.58, 0.6: 0.61 | 0.6 | 0.61 / 0.62 | 2 s |
| mppi | `lam` 0.5: 0.65, 2.0: 0.62 | 0.5 | 0.65 / 0.60 | 0 s |
| filter | (none) | | 0.60 / 0.68 | 2 s |

TEST: each method once on the 10 TEST seeds (`results/r17/test_*.csv`); dev row from R1 v2. Collisions, near misses and distance are means per episode.

| method | items/min (95%) | collected | collisions | near miss | distance m | coverage |
|---|---|---|---|---|---|---|
| dev_baseline (dev rules) | 0.61 (0.54-0.68) | 732/1631 = 0.449 | 17.7 | 6.8 | 35 | 0.72 |
| filter, mem 2 s | 0.66 (0.59-0.73) | 791/1631 = 0.485 | 9.8 | 4.6 | 43 | 0.75 |
| potfield, k_rep 0.016, mem 2 s | 0.85 (0.77-0.93) | 1019/1631 = 0.625 | 1.6 | 1.4 | 41 | 0.87 |
| vfh, enlarge 0.55, mem 2 s | 0.84 (0.76-0.93) | 1013/1631 = 0.621 | 3.1 | 0.9 | 39 | 0.83 |
| dwa, w_clear 2 | 0.71 (0.64-0.78) | 852/1631 = 0.522 | 5.7 | 2.5 | 44 | 0.81 |
| pursuit, brake 0.6, mem 2 s | 0.63 (0.55-0.70) | 752/1631 = 0.461 | 8.5 | 4.1 | 37 | 0.73 |
| mppi, lam 0.5 | 0.61 (0.54-0.68) | 732/1631 = 0.449 | 5.8 | 3.6 | 35 | 0.71 |

Paired difference in items/min, same world and seed, mean over 120 episodes (95%): against dev: `filter` +0.05 (-0.01 to +0.11), `potfield` +0.24 (+0.17 to +0.31), `vfh` +0.23 (+0.16 to +0.31), `dwa` +0.10 (+0.03 to +0.17), `pursuit` +0.02 (-0.05 to +0.08), `mppi` +0.00 (-0.06 to +0.06). Against the `filter` control (which isolates the planner from the shared check and escape): `potfield` +0.19 (+0.13 to +0.25), `vfh` +0.19 (+0.12 to +0.25), `dwa` +0.05 (-0.00 to +0.10), `pursuit` -0.03 (-0.08 to +0.02), `mppi` -0.05 (-0.10 to +0.01). Collisions per episode against dev: `potfield` -16.0 (-20.2 to -11.9), `vfh` -14.5 (-18.7 to -10.4), `dwa` -12.0, `mppi` -11.8, `pursuit` -9.2, `filter` -7.8 (all intervals exclude 0).
By layout (items/min; `open_yard` is 0.88-0.91 for every method, no difference): `walls_corners` dev 0.45, `filter` 0.56, `potfield` 0.87, `vfh` 0.88, `dwa` 0.62, `pursuit` 0.48, `mppi` 0.44; `corridor` dev 0.52, `filter` 0.68, `potfield` 0.95, `vfh` 0.96, `dwa` 0.81, `pursuit` 0.63, `mppi` 0.62; `yard_obstacles` dev 0.57, `filter` 0.51, `potfield` 0.67, `vfh` 0.63, `dwa` 0.54, `pursuit` 0.52, `mppi` 0.48 (all inside one another's intervals). Collisions per episode in `yard_obstacles`: dev 36.9, all others 2.0-8.0. Full tables with intervals: `results/r17/tables.md`.

Sonar delay (first 5 TEST seeds, 60 episodes per method; sonar settle gap 0.15 s instead of 0.06 s, so one full round of the 8 sensors takes about 3.2 s instead of 1.5 s): a first attempt with dev's own `sonar_stale_timeout` of 2.0 s stopped EVERY method for the whole episode (0 items, 0.2 m driven in 600 s, for dev, `filter`, `potfield`, `vfh` and `dwa`, where the attempt was stopped; `results/r17/frozen_*.csv`), because the side and rear sensors then go stale before they are read again and dev's safety stage stops the robot ("sonars_stale"). The default cycle (18 slots of settle gap 0.06 s plus echo up to 0.025 s with the front pair fired every other slot) is 1.53 s in the sim, so the margin to dev's 2.0 s is about 0.5 s. With the timeout raised to 4 s for all rows (`stale=4`, the planners' point map keeps the newest echo that long too):

| method | items/min slow cycle (95%) | same seeds, normal cycle | collisions slow | normal |
|---|---|---|---|---|
| dev_baseline | 0.69 (0.59-0.79) | 0.61 | 20.6 | 18.5 |
| filter, mem 2 s | 0.73 (0.63-0.84) | 0.65 | 11.9 | 9.2 |
| potfield | 0.80 (0.70-0.90) | 0.87 | 6.0 | 0.9 |
| vfh | 0.89 (0.78-1.01) | 0.83 | 1.7 | 3.0 |
| dwa | 0.76 (0.66-0.86) | 0.71 | 6.5 | 5.5 |
| pursuit | 0.69 (0.58-0.80) | 0.60 | 8.2 | 9.6 |
| mppi | 0.67 (0.57-0.77) | 0.63 | 8.8 | 5.4 |

Items per minute hardly change with the slower cycle (all differences are inside the intervals; 5 seeds); the clearest change is `potfield` collisions, 0.9 to 6.0 per episode. The slow cycle was NOT tuned for. So in this sim the sonar delay costs little pickup rate once the stale timeout allows it, and its main effect is the freeze above.

Why (hypotheses, NOT tested): (1) most of dev's loss is in walls and corridors, where it wedges (R16 finding: it spins at an obstacle without moving or skipping the waypoint); the shared check and escape alone recover a quarter to a third of the gap there (`filter` `corridor` 0.68, `walls_corners` 0.56) and steering recovers the rest; in `yard_obstacles` the shared parts lower collisions (36.9 to 5.7) but not the rate. (2) A memory helps the two best planners because the 8 sensors are read one at a time and a point seen 1 s ago on the side is still there; on TUNE it helped potfield (0.76 to 0.93), vfh and the control, and did not help dwa and mppi (0.79 to 0.76, 0.65 to 0.60); with 2 TUNE seeds that is not evidence. (3) `pursuit` has no way around a point, only a turn like dev's, so it stays close to the control; `mppi` here samples near the wanted twist with a short horizon and a single softmax average, which smooths away the decision to go around.
Findings about dev, not about this item (for Bryan): (a) the default sonar cycle leaves 0.5 s before `sonar_stale_timeout` stops the robot (sim timing; the Pi's real timing is not measured). If a real sensor is read more rarely than every 2 s (a slow GPIO loop, a missed echo wait), `behavior` stops with `sonars_stale` and nothing else says why: on the robot, check the longest gap between two readings of the same sonar (`ros2 topic hz` on each `/ultrasonic/*` topic) and keep it well under 2 s. (b) dev's own obstacle rules produce 17.7 collisions per episode in this sim, 36.9 in `yard_obstacles` (the sim's contact and sonar models, not a measurement).

Not done: pure pursuit along a planned path around obstacles and global planning (R18); the full VFH+ (hysteresis, masked histogram); parameters other than the one per planner (gap 0.15 m, horizon, memory values other than 0 and 2 s, escape timing, VFH sector size, DWA window); more than 2 TUNE seeds; the turning loss of the sim (0.85, an assumption) and wheel lag are not in any planner's model; learned avoidance (R21 paused); the planners on top of the best search patterns and item memory (R22); obstacles the cones cannot see (narrow poles between cones, oblique walls the sim misses 60 percent of the time) were not treated specially, no planner has a sensor model of them; the same planners with the pose from other sources (R20).
Real robot needs: the 8 sonars (positions in the sim are a working assumption, TODO Bryan from the CAD), wheel odometry, the body size (sim rectangle 0.50 x 0.56 m from CAD, not measured). Pi 5 compute: numpy only, 0.2 ms (`filter`) to 1.4 ms (`mppi`) per call for 40 points in this container while a sweep was using both cores (an upper bound for this machine, not the Pi; R24 will time them). Biggest sim-to-real risk: the sonar model (12 degree cone, 3 percent dropouts, 60 percent misses on oblique surfaces, 1 percent spikes are all assumptions) and the contact model; a real wall at a shallow angle or a thin pole could be invisible to all planners. The shortest real confirmation: put a bench, a wall corner and a pole in the yard, run dev's behavior with the camera covered (search only) for 5 minutes, and count contacts; this must be done with the real sonar positions. Nothing here is proposed for `dev` before the field trials; if Bryan wants a candidate afterwards it is `potfield` or `vfh` with a 2 s memory, behind a parameter, with the shared check and escape.

## R8: trajectory generation (`research/trajectory`, kinematic MuJoCo + inverse dynamics, simplified frame, SIM ONLY, run 1 of 1)

Result in two sentences: nothing here grasps anything, so there is no success rate to rank on, and the measured differences are about motion quality. A minimum-jerk
profile removes the start and stop jump (peak jerk 0.046 times the stepped profile's, peak torque 0.73 times) at the price of 1.875 times the duration for the same
30 deg/s peak joint speed; a straight Cartesian line is exact (median gripper deviation 0.2 mm against 2-54 mm for joint paths) but IK found a line for only 31 of 57 tasks, it took 1.4 times as
long as the joint path and had 8.6 times the peak jerk; RRT-Connect found a route for 5 of the 7 tasks whose joint path was blocked and cannot help the other 2 (their end pose is already in contact).
No method is a clear winner overall, and nothing here is proposed for `dev`.

What was compared (`PYTHONPATH=research:src/trash_vision python3 -m trajectory.run --out research/results/r8_trajectory.csv`, about 70 s; `python3 research/trajectory/report.py research/results/r8_trajectory.csv`):
- **Methods**, all limited to the same peak joint speed, dev's 30 deg/s (the duration is the shortest one that respects it, so the profiles are compared at equal peak speed, not equal duration):
  `joint_stepped` (constant speed, instant start and stop: what dev's `arm_safety` and the R4 mover do), `joint_minjerk` (same path, quintic time scaling),
  `cartesian_minjerk` (gripper frame on a straight line: position and pitch interpolated, IK at 12 points, natural cubic spline, minimum jerk),
  `rrt_minjerk` (the joint path if it is free, else RRT-Connect, 400 iterations, then random shortcutting, spline, minimum jerk).
- **Tasks**: `approach` (a ready pose at x 0.50, z 0.30 to the pre-grasp pose), `descend` (pre-grasp to grasp, 10 cm), `lift` (grasp to lift pose, 15 cm, item on the gripper),
  `carry` (a raised pose 0.30 m above the floor, 20 starts over x 0.41-0.56, |y| <= 0.10, to the nearest collision-free release pose over a bag mouth, item on the gripper).
  The pick points are a 3 x 3 grid over the pick zone (x 0.35, 0.47, 0.56; y -0.20, 0, 0.20); two had no IK, hence 7 tasks each. Shelf 200.5 mm. All end poses come from IK; `hover` is not an IK pose and is not used.
- **Frame**: the M6 simplified frame (shelf, mast, camera; for carry a bin with front rail at x 0.58 m and top 0.22 m, with and without a hoop 0.05 m above the rim). The bin position is the only one at which the arm reaches a
  bag mouth (M6 run 3) and it overlaps the pick zone, so the carry starts above the rim; the hoop height is assumed. ILLUSTRATIVE: not the real robot, no real layout is on any branch.
- **Measures**: duration, peak speed, acceleration and jerk (finite differences at 20 ms), gripper path deviation from the straight start-end line, smallest distance to the frame boxes (`mj_geomDistance`, capped at 0.10 m; the shelf is reported separately because the shoulder sits a fixed few cm above it),
  contact, joint limits, and peak torque from `mj_inverse` (the model's inertia and damping, contacts and limits off, an ASSUMED 0.35 kg item for lift and carry), as a fraction of the model's 3.35 N m servo torque (`tau_peak_frac`) and the part beyond holding the same poses still (`tau_dyn_frac`).
- No tuning, no TEST/TUNE split and no success rate, so no Wilson intervals; counts are tasks. RRT seed 1, everything else deterministic.

Medians over the trajectories each method produced (`research/results/r8_trajectory_summary.md`; planned = a trajectory was found, clean = also no contact and inside the joint limits):

| task | method | planned | clean | duration (s) | peak acc (deg/s2) | peak jerk (deg/s3) | gripper deviation (m) | torque, peak / dynamic part (fraction of 3.35 N m) |
|---|---|---|---|---|---|---|---|---|
| approach | joint_stepped | 7 of 7 | 6 | 2.67 | 751 | 18843 | 0.054 | 0.24 / 0.19 |
| approach | joint_minjerk | 7 of 7 | 6 | 5.01 | 18 | 36 | 0.054 | 0.16 / 0.11 |
| approach | cartesian_minjerk | 2 of 7 | 2 | 5.43 | 21 | 39 | 0.0002 | 0.17 / 0.11 |
| approach | rrt_minjerk | 6 of 7 | 6 | 5.40 | 17 | 32 | 0.054 | 0.18 / 0.11 |
| descend | joint_stepped | 7 of 7 | 6 | 1.45 | 753 | 19003 | 0.008 | 0.26 / 0.20 |
| descend | joint_minjerk | 7 of 7 | 6 | 2.71 | 34 | 116 | 0.008 | 0.17 / 0.11 |
| descend | cartesian_minjerk | 5 of 7 | 4 | 2.82 | 35 | 111 | 0.0000 | 0.17 / 0.11 |
| descend | rrt_minjerk | 6 of 7 | 6 | 2.62 | 35 | 125 | 0.008 | 0.19 / 0.11 |
| lift | joint_stepped | 7 of 7 | 7 | 1.98 | 751 | 18840 | 0.017 | 0.63 / 0.27 |
| lift | joint_minjerk | 7 of 7 | 7 | 3.71 | 25 | 64 | 0.017 | 0.49 / 0.11 |
| lift | cartesian_minjerk | 4 of 7 | 4 | 4.08 | 24 | 52 | 0.0001 | 0.47 / 0.11 |
| lift | rrt_minjerk | 7 of 7 | 7 | 3.71 | 25 | 64 | 0.017 | 0.49 / 0.11 |
| carry | joint_stepped | 36 of 36 | 31 | 0.42 | 759 | 19422 | 0.002 | 0.49 / 0.28 |
| carry | joint_minjerk | 36 of 36 | 31 | 0.78 | 117 | 1086 | 0.002 | 0.37 / 0.12 |
| carry | cartesian_minjerk | 20 of 36 | 7 | 1.17 | 569 | 14212 | 0.0002 | 0.38 / 0.15 |
| carry | rrt_minjerk | 36 of 36 | 35 | 0.78 | 122 | 1148 | 0.002 | 0.37 / 0.12 |

Findings:
- **The stepped profile's acceleration and jerk are not real numbers.** A constant-speed start is an instant jump, so the 750 deg/s2 and 19000 deg/s3 are one 20 ms sample of it (30 deg/s over 40 ms), and would be infinite in theory; the real arm's servo smooths it by an amount this sim does not model (the STS3215 acceleration setting is not known here).
  Read it as "a step", not as a measured value. What is solid: min-jerk changes the start and stop to zero speed and zero acceleration (peak jerk 0.046 times the stepped one over 57 paired tasks, peak torque 0.73 times, dynamic torque about 0.11 against 0.19-0.28 of the 3.35 N m).
- **Cost of min-jerk**: exactly 1.875 times the duration at equal peak speed (57 paired tasks). The item-loss finding of M7 (a held item is lost more often at 10 deg/s than at 30 or 60) says time matters on the carry; whether a smooth start would make up for 1.875 times the time was NOT tested (that needs the M7 drop run with this profile).
- **Straight line**: a line is exact (median gripper deviation 0.2 mm; joint paths are off by 2 mm on the carry and 54 mm on the approach). But it was found for 31 of 57 tasks: IK failed somewhere on the line in 22 and a joint jumped more than 25 degrees between two neighbouring points in 4
  (mostly where the pose change is large or the point lies near the arm base). On those 31, compared with the same task by joint min-jerk: 1.4 times the duration, 8.6 times the peak jerk (the splined IK points wiggle), the same peak torque (1.04 times), 12 left the joint limits (spline overshoot between IK points) and 2 touched the frame.
  With a looser 4 mm IK tolerance at each line point (`--line-tol 0.004`, `research/results/r8_trajectory_tol4mm.csv`) lines were found for more tasks (carry 36 of 36, descend 7 of 7) but are up to 4 mm off the line. A straight line only matters for the descend and lift segments, where the joint path is already within 8-17 mm of straight.
- **RRT-Connect**: 7 of 57 joint paths were blocked. Two (an approach and a descend at x 0.35, y 0) end at a pose that already touches the shelf by 2.3 mm, so no planner can fix them. Five carries in the hoop layout (x 0.56) were blocked; RRT found a route for all five, four of them free of contact at the 20 ms samples and one still touching by a few mm (the spline between waypoints cuts a corner).
  Planning took 1-15 ms on the sim host (not the Pi). In the other 50 tasks it returns the joint path, so its rows equal `joint_minjerk`. The frame, hoop and bin are simplified or assumed, so this says RRT-Connect works when something blocks, not how often the real robot is blocked.
- **Clearance**: the smallest distance to bin, rail, hoop or mast was 0.041 m median on the carry; the smallest over all trajectories was 0.048 m (approach, descend) and 0.042 m (lift); on the carry it was -0.006 m, the trajectory that still touches the hoop. Distance to the shelf is in the CSV (`clear_shelf_m`).

What each needs on the real robot: `joint_minjerk` and `rrt_minjerk` need only the joint path and `move_speed` from dev's `arm_safety`, plus (for RRT) collision geometry of the real frame, rail and hoop, which nobody has measured (Bryan's measurement of bin position, rail height and hoop,
see M6). `cartesian_minjerk` needs an IK on the Pi (dev has `arm_kinematics`) and the path checks. Pi 5 compute: the sim host took at most 0.06 s per Cartesian line and 0.015 s per RRT in Python; NOT timed on the Pi (that is R24).
Biggest sim-to-real risks: the servos follow position commands with their own acceleration and speed limits, so the commanded profile is not the executed one; the torque is the model's, not measured; the frame boxes are simplified.

Not done: servo lag and tracking error in the sim (this is kinematic plus inverse dynamics, no contact or item dynamics), the item-loss run with min-jerk (M7), a trapezoidal profile with an acceleration limit, trajectory time at equal duration instead of equal peak speed, joint-space smoothing of the Cartesian line, real frame geometry.

## R7: choosing the grasp family from the detector's class and box (grasp_bench v2 + `strategy.py`, SIM ONLY, TUNE seeds for fitting, TEST rows replayed once, run 1 of 1)

Result in two sentences: no selector beat always using `yaw_aligned` (361 of 1680, 0.215, Wilson 0.196-0.235, oracle yaw): the lookup table and the
logistic regression picked it for almost every case and scored the same 361, and the contextual bandit (LinUCB, 1512 pulls) ended at 299-342 (0.178-0.204),
no clear difference and nominally lower because it pays to explore. Choosing by class has almost nothing to win here: even a selector that knew the best
family for every single case in hindsight reaches only 401 of 1680 (0.239, 0.219-0.260), because `yaw_aligned` is at least as good as every other family on
every class (it ties `top_down` on the paper cup and ball, where yaw does not matter) and the other five families score 0-1.

Method (commands: `bash research/r7_tune_runs.sh` then `PYTHONPATH=research python3 -m grasp_bench.r7 run --out-prefix research/results/r7`):
- Arms: the seven R4 families with their R4-tuned parameters (`yaw_aligned`, `yaw_aligned_s20`, `top_down`, `angled`, `side`, `sweep`, `ground_push`).
  Two arm sets: `with_yaw` (all seven; needs a yaw estimate the detector does not give today) and `no_yaw` (the five that need none).
- Context (what the detector gives): the class (assumed always right) and three footprint dimensions (short side, long side, height) with 10 percent
  lognormal noise per dimension, as a vector of bias + class one-hot + standardized log dimensions.
- TUNE data: every family on 6 TUNE seeds x 7 objects x 4 error levels x 3 jaw frictions (0.3, 0.6, 1.0) = 504 cases (`r7_tune_<family>.csv`).
  The 3 frictions copy the TEST rows. Selectors know nothing about friction, mass or position error.
- Selectors, fitted on TUNE only: lookup table (per class most successes, ties by lifts, then time, then family order); one ridge logistic regression per
  family (lambda 0.1, 1 or 10 chosen by a 2-fold split of the TUNE seeds); LinUCB with a family-wise linear model, 1512 pulls (3 passes of 504 cases, one outcome per
  pull, fresh shape noise per pass), alpha 0.05, 0.3 or 1 chosen by TUNE reward on shuffle seed 0, then three shuffle seeds. Same tuning budget: one setting each
  from three values. The table and logistic see all families' outcomes (3528 values), the bandit only the 1512 it pulled.
- TEST: the 1680 R4 TEST rows of every family (20 TEST seeds x 7 objects x 4 errors x 3 frictions). A family's outcome on an episode is deterministic, so a
  selector's score is the outcome of the family it picks for the same episode; nothing was fitted on TEST, and it was run once.

| arm set | selector | success of 1680 | Wilson 95 | paired wins / losses vs reference |
|---|---|---|---|---|
| with_yaw | always `yaw_aligned` (reference) | 361 | 0.196-0.235 | - |
| with_yaw | lookup table | 361 | 0.196-0.235 | 0 / 0 |
| with_yaw | logistic | 361 | 0.196-0.235 | 0 / 0 |
| with_yaw | LinUCB seeds 0, 1, 2 | 342, 319, 299 | 0.185-0.224, 0.172-0.209, 0.160-0.197 | 5/24, 25/67, 30/92 |
| with_yaw | always `top_down` / `yaw_aligned_s20` | 207 / 299 | 0.108-0.140 / 0.160-0.197 | 12/166, 30/92 |
| with_yaw | random family (expected), best in hindsight (not a policy) | 124.3, 401 | 0.062-0.087, 0.219-0.260 | - |
| no_yaw | always `top_down` (reference) | 207 | 0.108-0.140 | - |
| no_yaw | lookup table, logistic | 207, 207 | 0.108-0.140 | 0 / 0 |
| no_yaw | LinUCB seeds 0, 1, 2 | 204, 207, 205 | 0.107-0.138, 0.108-0.140, 0.107-0.139 | 0/3, 0/0, 0/2 |
| no_yaw | best in hindsight (not a policy) | 209 | 0.110-0.141 | - |

Per class (TEST, `yaw_aligned` / `top_down` of 240 each): can_lying 84/41, can_crushed 65/18, bottle_lying 102/38, paper_cup 63/63, paper_ball 47/47,
can_upright 0/0, flat_wrapper 0/0. Mean time of an attempted grasp is 12.3-12.4 s for every selector that works (full table in `r7_test.csv`); the families
differ by under 2 s, so choosing a family does not save time either.

What it means:
- Class-based selection is not worth building for this arm. The one family that works needs a yaw; with it, a fixed family wins on every class. The thing that
  would help is a yaw estimate (the `yaw_aligned_s20` row loses 62 of 361 successes with a 20 degree error), not a smarter choice among families.
- The lookup table's picks for the two classes where every family fails (`angled` for can_upright, `side` for flat_wrapper) are ties at 0 or 1 success, noise
  rather than a finding; a deployed table would use `yaw_aligned` there and the real fix is reach and squeeze (R4).
- The bandit is a sound online method but too slow for this: with 1512 pulls it still pulls other families often enough to lose 19-62 successes, and its learning
  curve (`r7_bandit_curve.csv`) is still rising; "not trained enough to judge" applies to its best case, not to a claim that it is worse.
- NOT done: wrong-class detections (the detector's real confusion matrix), friction or mass as context (the robot cannot know them), selection among
  *retry policies* from R6 (R6 notes that skipping retries on can_upright and flat_wrapper saves about 15 s there), a regressor on position error, and any
  real-robot data. The conclusion rests on 7 rigid primitives and the R4 tuned parameters; with other parameters (a re-tuned `top_down`) it could change.

Needs on the real robot: the detector's class and a footprint in metres (the camera sees the floor only from 0.69 m ahead), a yaw estimate for the family that
works, a few hundred table entries on the Pi 5 (microseconds). Biggest sim-to-real risk: the table is fitted to rigid primitives, and detector class confusion
sends an item to the wrong row.

## R6: feedback without vision (grasp_bench v2 + `feedback.py`, SIM ONLY, common set run once, run 1 of 1)

Result in two sentences: reading only the gripper's position and load, the arm tells a miss from a hold correctly most of the
time (63 of the 81 failed first tries at 5 mm were seen as an empty gripper after the lift, and an "empty" verdict was never
wrong at the close), but retrying on that signal adds only 4 to 7 successes of 150 (60 -> 64-67 at 5 mm, 65 -> 70-73 at 0 mm), which is
inside the intervals, so there is no clear gain from feedback retries. The reason is in the failures: can_upright and flat_wrapper are 0
of 21 whatever the policy does (no pinch window from above), so every retry on them only costs time, and the 18 "holding" failures
(the jaws squeeze something that still does not come up, or slips later) give no signal at all.

* **What the arm may know.** Only `sim.read()[5]` (gripper value 0-100) and `GraspSim.gripper_load()` (new: the gripper actuator's torque
  as a fraction of its limit, what an STS3215 reports as load). The object's pose is never read for a decision; the benchmark's truth
  (distance and rise of the object) is written to the checks CSV only.
* **Detector (`feedback.classify_grip`).** `empty` when the gripper value is at or below 4 (jaws shut on air), `holding` when the load is
  at least 0.30, else `unsure`. In this sim the signals do not overlap: the load is 0.0-0.04 shut on air and 1.0 on any object, and the
  value is 0-4 on air and 15-86 on an object. So the thresholds could not be tuned on the TUNE seeds (any value in the gap gives the same
  verdicts); they were fixed before the TEST run and not changed after it. A development probe of 30 cases of the common set was looked at
  before the TUNE check, in detect-only mode; it did not change a setting. TUNE check: 280 episodes (7 objects x 0-3 cm x 10 TUNE seeds).
  **A real servo will not be this clean** (load is noisy, a thin item reads close to the closed end, a spring-back reads as load), so the
  thresholds are a real-robot item (TODO: Bryan, measure the gripper value and load closing on nothing, on a can and on a wrapper).
* **Detector against truth (TEST common set, 5 mm, no retries, `none` mode, final success as the label).** After the close: `empty` 38 and
  all 38 failed; `holding` 103, of which 60 succeeded and 43 failed. After the lift: `empty` 63 (all failed), `holding` 78 (60 succeeded,
  18 failed). So `empty` is a safe signal to act on (no good grasp was ever thrown away at that point); `holding` is only 77 percent
  right, and 18 failures are invisible to the servo.
* **Policies (all start from the tuned `yaw_aligned`, same grasp, same 150 cases, same error draws; only the decisions differ).**
  `none` (identical to scripted: 60 of 150, checked against the M3 row), `retry_same` (retry at the same estimate, up to 3 tries),
  `retry_search` (estimate, then 1 cm ring points forward, back, left, right, then 2 cm; up to 3 tries), `retry_search5` (up to 5). A retry
  happens after an empty close (jaws open, back to the pre pose, next point) or an empty lift (open, next point). It
  waits `DWELL_S` 1 s after the lift for a slow slip, and that wait counts inside the 2 s judge hold so all modes are scored the same time
  after their last lift. A trial with no IK at the estimate is not attempted and counted as a failure, as everywhere.
* **Numbers** (success = lifted 10 cm and held 2 s; mean tries and mean simulated seconds over attempted trials):

| mode | 5 mm: success (Wilson) | tries | s per trial | 0 mm: success | tries | s per trial |
|---|---|---|---|---|---|---|
| none | 60 of 150 (0.33-0.48) | 1.00 | 12.3 | 65 | 1.00 | 12.3 |
| retry_same (3) | 64 (0.35-0.51) | 1.91 | 19.5 | 70 | 1.85 | 19.1 |
| retry_search (3) | 66 (0.36-0.52) | 1.89 | 19.5 | 72 | 1.84 | 19.2 |
| retry_search5 (5) | 67 (0.37-0.53) | 2.73 | 25.4 | 73 | 2.59 | 24.3 |

* **What each retry adds and costs (5 mm, from the `tries` column).** Of the successes of `retry_search5`, 60 came on try 1, 4 on try 2, 2 on
  try 3, 1 on try 4 and 0 on try 5. So the second try adds about 4 of 150 for about 8 s on every trial that gets there (an extra try costs 7-8 s of simulated time); the later ones add 1-2 in all. About 57 of 150 trials used all 5 tries and failed: they are the objects with no chance
  (can_upright, flat_wrapper), where retries are wasted time. No policy lost a trial that `none` won (0 lost at both error levels). Gains
  by object (5 mm, `retry_search5` against `none`): can_crushed 7 -> 12, paper_cup 13 -> 15, the others unchanged.
* **Same point or search pattern.** 66-67 against 64 at 5 mm and 72-73 against 70 at 0 mm: the ring is 2 to 3 trials ahead of repeating the
  same point, not clear. A repeat at the same point gives the same result unless the object moved (physics is deterministic here), which is
  why the ring helps a little: at 0 mm the ring still found 2 more than repeating.
* **Dwell.** `retry_search` with no 1 s wait: 66 of 150, the same as with the wait: no clear effect of the wait.
* **Decisions, agent's:** thresholds as above; retries only on `empty` (not on `unsure`); a slip is detected as `empty` after the lift (a
  slipped item takes the jaws to the closed end); the search pattern is a fixed list, not adaptive; no new vision (the camera cannot see the
  zone); the gripper keeps its commanded squeeze through every move (as the TODO 56 fix); retries happen on one simulation, so an item
  pushed by the first try stays moved, as on the robot.
* **NOT done:** contact detection while descending (touching the floor or the item from a rise in shoulder or wrist load; MuJoCo has no
  load for the other joints here), regrasp after a slip with a higher squeeze (the gripper is torque limited to 50 percent), a policy that
  stops retrying on objects that cannot work (needs the detector's class; that is R7), noise on the load and position readings (the
  real servo's noise is not known), more than one error level above 5 mm.
* **Files:** `research/grasp_bench/feedback.py`, `r6.py`, tests `research/tests/test_feedback.py`, results `research/results/r6_test_5mm.csv`
  (600 rows), `r6_test_0mm.csv`, `r6_test_5mm_nodwell.csv`, and `r6_test_5mm_checks.csv` (every check with verdict and truth).
* **What it needs on the robot:** gripper position (dev reads it) and gripper load (add to the bus read), a calibration of the closed-on-air
  value, 10-20 s more per trial in the worst case. Biggest sim-to-real risk: the load threshold and a jaw that cannot reach the closed end
  because of the cable or the wrapper.

## R5: optimized grasp parameters (grasp_bench v2, SIM ONLY, TUNE seeds for tuning, TEST seeds run once)

Result in two sentences: tuning the four parameters of the best scripted families with CMA-ES or Bayesian optimization (30 evaluations
each) did not clearly beat the R4 grid overall: per-object `yaw_aligned` reached 399 and 410 of 1680 against 361 (intervals overlap), a
shared setting 343 and 375, and `top_down` 166 and 228 against 207. The only clear gains are per object (can_upright 0 -> 31, can_crushed
65 -> 120 of 240), and in the same runs can_lying got lower on the TEST seeds (84 -> 65-69, not clearly), so most of the tuning gain is
overfitting to a 12-episode tuning set.

* **Setup, the same for every optimizer of a family (research/README.md rule 3).** Four continuous parameters: jaw opening before the grasp
  (20-100), frame height `z` (4-50 mm), stand-back `off` (0-90 mm) and approach pitch (75-90 degrees); everything else is the family preset.
  Budget: 30 function evaluations per run, the first being the R4 tuned point for all three (so no run starts worse than R4 on the tuning
  set). One evaluation = 12 TUNE episodes of one object (`per_object`: seeds 1000-1005, error 0 and 2 cm) or 42 TUNE episodes over all 7
  objects (`shared`: seeds 1000-1002, error 0 and 2 cm), jaw friction 0.8. Training compute: 27 runs, 27 minutes on 2 cores (limit 40).
  Score of an episode = success, plus 0.25 when the object was lifted 10 cm but not held at the end (a plain success count is flat for most
  settings); the numbers reported are plain success counts. One optimizer seed per run (11), so a difference of a few episodes between
  two optimizers is noise. Optimizers: `research/grasp_bench/optimize.py` (numpy only: random search, (mu/mu_w, lambda)-CMA-ES with
  population 6 and sigma 0.3 of the unit cube, GP with RBF kernel and expected improvement), tests in `research/tests/test_r5.py`.
  Which optimizer found a point is the cell's JSON in `research/results/r5/tune/` (parameters, all 30 evaluations).
* **TEST rows.** 1680 episodes per setting (7 objects x 4 position-error levels x 20 TEST seeds x jaw friction 0.3, 0.6, 1.0), run once, the
  same episodes as the R4 rows. The R4 rows are the committed v2 CSVs. As a check, the random-search run of `yaw_aligned` (shared) and of
  `top_down` ended on the R4 point itself (no random sample beat it) and reproduces 361 and 207 exactly. Intervals are Wilson on the 1680;
  the settings are tested on the SAME episodes, so a difference is a little more reliable than overlapping intervals suggest, but rule 4
  still reads overlap as "no clear difference".

| family | setting | optimizer | TUNE success (R4 point -> best) | TEST success of 1680 | 95% interval |
|---|---|---|---|---|---|
| yaw_aligned | R4 tuned (grid) | - | - | 361 (0.215) | 0.196-0.235 |
| yaw_aligned | per_object | random | 26 -> 30 of 84 | 347 (0.207) | 0.188-0.227 |
| yaw_aligned | per_object | cma | 26 -> 37 of 84 | 399 (0.237) | 0.218-0.258 |
| yaw_aligned | per_object | bayes | 26 -> 40 of 84 | 410 (0.244) | 0.224-0.265 |
| yaw_aligned | shared | random | 14 -> 14 of 42 | 361 (0.215) | 0.196-0.235 |
| yaw_aligned | shared | cma | 14 -> 15 of 42 | 343 (0.204) | 0.186-0.224 |
| yaw_aligned | shared | bayes | 14 -> 16 of 42 | 375 (0.223) | 0.204-0.244 |
| top_down | R4 tuned (grid) | - | - | 207 (0.123) | 0.108-0.140 |
| top_down | shared | random | 9 -> 9 of 42 | 207 (0.123) | 0.108-0.140 |
| top_down | shared | cma | 9 -> 11 of 42 | 166 (0.099) | 0.085-0.114 |
| top_down | shared | bayes | 9 -> 11 of 42 | 228 (0.136) | 0.120-0.153 |

Per object, `yaw_aligned`, successes of 240 TEST episodes (each object on its own tuned parameters in the `per_object` columns):

| object | R4 | per_object random | per_object CMA | per_object Bayes | shared random | shared CMA | shared Bayes |
|---|---|---|---|---|---|---|---|
| can_upright | 0 | 3 | 31 | 17 | 0 | 0 | 0 |
| can_lying | 84 | 84 | 69 | 65 | 84 | 85 | 86 |
| can_crushed | 65 | 71 | 85 | 120 | 65 | 58 | 74 |
| bottle_lying | 102 | 102 | 102 | 98 | 102 | 92 | 101 |
| paper_cup | 63 | 63 | 63 | 63 | 63 | 62 | 65 |
| paper_ball | 47 | 24 | 49 | 47 | 47 | 46 | 49 |
| flat_wrapper | 0 | 0 | 0 | 0 | 0 | 0 | 0 |

Per object, `top_down` (shared setting):

| object | R4 | random | CMA | Bayes |
|---|---|---|---|---|
| can_upright | 0 | 0 | 0 | 0 |
| can_lying | 41 | 41 | 44 | 42 |
| can_crushed | 18 | 18 | 16 | 23 |
| bottle_lying | 38 | 38 | 44 | 43 |
| paper_cup | 63 | 63 | 10 | 66 |
| paper_ball | 47 | 47 | 52 | 54 |
| flat_wrapper | 0 | 0 | 0 | 0 |

By jaw friction 0.3 / 0.6 / 1.0 (of 560 each): per-object Bayes 60 / 158 / 192, per-object CMA 54 / 149 / 196, R4 36 / 155 / 170;
by position error 0 / 1 / 2 / 3 cm (of 420 each): per-object Bayes 198 / 131 / 54 / 27, R4 161 / 113 / 53 / 34. The gain is at
low friction (0.3) and at 0 and 1 cm error; at 3 cm error the per-object settings are below R4 (27 Bayesian, 21 CMA-ES, 24 random
against 34).

**What this says.**
* **Overall: no clear difference.** For every family and setting the intervals of the tuned and the R4 rows overlap. CMA-ES and Bayesian
  optimization were not clearly different from each other or from random search, except `top_down`: CMA-ES (166) is clearly below
  Bayesian (228), and the CMA-ES point there (jaw opening 61) hurt paper_cup (63 -> 10). With 30 evaluations and 12 to 42 noisy episodes
  per evaluation, this comparison cannot rank the optimizers; Bayesian optimization was never worse than R4, CMA-ES was in 2 of 3 families.
* **Per object, two clear gains.** can_upright goes 0 -> 31 (CMA-ES: frame 43 mm high, 59 mm back, jaws 91, i.e. grabbing the upright
  can high on its side; Bayesian 17, random 3) and can_crushed 65 -> 120 (Bayesian: frame 4 mm high, 41 mm back, jaws fully open). These
  are two of seven objects, found by 28 and 8 evaluations, and chosen after looking at seven objects with three optimizers, so treat
  them as hypotheses to test on the common set, not as a finding.
* **Overfitting is visible.** Per-object tuning gained 11 to 14 of 84 on the tuning set (CMA-ES, Bayesian) but only 38 and 49 on 1680 TEST
  episodes (+10 to +14 percent), and can_lying fell from 84 to 65-69 of 240 although its tuning score rose. Twelve tuning episodes per
  object are too few for four parameters; more evaluations per run or several tuning seeds are needed before an object-specific
  setting is believable.
* **A per-object setting needs the class from the detector** (yaw is still an oracle in `yaw_aligned`). The real detector does give a class,
  so the idea is usable; the oracle yaw is not (see M8 for yaw from the box).
* **Not found:** any setting that holds flat_wrapper (0 of 240 in every setting) or can_upright with a shared setting. The best total,
  0.244, is still a quarter of the episodes.

**Needs on the real robot.** Same as R4: arm mount, joint and gripper calibration (the 0-100 to jaw angle mapping decides what "open 91"
means), jaw friction, and the class (and for `yaw_aligned`, the yaw) from the detector. Biggest sim-to-real risk: the tuned values come from
rigid objects and the assumed contact settings (M0, M2); a parameter set tuned this finely for one simulator is the likeliest to fail on the
real arm. Nothing here changes `dev` and nothing here is proposed for it.

**Not done.** `angled`, `side`, `sweep` and `ground_push` were not tuned (they score about 0 in R4); `top_down` has no per-object
setting (compute); one optimizer seed per cell; no tuning on the common 150 cases; no test at 20 degrees of yaw error; no rerun with
more evaluations. Continue from here, if wanted: R6 uses these settings only as a starting point.

**Reproduce.** `bash research/fetch_models.sh`, `pip install -r research/requirements.txt`, then
`PYTHONPATH=research python3 -m grasp_bench.r5 tune --out research/results/r5` (resumable), `... r5 test --out research/results/r5`,
`... r5 table --out research/results/r5`. Files: `research/results/r5/` (`tune/*.json`, `test/*.csv`, `tables.md`, logs).

## M8: dev's new grab, and the wrist turned to the item (grasp_bench v2, SIM ONLY, dev commit 22d5af4, run 1)

Result in two sentences: with dev's new grab (#119) the baseline picks 146 of 1680 on the TEST seeds (0.087, 0.074-0.101) and
27 of 150 on the common set, where the old grab scored 0 of 1680 and 0 of 150. Turning the wrist across the item's long axis
raises it to 0.148 (0.132-0.166) with the true yaw and 0.124 (0.109-0.140) with a 20 degree error, but from the bounding box
alone (0.115, 0.101-0.131; 26 of 150 on the common set) there is no clear difference from no turn, so nothing is proposed for dev.

**What changed.** `research/dev_snapshot` was refreshed from dev 22d5af4 (`refresh_dev_snapshot.sh`). `baseline_dev.DevBaseline` now
follows `arm_node._run`: `plan_pick_poses` with `jaw_offset` 5 cm and the `ik_*`/`arm` values read from the snapshot of `robot.yaml`
(open 100, reach tolerance 6, `ik_grasp_height` 0.012), the new `pick` sequence ending in `carry`, and `run_moves(...,
touch_pose=grasp)`. Old constants stay in `baseline_dev` only for `positive_control`, `hold_check` and `gripper_check`, whose
placement is pinned to the Dec 24 values (`jaw_offset` 0, clearance 0.06), so the control rows are unchanged (checked: 21 of 21
`control_placed` episodes equal the committed rows). One test that expected the old IK point was updated. The `nav_bench` rows
still say dev 8c10a67 and were NOT rerun; `behavior_logic.py` in the snapshot changed (19 lines), so rerun them before citing a
`nav_bench` baseline against the new snapshot.

**Part 1, baseline (TEST seeds, run once; common set: M3's 150 reachable cases, 5 mm per trial, up to 3 attempts).**

| Objects (TEST, 240 each) | upright can | lying can | crushed can | bottle | cup | ball | wrapper | all (of 1680) |
|---|---|---|---|---|---|---|---|---|
| old grab (R2 v2, dev 8c10a67) | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| new grab, `dev_baseline` | 30 | 31 | 9 | 29 | 22 | 25 | 0 | 146 (0.087, 0.074-0.101) |
| + wrist, true yaw | 30 | 69 | 18 | 85 | 22 | 25 | 0 | 249 (0.148, 0.132-0.166) |
| + wrist, yaw error 10 degrees | 30 | 68 | 27 | 70 | 22 | 25 | 0 | 242 (0.144, 0.128-0.162) |
| + wrist, yaw error 20 degrees | 30 | 56 | 19 | 56 | 22 | 25 | 0 | 208 (0.124, 0.109-0.140) |
| + wrist, bounding box only | 27 | 57 | 4 | 58 | 22 | 25 | 0 | 193 (0.115, 0.101-0.131) |

By position error (0, 1, 2, 3 cm): baseline 62, 54, 19, 11; true yaw 103, 82, 35, 29. By jaw friction the baseline gets 7, 56 and 83
of 560 at 0.3, 0.6 and 1.0 (see the CSV; jaw pad friction is a large lever, not measured on the robot). Attempted: 1464 of 1680
(dev's IK has no solution for the other 216).

| Common set, 150 reachable cases, 5 mm per trial | first try (Wilson) | with retries (Wilson) | lying can | bottle |
|---|---|---|---|---|
| `dev_baseline` | 27 (0.127-0.249) | 32 (0.155-0.286) | 3 | 4 |
| wrist, true yaw | 34 (0.167-0.300) | 39 (0.196-0.336) | 6 | 8 |
| wrist, 10 degrees | 34 (0.167-0.300) | 39 (0.196-0.336) | 5 | 9 |
| wrist, 20 degrees | 33 (0.161-0.293) | 37 (0.185-0.321) | 5 | 8 |
| wrist, box only | 26 (0.121-0.242) | 29 (0.138-0.264) | 3 | 5 |

On the 150 common cases every interval overlaps (150 is too few per object to separate them); the TEST-seed table has 1680 episodes
and is the stronger evidence. **The queue's one-off figure of 37 of 150 was not reproduced: this run gives 27 of 150** (per object:
upright can 7, cup 5, ball 8, bottle 4, lying can 3, crushed can 0, wrapper 0). I do not know what that run differed in; the
likeliest causes are the motion config (this run reads `reach_tolerance` 6 and speeds from `robot.yaml`) or the grasp height. The
27 stands for this code. The wrapper is never picked (0 in every row, as with the scripted families in R4) and the crushed can almost never.

**Part 2, the wrist.** `grasp_bench/dev_wrist.py`. Only wrist_roll in `pre_grasp`, `grasp` and `lift` changes; the jaws close along
`pan + roll` (checked against forward kinematics: within 2.8 degrees, a constant offset that is corrected for). Where dev's 5 cm
`jaw_offset` goes matters: dev puts it toward the arm, which is right only at roll 0. With the wrist turned, putting it along the
closing axis (fixed jaw before the item, the other side of it moving in) is better on the TUNE seeds, 262 of 1680 (0.156,
0.139-0.174) against 225 (0.134, 0.118-0.151) when the radial offset is kept; baseline 150 (0.089, 0.077-0.104). The closing-axis
version is used for every TEST row. Choice made on TUNE seeds only, TEST run once per variant. `box` takes the footprint of the
true shape in base_link x and y, each side times 1 plus a 8 percent Gaussian error (an assumption, seeded), and turns only when
one side is at least 1.3 times the other; a bounding box cannot tell +30 from -30 degrees, so it snaps to the nearer axis, which is
wrong by up to 45 degrees for items on the diagonal. The upright can scored 27 against 30, probably because noise made some round items look elongated (not checked), and the box
method hurt the crushed can (4 against 9), where the long side is only 1.7 times the short one.

**What it means.**
* The new grab is a real improvement over the old one in this sim, but 9 percent is still low, and the flat wrapper and crushed
  can are almost never picked. This run did not analyse why the other attempts fail.
* The part that matters for dev is yaw. Long items go from 13 percent (lying can) and 12 percent (bottle) to 29 and 35 percent with the true
  yaw, and about half of that gain stays with a 20 degree error (both 23 percent). The detector gives a box, not a yaw: a rotated box or the mask's principal
  axis would be needed. Nothing here shows that a box alone is enough, so this is NOT proposed for dev. Dev is under the feature
  freeze in any case; Bryan decides.
* On the real robot the shortest test is: lying bottle on the floor at three headings, with `wrist_roll` set by hand to the heading.
  This needs the wrist-roll calibration (zero and direction) first; the sim assumes roll 0 closes along the arm.

**Reproduce.** `bash research/refresh_dev_snapshot.sh`, then `bash research/m8_sweep.sh tune`, `... test closing`,
`... common closing` (about 35 minutes on 2 cores in total). Tests: `research/tests/test_dev_wrist.py`. Files:
`research/results/grasp_bench_v2_m8_*.csv`, `research/results/grasp_log/m8_*.jsonl.gz`.

**Not done.** No friction sweep per variant beyond the three levels; no per-frame error form; `s10`/`s20` use one yaw draw per
episode (the same draw `scripted.est_yaw` gives); the box model's 8 percent noise is a guess; the 37-of-150 difference is not
explained.

## M3: common test set, 5 mm error in two forms, first try and retries (grasp_bench v2, SIM ONLY, held-out cases, run once)

Result in two sentences: on 150 reachable cases at 5 mm error, the best scripted grasp (`yaw_aligned`, oracle yaw) lifts and holds
60 of 150 on the first try (0.33-0.48) and 63-64 with up to two retries, and dev's waypoints still score 0 of 150. Position
error of 5 mm does not clearly hurt (65 of 150 at 0 mm), per trial and per frame (mean of 5) look the same, and retries add only
3 to 6 trials, so all of these differences are inside the intervals.

* **Cases.** `research/cases/common_150_reachable.json` (150 cases) and `common_200_full.json` (the same 150 plus 50 that fail
  the reach test). Seeds 3000 upward, not used for tuning (TUNE 1000-1019) or earlier TEST rows (2000-2019). Every case holds
  object, size scale, mass, friction (jaw-object), floor friction, servo lag, torque scale, true pose in the arm base frame
  (and in base_link) and the random error directions; the error size and form are run settings. Loader and checker are
  plain Python (`grasp_bench/cases.py`), schema `curiosity.grasp_cases/1`, so another simulator can read the file.
* **Reach test (the agent's rule, method independent).** A case is reachable when `ik.solve` finds a gripper frame 3 cm above the
  floor over the TRUE position at one of the approach pitches 90, 75, 60, 45 degrees. The 150 are drawn like every v2 episode
  (pick zone, |y| up to 0.20 m) and kept when they pass. The 50 unreachable cases are drawn from a wider area (x 0.35-0.68 m,
  |y| up to 0.30 m) and must fail the same test; 4 of them were still attempted by `yaw_aligned` and by `top_down` and 3 of
  those 4 succeeded in each (per trial), so the test is a little too strict. It says nothing about whether a method can grasp
  in general: only 10, 0, 13 and 23 of the 150 reachable cases were attempted by
  `angled`, `side`, `sweep` and `ground_push`, because their own approach poses have no IK solution.
* **Mix.** The 7 objects take turns: 21 or 22 reachable cases per object (150 in all), 7 or 8 unreachable ones per object.
* **Error forms (the agent's choice, one magnitude).** `per_trial`: one estimate off by 5 mm in a random direction (as the 0-3
  cm levels of v2). `per_frame`: 5 detections, each off by 5 mm in its own direction, the planner gets their mean (so
  the size of the error is 5/sqrt(5) = 2.2 mm RMS; a test checks it). Exported as `error_model` `per_trial` or `per_frame`,
  `error_sigma_m` 0.005, `frames_averaged` 5. This answers Christopher's open question in `docs/SIM_MATCHING.md`
  ("per frame or per trial?") only for our sim: both are run. The oracle yaw error of `yaw_aligned_s20` is drawn once
  per case and is the same on every attempt.
* **Retries.** Up to 3 attempts per trial on the same simulation, nothing is reset: the arm stays where it ended, the object
  lies where it ended up. The planner gets a new estimate of where the object lies now (new error draw, same size and form).
  A retry happens only if the first attempt was made, the object is on the floor (within 2 cm of its resting height), inside the
  pick zone and has not tipped (more than about 14 degrees). `First try` is attempt 1 only and is the same number a one-attempt run
  gives (tested). Records have `attempt` 1-3 (`export check` reads them; all valid).
* **Table** (reachable 150: successes first try / with retries; 0 mm is the same cases with no error, for context):

| Method | 0 mm | 5 mm per trial | 5 mm per frame (x5) |
|---|---|---|---|
| dev_baseline | 0 / 0 | 0 / 0 | 0 / 0 |
| scripted_top_down | 43 / 44 | 36 / 41 | 40 / 40 |
| scripted_yaw_aligned (oracle yaw) | 65 / 68 | 60 / 64 | 60 / 63 |
| scripted_yaw_aligned_s20 | 59 / 62 | 50 / 56 | 57 / 57 |
| angled, side, sweep, ground_push | 0 / 0 | 0 to 1 / 0 to 1 | 0 / 0 |

  Full table with Wilson intervals, the full 200 and mean simulated seconds per trial:
  `research/results/grasp_bench_v2_m3_summary.csv` (printed by `m3_table`).
* **What the numbers say.** (1) Only `top_down` and `yaw_aligned` grasp anything; knowing the yaw is worth 20 to 24 trials of 150 over
  `top_down` (per trial 0.33-0.48 against 0.18-0.31, no overlap; per frame 0.33-0.48 against 0.20-0.34, they just touch). The
  yaw here is the oracle's; the 20 degree error version sits between the two. (2) 5 mm error costs 5 to 9 trials of
  150 for those methods but every pair of intervals overlaps, so there is no clear difference. (3) Per trial against per frame: no clear
  difference at 5 mm. (4) Retries: +3 to +6 of 150, no clear gain at this size; of the 200 trials of `yaw_aligned` (per trial) 35 ended because the object tipped, 32 ran out of attempts, 8 because the object was no longer on the floor and 2 because
  it left the zone. `can_upright` and `flat_wrapper` scored 0 for every method (no pinch window from above, as in R4).
  (5) The mean simulated time per trial, retries included, is 19-22 s for the two best methods (summary CSV).
* **Not done / caveats.** The retry rule is a simple one, not a recovery policy (that is R6); an object that tips is given up.
  Success on the common set is not comparable with the v2 rows (reachable cases only, friction drawn 0.3-1.2 per case, 5 mm instead
  of 0-3 cm); do not mix them. No CMA-ES or any retuning was done; scripted parameters are the R4/M0 ones tuned on TUNE seeds.
  The common set has not been run in Christopher's sim yet (M4), so this file is only a proposal for the shared set. Jaw
  friction is the case's own value (0.3-1.2), not a swept variable here.
* Reproduce: `PYTHONPATH=research:src/trash_vision python3 -m grasp_bench.cases make research/cases`; `bash research/m3_sweep.sh`
  (about 15 minutes on 2 cores); `PYTHONPATH=research:src/trash_vision python3 -m grasp_bench.m3_table research/results`.
  Records: `research/results/grasp_log/m3_<method>_<setting>.jsonl.gz`.

## M0: contacts and geometry fixed, every row rerun (v2, SIM ONLY)

Result in two sentences: with realistic contacts, the 0.267 m arm mount and the gripper command kept
during moves, the best scripted grasp (`yaw_aligned`, oracle yaw) lifted and held 361 of 1680 TEST
grasps (0.215, Wilson 0.196-0.235; 0.064 at jaw friction 0.3, 0.277 at 0.6, 0.304 at 1.0), against 5 of 560 in v1, while dev's
own waypoints still score 0 of 1680. Jaw friction decides everything (almost nothing is held at 0.3), position error of
2 to 3 cm cuts the rate by two thirds or more, and the upright can and the flat wrapper are never held.

What changed from v1 (all other rows below this section are v1 and wrong, do not cite):

1. **Contacts.** `solref` 0.004 1, `solimp` 0.95 0.99 0.001 0.5 2 on every geom, step 2 ms, from
   `notes/2026-12-23-contact-stiffness.md`. Test `test_grasp_bench_v2.py`: a 13.5 g object squeezed with 10 N per side overlaps the
   pads by 0.19 mm (limit 1 mm; MuJoCo's default contacts overlap more, also tested).
2. **Geometry.** Arm base 0.267 m ahead, shelf top 0.2005 m, shelf 0.124 x 0.115 m (assumed centred under
   the base), camera 0.627 m high, 90 mm wheels, all from `docs/ROBOT_GEOMETRY.md`. `scene.build` reads
   `MOUNT` at call time and `ik` caches one model per mount (tests). The dev snapshot was refreshed to dev
   commit 8c10a67, which has the same geometry and the item-56 fix. nav_bench has no wheel radius or arm
   mount of its own; it takes camera and behaviour from the snapshot.
3. **Gripper hold.** `Scripted._move` starts every move from the last commanded pose, not the measured one
   (`GraspSim.last_command`; test). dev's `arm_safety` in the snapshot is item 56's fixed version.
4. **Jaw friction is a variable.** `grasp_bench.run --friction 0.3,0.6,1.0` runs every case at each value
   instead of drawing 0.3-1.2. All v2 rows above use 0.3, 0.6 and 1.0 (1680 episodes per method, so
   three times the v1 trials). Scripted parameters were retuned on the TUNE seeds at friction 0.8
   (`scripted_tuned.json`, `grasp_bench_v2_scripted_tuning.csv`).
5. **Reach.** `grasp_bench_v2_reach.csv`: straight down with the gripper frame 2 cm up now reaches x 0.56 m (v1: about 0.42 m).

Contact tables (`PYTHONPATH=research python3 -m grasp_bench.contact_tables --out-dir research/results`; TUNE seeds, 20 per cell,
oracle yaw, no aim error, best of 27 opening x height x gap combinations per object chosen at friction 0.8 on 5 seeds;
`grasp_bench_v2_contact_by_friction.csv`, `..._by_aim.csv`; the `_x2` files are the same at twice the stiffness and a 1 ms step).
Held out of 20 by jaw friction:

| Object | 0.2 | 0.3 | 0.4 | 0.5 | 0.6 | 0.8 | 1.0 |
|---|---|---|---|---|---|---|---|
| can upright | 0 | 1 | 6 | 10 | 12 | 10 | 10 |
| can lying | 0 | 0 | 0 | 8 | 6 | 9 | 15 |
| can crushed | 4 | 3 | 2 | 11 | 13 | 15 | 15 |
| bottle lying | 0 | 0 | 7 | 15 | 16 | 18 | 18 |
| paper cup | 2 | 4 | 7 | 9 | 10 | 11 | 12 |
| paper ball | 0 | 0 | 0 | 2 | 5 | 17 | 17 |
| flat wrapper | 0 | 0 | 0 | 0 | 0 | 0 | 0 |

Twice the stiffness gives 345 of 980 against 320 of 980 in this table and 226 of 400 against 216 of 400 in the aim table, so
the totals hardly move, but single cells move a lot (lying can at 0.6: 6 against 15 of 20; at 0 mm aim 9 against 18),
so read one cell as plus or minus 5 of 20. The best opening was 50 for five of seven objects (the note found 100 for all), grasp height 12 to 30 mm, gap 30 to 50 mm.
Held out of 20 by aim error (friction 0.8): lying can 9 / 9 / 10 / 8 / 8, crushed can 15 / 14 / 11 / 10 / 6,
bottle 18 / 16 / 13 / 11 / 7, paper ball 17 / 16 / 10 / 6 / 2 at 0 / 5 / 10 / 15 / 20 mm.

Comparisons (intervals from the table above): `yaw_aligned` 0.215 against `top_down` 0.123 do not overlap, so aligning the
gripper to the long axis helps (it needs a yaw from the detector, which today gives none); with a 20 degree yaw error it is 0.178, between the two
(overlaps `yaw_aligned` at its edge, clearly above `top_down`). The angled, side, sweep and ground-push families still score about 0, so
most of their episodes are not even attempted (30-300 of 1680 reached a grasp), because the IK finds no pose for the tuned approach angle at this mount; this has not been looked into further. Not fixed here (open items M1-M3): shared export format, auditing jaw hulls and gripper force, the common test set. Objects are rigid.
Aim error matters a lot: `yaw_aligned` holds 161, 113, 53, 34 of 420 at 0, 1, 2, 3 cm.

## M2: audit of grasp_bench's own physics (v2 unchanged, SIM ONLY, TUNE seeds, nothing measured)

Result in two sentences: no proven error was found, so grasp_bench stays at v2 and no row was rerun. What moves the score is the
friction-cone solver setting (`impratio`, cone type): v2's setting is already on the safe side, since a stiffer cone raises holds (`impratio` 30:
+6, `noslip` 5: +13 of 120) and a softer one wrecks them (`impratio` 1: 0 held), and a gripper limit under about 35 percent of 3.35 N m.

The queue note "best scripted grasp won only 3 of 9" came from v1; on v2 the same family holds 73 of 120 lying cans and bottles at jaw friction
0.3, 0.6 and 1.0 (111 of 120 reachable, 0.3: lowest). Command:
`PYTHONPATH=research python3 -m grasp_bench.audit --out research/results/grasp_bench_v2_audit.csv` (variants run in several calls with `--only` and `--append`;
per-episode rows in `..._audit_episodes.csv`). Setup: `scripted_yaw_aligned` (tuned, oracle yaw), `can_lying` and `bottle_lying`, no aim error, TUNE seeds 1000-1019,
friction 0.3 / 0.6 / 1.0, 120 episodes per variant, the same episodes each time; ONE change per variant. "Net" = episodes gained minus lost against the baseline on the same episodes.
Chaos floor: a 1 ms step (same contacts) gave +1 / -1, and most small changes show 1-4 flips each way, so read |net| of 5 or less as noise.
The tuned parameters are TUNE-seed tuned, so absolute numbers are a little optimistic; the TEST rows are in the M0 section.

| Rank | Variant (one change) | Held of 120 | Net |
|---|---|---|---|
| 1 | `impratio` 1 (MuJoCo default) | 0 | -73 |
| 2 | pyramidal friction cone | 14 | -59 |
| 3 | `impratio` 3 | 29 | -44 |
| 4 | gripper torque limit 25 percent (0.84 N m) | 44 | -29 |
| 5 | arm base 2 cm farther forward (parameters tuned at 0.267 m, so partly retuning) | 62 | -11 |
| 6 | `noslip` 5 iterations | 86 | +13 |
| 7 | `impratio` 30 | 79 | +6 |
| 8 | gripper 100 = jaw 60 degrees (not 100) | 67 | -6 |
| 9 | MuJoCo default `solimp` | 68 | -5 |
| - | all others (stiffness x0.5 / x2, 1 ms step, no torsional friction, gripper 35-100 percent, 0 = jaw 0 deg, 100 = jaw 80 deg, servo lag 0 or 0.12 s, torque scale 1.0 or 0.7, floor friction 0.7, mass x0.5 / x2, arm base 2 cm closer, 1 cm lower / higher) | 70-75 | -3 to +2 (noise) |

What this means, one cause at a time:

* **Contacts and solver.** A tilted-plane check (`grasp_bench.friction_check`, `grasp_bench_v2_friction_check.csv`) shows v2's contacts do not creep
  (0.02 mm in 2 s at 0.8 of the friction limit; slides 2.5 m at 1.2 times it), also at `impratio` 1 (0.22 mm). So the big drops at low `impratio` are not simple
  creep: they appear when a rolling cylinder is pinched. Because raising the stiffness of the cone or adding `noslip` only raises the scores, v2 is conservative
  here, not generous. I did NOT adopt it: no measurement or proven error says which value is right, and changing it only to raise a score is against the README rules.
  Anyone comparing with Christopher's sim should set the cone and `impratio` equal first (open item M4).
* **Jaw collision pieces against the real STL** (`grasp_bench.jaw_hull_check`, needs `trimesh rtree`, `grasp_bench_v2_jaw_hull_check.csv`): the 12 CoACD pieces
  have 1.065 (fixed jaw) and 1.048 (moving jaw) times the volume of the real STL (they overlap each other, so this slightly overstates), and stick out of the real surface by
  at most 5.0 mm and 3.9 mm (95th percentile 3.3 and 2.5 mm). The effect on a grasp was not tested: that needs hulls shrunk to the STL, not done.
* **Gripper force.** Limit 50 percent of the model's 3.35 N m is 1.68 N m. Search-result titles of vendor pages give the STS3215 as 30 kg.cm at 12 V (about 2.9 N m) and 19 kg/cm
  at 7.4 V (about 1.9 N m); I did not read the datasheet itself (TODO: Bryan or a later run to confirm and say which supply the robot uses). Holding is unchanged from 35 to 100 percent
  of 3.35 N m (+/-2) and falls apart at 25 percent (-29), so a real limit of 50 percent of a 7.4 V servo (about 0.95 N m) would sit just above that edge: worth a real squeeze test.
* **0-100 to jaw angle.** Making 100 equal 80 degrees changes nothing (+2); 60 degrees costs 6. Only the opening matters here, and the wide opening is not needed
  for these objects. The mapping still needs the real calibration.
* **Randomized settings** (servo lag, torque scale, floor friction, mass): no effect beyond noise on lying cans and bottles.
* **Arm mount**: 2 cm farther forward costs 11 (tuned at 0.267); 2 cm back, 1 cm up or down, nothing. Position of the shelf matters more than its height.
* **Not tested here**: rigid objects (a real can and bottle deform, which makes grips bigger or smaller; cannot be varied in rigid primitives), object friction range (already
  a variable in every table), unreachable and other objects, the upright can and the flat wrapper.

## M1: shared-format export (grasp_bench v2, SIM ONLY)

Result in two sentences: `grasp_bench` now writes one `curiosity.grasp_trial/1` record per episode (unreachable targets
included, `attempted: false`), every record passes `grasp_log.dumps`, and rerunning all nine v2 TEST rows with `--jsonl`
reproduced the committed CSVs column for column, so every total is unchanged (dev_baseline 0 of 1680, top_down 207,
yaw_aligned 361, yaw_aligned_s20 299, angled 1, side 1, ground_push 1, sweep 0, control_placed 37 of 420). The R2 and R4
rows in the M0 table can therefore be regenerated from the records alone (`grasp_bench.export row FILE`): successes, attempted
counts, Wilson intervals, the split by jaw friction and by position error all match the table above. No score changed and
the benchmark version stays 2.

* Records: `research/results/grasp_log/grasp_bench_v2_<method>_test.jsonl.gz` (9 files, 576 KB in total, 13 860 lines). Check with
  `PYTHONPATH=research python3 -m grasp_bench.export check research/results/grasp_log/*.gz` (all valid, 0 problems);
  compare with the CSV (`export compare CSV FILE`, also one episode at a time).
* Field mapping, frame (arm base frame = world minus the mount 0.267 / 0 / 0.2005, floor at z -0.2005 m), failure words and
  what is null (load, temperature, `hold_s` on failures, `frames_averaged`, `estimate.yaw_rad` except `yaw_aligned*`):
  `research/grasp_bench/README.md`, section "Shared-format records". Choices are the agent's.
* Failure words on the dev baseline (1680 records), by the rule in `export.classify_failure`: missed 873, pushed_away 653,
  outside_zone 129, unreachable 18, slipped 7. These words are derived from bench measurements, not observed; they will change if
  the rule thresholds change (5 cm push, 5 N floor force).
* Reproduce: `PYTHONPATH=research python3 -m grasp_bench.run --method <method> --seeds test --friction 0.3,0.6,1.0 --out /tmp/x.csv --jsonl research/results/grasp_log/grasp_bench_v2_<method>_test.jsonl.gz` (same flags as the M0 rows; `control_placed` as well).
* Not done here: the same export for `nav_bench`/`camera_gap` (not grasps); retries (`attempt` 2+, the bench has none); a
  per-sample CSV (`files.samples` is null). For M3 the record's `estimate.error_model` already separates `none` and `per_trial`;
  `per_frame` needs a new error model in the bench.

## R2: grasp_bench baseline (V1, WRONG GEOMETRY, DO NOT CITE; v2 in the M0 section) (SIM ONLY, TEST seeds, run once)

Result in two sentences: with dev's current waypoints, mount and gripper
values, 0 of 560 simulated grasps lifted an object, mostly because dev's IK
refuses 74 percent of the episodes (out of reach or outside the zone) and, where it does not, the
gripper lands on the object instead of around it. A hand-placed object in the
open gripper also scored 0 of 140, but a floating object is held by the jaws
in many placements, so the failure is the geometry of grasping from above at
floor height, not the physics model. Details, all from the CSVs named above:

1. **Reach.** 388 of 560 episodes had "target not reachable by the arm" from
   dev's `plan_pick_poses` (approach angles -90, -75, -60 degrees, gripper
   frame at 0.03 m, mount x 0.115 m); 26 more were refused because the
   estimated position, shifted by the 0-3 cm error, left the 0.35-0.56 m zone.
   The farthest attempted object was at x 0.444 m. The zone in STATE.md goes to
   0.56 m, so most of it is out of reach with this mount. The mount x is dev's
   placeholder (TODO: Bryan), so this is a number to recheck once it is
   measured, not a fact about the robot.
2. **Where the gripper lands.** Dev aims the gripper frame (the fixed fingertip)
   at the object centre. Of the 146 attempted episodes, the object ended
   more than 2 cm from where it started in 97, and 28 ended with
   "arm did not reach ... within 10 s; stowed" (the arm was blocked, most
   likely by the object or the floor). `dev_says_held` (the gripper stayed
   open 5 units) was 0 in all 146, in agreement with the 0 successes.
3. **Opening.** `grasp_bench_v1_opening.csv`: pinch window = how far along the
   closing axis (m, from the gripper frame) the object centre may sit so that it
   fits between the open jaws and the closing jaws squeeze it, with the
   vertical gripper at 0.03 m. At dev's open value 50 (45 degrees): can_lying
   0.034-0.044, can_crushed 0.030-0.038, bottle_lying 0.034-0.042, paper_ball
   0.036-0.044 (windows 10-12 mm wide). No window at all for can_upright and
   flat_wrapper at either 50 or 100, and for paper_cup at 50 (at 100: 0.044-0.056).
   So these cannot be taken straight from above with the current jaws,
   whatever the position error is. By hand, with the true STL meshes instead
   of the hulls, 28 to 51 of 576 sample points of an upright can lay inside
   the moving jaw at offsets 3.4-7 cm for a 45 degree jaw, and 26 to 27 at
   3.4-4.0 cm for a 100 degree jaw (6 at 5 cm, 2 at 6 and 7 cm). So the
   upright can result holds up for the real mesh except for a near miss at
   full opening and 6-7 cm.
4. **Holding works in the physics.** `grasp_bench_v1_hold_check.csv`: with the
   object floating between the open jaws 0-5 cm above the fingertip and the jaws
   commanded closed, 24 placements per object: can_upright 20 held, can_lying
   13, can_crushed 9, bottle_lying 15, paper_cup 16, paper_ball 4,
   flat_wrapper 12 (nominal friction 0.8, no lag, full torque). The
   moving jaw is a lever that closes like scissors. For a can lying on the
   floor the jaw rode over the top and pushed it out in the traces I looked at,
   and dev's IK cannot place the gripper frame lower than about 0.016 m at x 0.40 m
   (0.012 m has no solution; joint limit), which would be needed to get the object centre a few cm above
   the fingertip. No success in two hand sweeps with the placed object
   (128 and 72 combinations of grasp height 0.012-0.06 m, position shift and
   open value, 5 TUNE seeds each; many of the second sweep had no solution).
5. **Dev's pick sequence loosens the grip.** In the first control run, every
   move in `arm_safety._move` starts its command from the measured gripper
   value, so while a jaw is stalled on an object the command jumps back to the
   stall position and the squeeze drops until the speed profile closes it again;
   the held can slipped out (seen with the first version of the control). This is dev code running unchanged in the sim; I
   did not check it on the real servo. The control now keeps the command
   closed (`_KeepSqueezing`) to separate this effect from the geometry.

Assumptions that most affect these numbers: the arm mount x/y (dev's
placeholder), the gripper 0-100 to joint-angle mapping, the 12-piece jaw
decomposition, rigid objects, friction values, servo gains from the official
model. Position error, mass, friction, torque and lag are randomized but with
0 successes their effect cannot be read yet. Limits: no chassis, hoop or mast
in the scene; a score of 0 for both rows means R4 first has to find any grasp
that scores above 0 (see the note in QUEUE.md).

## R1: nav_bench baseline (V1, WRONG GEOMETRY, DO NOT CITE; v2 in the M0 section) (SIM ONLY, TEST seeds, run once)

No methods are compared yet; this is the reference row every later navigation
item (R14-R22) is measured against. Per layout (items/min with 95% interval
over 10 seeds x 3 litter sets, collisions per episode): open yard 0.86
(0.70-1.02), 0.0; corridor 0.60 (0.48-0.72), 13.1; yard with obstacles 0.59
(0.47-0.71), 25.8; walls and corners 0.41 (0.31-0.52), 26.2. Full table:
`research/results/nav_bench_v1_dev_baseline_test.csv`.

What the baseline does badly in this sim (each is a hypothesis about dev until
a real test confirms it, not a finding about the robot):

* Open yard: coverage 0.93 but the robot spent on average 226 s per episode
  outside the 8 x 8 m field (open-yard mean 226 s of 600 s; 289 s in the sparse cells). Odometry
  turning loss (assumed 0.85) rotates the rows, so the lawnmower leaves the
  area; final odometry error averages 4.5 m.
* Walls, corners and obstacles: collisions are mostly slow contacts while the
  robot drives along a wall or squeezes past a pole (the contact counter
  re-arms after 1 s free). Coverage drops to 0.59-0.73.
* False picks (a pick with nothing in the zone) average 3.8 per episode, mostly
  from false-positive detections and from odometry error in the blind stretch.

Assumptions that most affect these numbers and need a real measurement: the
turning loss (0.85), the sonar positions and cone, the detector probability
and false-positive rate, and the arm cycle times (8 + 4 + 3 s). R23 will vary
them. Grasp success is fixed at 100 % here (grasping is `grasp_bench`).

## R3: camera and drive gap study (V1, WRONG GEOMETRY, DO NOT CITE; v2 in the M0 section) (SIM ONLY, geometry from CAD, nothing measured)

Result in two sentences: with the current mounting (0.642 m, 35 degrees down,
landscape) the pick zone (0.35-0.56 m ahead) is completely out of view and the
item is lost at 0.76 m, so the last 0.36 m (1.8 s) is driven blind; with the
odometry error `nav_bench` produces that costs about 1.2 cm median error and
89 percent of drives land within 2 cm, which falls to 47 percent if the robot
has 5 percent distance error and 5 deg/m heading drift. Steeper pitch shortens
the blind stretch but pulls the far edge of the view in, and no single-camera
fix on this mast shows the whole zone without giving up the search range.

All numbers: `research/results/camera_gap_v1_*.csv`. Visible means inside the
image by 0.10 at the bottom (dev's `blind_trigger_floor_y` 0.90) and 0.05 on the
other sides (assumed, the detector box must fit); `no_margins` columns show the
bare field of view. The camera sits 0.1575 m right of the centre line, so the
centre line `y = 0` is off the optical axis.

1. **Current mount.** Visible floor on the centre line 0.76 to 2.43 m ahead
   (0.69-2.73 m with no margins on the optical axis). Whole-zone visible
   fraction 0.00. Item last seen 0.76 m ahead, 0.36 m before dev's
   `blind_pick_x` 0.40. Items 0.10 m to either side are lost at the same
   distance.
2. **Error of the blind stretch** (`camera_gap_v1_fixes.csv`, item at y 0,
   median / 90th percentile in cm, share within 2 cm; detection pixel noise
   0.005 of the image and 1 degree bearing error at hand-off are assumptions):
   perfect odometry 0.69 / 1.39 / 0.985; good (1 % scale spread, 1 deg/m) 0.78 / 1.48 / 0.981;
   `nav_bench` (2.5 % bias, 1.4 % spread, 2.7 deg/m, measured by driving that
   sim straight 0.94 m with 60 seeds) 1.24 / 2.03 / 0.891; poor (5 %, 3 %,
   5 deg/m) 2.09 / 3.43 / 0.466; bad (10 %, 5 %, 8 deg/m) 3.82 / 6.08 / 0.137. The 2.5 %
   bias can be calibrated away; the heading drift cannot be unless a gyro is used.
3. **Pitch needed to see the whole zone** (`camera_gap_v1_pitch_windows.csv`,
   zone |y| <= 0.10). Landscape at 0.642 m: 64.5 to 82.5 degrees; the far edge
   at 64.5 degrees is only 0.87 m, so nothing beyond 0.9 m is seen: this
   is not usable for search. Landscape at 0.45 m needs 61 degrees (far edge 0.74 m),
   at 0.85 m needs 67 degrees (far edge 1.0 m). Portrait at 0.642 m shows the
   whole zone only for |y| <= 0.05 at 63 degrees or more (far edge 1.25 m); for
   |y| <= 0.10 no pitch works because the 41 degree width cannot reach 0.10 m left
   of the centre line from 0.1575 m right of it. Portrait at 0.75 m needs 55
   degrees (far edge 1.9 m) for |y| <= 0.05.
4. **Partial fixes** (item y 0, `nav_bench` odometry): landscape 45 degrees
   blind 0.195 m (1.0 s), 0.75 cm median, 0.999 within 2 cm; landscape 55
   degrees blind 0.065 m (0.3 s), 0.44 cm; portrait 35 degrees blind 0.185 m
   but 0.335 m for an item 0.10 m left; portrait 50 degrees no blind drive on
   the centre line, 0.275 m on the left. Far edge: landscape 45 degrees 1.54 m,
   55 degrees 1.12 m; portrait 50 degrees 2.04 m (see footprint CSV).
5. **Second camera** (illustrative: 0.30 m high, x 0.30, y 0, 64 degrees down;
   not in the CAD, arm and hoop occlusion not checked): shows the whole zone
   with no blind drive and 0.19 cm median detection error, because it is close
   and steep. Wrist camera (`camera_gap_v1_wrist.csv`, illustrative: over the
   zone at 0.15 or 0.25 m): a straight-down view at 0.25 m covers 0.29 m wide
   ground and 0.73 of the zone; it depends on the arm pose, which this study
   does not compute.

Ranking by what the numbers support (blind drive is the cheapest because it is
already implemented):

1. Keep the blind final drive, and make it better with a gyro or with
   odometry calibration (not run here: this study did not separate the scale
   and the drift contributions, only the levels in the table).
2. Raise the pitch from 35 to about 45 degrees on the existing camera: blind
   stretch 0.36 to 0.20 m, far edge 2.4 to 1.5 m. It is a mount change only.
   Whether 1.5 m is enough for search is a `nav_bench` question (R14/R15), not
   answered here.
3. Portrait at about 50 degrees: no blind drive for items on the centre line,
   far edge 2.0 m, but items 0.10 m left of the centre line still need a 0.28 m
   blind drive and the detector's wide-view use is lost sideways (0.66 m wide at 1 m
   instead of 1.15 m).
4. Second camera or wrist camera: removes the blind stretch, costs hardware,
   wiring, a second inference or a switch, and needs real mounting numbers.
5. Single-camera pitch of 64 degrees or more: sees the zone but loses
   search range. Not recommended.

What the real robot must confirm (shortest test): put a can on the floor at 0.60,
0.70, 0.80 and 0.90 m ahead of base_link on the centre line and look at the live
image: the nearest distance where the whole can is inside the image (with a 10
percent bottom margin) is the real `x_item_lost`; then run one blind drive of
that distance and measure how far the can ends from the arm's pick point. These
are the three numbers this study cannot know: real mast height and pitch, the
real centre of the arm (mount y is 0 only by dev's placeholder) and the real
heading drift of the wheels.

Not done here: occlusion by the arm, hoop and mast, lens distortion, rolling
shutter blur while driving, motion blur at 0.2 m/s, detector range limits (a can
may stop being detected well before the far edge), and a camera yaw.


## R4: scripted grasp families (V1, WRONG GEOMETRY, DO NOT CITE; v2 in the M0 section) (SIM ONLY, TEST seeds, run once)

Result in two sentences: no scripted family got above 1 percent of 560 simulated
grasps (best: gripper yaw aligned to the object, 5 of 560 = 0.009, Wilson
0.004-0.021, with an oracle yaw the detector does not give today), and every
success was a lying can or bottle at a position the arm could reach; top-down,
angled, side, sweep and ground-push without the yaw scored 2, 0, 0, 0 and 0.
The two biggest reasons are reach (only 75-125 of 560 episodes had an IK
solution, because the arm at the placeholder mount cannot reach the floor beyond
about x 0.42 m) and the squeeze: where an object was lifted it often sagged out
of the jaws during the 2 s hold. Because the numbers are this small, "no clear
difference" applies between all families except that the two yaw-aligned rows
and `top_down` are the only ones above 0.

Method, all in `research/grasp_bench/`: `scripted.py` (one parametrized policy
plus a preset and grid per family), `ik.py` (numerical IK on the benchmark model
with robot.yaml joint limits), `tune_scripted.py` (same budget per family: its
whole grid, 8 to 18 points, each on 3 TUNE seeds x 7 objects x error 0 and 2 cm = 42
episodes, rank by successes then lifts then attempts; every point in
`grasp_bench_v1_scripted_tuning.csv`, chosen values in `scripted_tuned.json`).
Policies see the estimated position only; `yaw_aligned` also gets the true yaw
(plus a Gaussian error for the `_s20` row). Waypoints: hover pose, standoff 0.10 m
back along the approach axis, grasp, close (command 0, then a 0.5 s hold), lift
0.15 m straight up (IK), judge after the standard 2 s hold. The run ends at the lift
pose, not at stow (dev's baseline ends at stow, so times are not comparable).
Joint-space moves at dev's 30 deg/s; no hoop, mast or chassis in the scene.

1. **Reach limits everything** (`grasp_bench_v1_reach.csv`, max reachable
   gripper-frame x at y = 0, mount x 0.115 m): at frame height 0.03 m, 0.40 m
   straight down, 0.44 m at 60 degrees pitch, nothing at 30 degrees or less;
   at 0.10 m, 0.44 to 0.52 m for pitches 90 to 30. A random sample of
   joint space (100000 poses, not saved) found no pose with the gripper axis
   within 10 degrees of horizontal and the frame below 8 cm at x > 0.3 m,
   so side approaches at floor height do not exist for this arm and mount.
   The side family (45 degree pitch, hand rolled) could only reach 75 of 560.
   The pick zone runs to 0.56 m; mount x is dev's placeholder (TODO: Bryan), so
   the reach rows are the first thing to recompute when it is measured.
2. **What scored.** Successes: `yaw_aligned` 5 (can_lying 4, bottle_lying 1; error
   0 cm: 3, 2 cm: 2), `yaw_aligned_s20` 3 (can_lying), `top_down` 2 (can_lying 1,
   bottle_lying 1). Never an upright can, cup, ball, crushed can or wrapper: they have
   no pinch window from above (R2 finding 3), and the angled and side families
   did not find one either in this grid. A 20 degree yaw error kept 3 of the 5.
3. **Lifted then lost.** `yaw_aligned` lifted the object 10 cm at some point in 12
   episodes but held it in 5. In the one traced case (can_lying, seed 1002, a
   0.12 kg part-full can, friction 0.63) the can rose to 0.152 m and slid down to
   0.063 m during the hold: the gripper stalled at value 38 with the
   50 percent torque limit. So for heavier litter the squeeze, not the geometry,
   is the limit; R6 (load feedback) and the real jaw pad friction matter here.
4. **Tuning was thin.** Hand-picked grids of 8-18 points on 42 episodes with at
   most 1 success each; the chosen parameters differ little from the
   next-best ones, and R5 (CMA-ES, Bayesian optimization) is the item that
   searches properly. A dense side search on `yaw_aligned` (z 0.012-0.04, off
   0.03-0.06, open 50/100, 8 TUNE seeds, error 0, only objects x < 0.42, 480
   episodes, not saved) gave 10 successes, all can_lying and bottle_lying.
5. **Position error:** successes are at 0 and 2 cm, none at 1 and 3 cm, but with
   5 or fewer successes this is noise, not an effect.
6. **Floor contact:** 3 of 95 attempted `top_down` episodes touched the floor
   (frame z 0.012 m), 0 for `yaw_aligned`.

What each needs on the real robot: all scripted rows need the arm mount x/y, the
gripper 0-100 to angle calibration and a pad friction check; `yaw_aligned` also
needs the long-axis direction of the item from the detector (a rotated box or a
mask), which the current JSON message does not carry. Biggest sim-to-real risk:
rigid objects with friction 0.3-1.2 and jaw hulls larger than the real jaw.
For R5-R7 the useful lead: only lying cylinders and boxes (and probably paper ball
with a real, deformable model) are worth tuning; upright cans and flat wrappers
need a different tool or a different jaw geometry before any policy can score.

## M4: Christopher's planner against ours (grasp_bench v2, SIM ONLY, CLOSED after three runs, all four planner-by-sim combinations done, three follow-ups NOT done)

Result in two sentences: on the same 150 full-size cases and on 150 small boxes, Christopher's mask planner and our oracle-yaw
`yaw_aligned` score the same within the intervals (full-size 54 and 60 of 150 first try at 5 mm per frame; small 75 and 76), because
for anything wider than 38 mm his planner falls back to the short side of the minimum rectangle, which is also what the oracle does. The
big finding is about the sims, not the planners: in our sim small boxes are lost as jaw friction goes up (112 of 150 at 0.2-0.4, 110, 82 and 43 at 0.55, 0.85 and 1.2),
in his sim his mixed small shapes are held at 139 of 150 with friction drawn from 0.55-1.2, and I do not know why yet.

* **Run 3 (Dec 25): item closed with what exists, no new simulation.** Under the three-run rule of the queue, M4 is ticked with the following NOT done, and nothing below was run or measured:
  (1) the one-at-a-time ablation in our sim of the high-friction small-box failures (jaw hulls against his pad boxes, 0.4 N m gripper limit, his 30 mm / 0.5 s success rule), so the cause of the gap between the sims at friction 0.85 and 1.2 (82 and 43 of 150 against his 139) is still UNKNOWN;
  (2) his other shapes (clipped, bottle proxy, taper, L, crumpled) in our sim, so whether his silhouette search helps is untested outside his own sim, where it was worth at most 3 of 150;
  (3) full-size litter in his sim. Consequence: the planner comparison (no clear difference at any friction, in either sim) stands, but the sim-versus-sim disagreement is unexplained and should not be used to tune either sim. These three can be reopened as a new item if Bryan wants them.

* **Run 2 (Dec 25): the fourth combination is done.** All four planner-by-simulator combinations now exist. Result of run 2 in two sentences: in
  HIS simulator, with his own executor, retry rule and his 150 mixed-shape cases at his camera level `offset5`, our oracle-yaw planner, his full planner and his
  planner without the silhouette search all score the same (friction as he drew it: 137, 139 and 136 of 150 first try); the same holds at friction 0.2, 0.3 and 0.4.
  So no planner wins in either simulator; what separates the results is the simulator, not the planner.
* **"Our planner in his sim" means** (`research/m4_his_sim.py --planner ours`): his `run_path`, his `attempt` controller, his retry rule, his mask camera and his
  success rule are unchanged; only `decide()` is replaced. Ours = the mean of the 5 mask centroids (his noise draws) as the point and the ORACLE closing yaw (the object's own
  short axis, `case['yaw']` folded to -90..90 degrees; checked on his first 8 cases: his `short` plan gives the same angle within 1.5 degrees on box, bottle, taper, elbow and clipped, and 5 degrees on the crumple shape) with no shape search and no
  memory (a retry repeats the grasp from a fresh burst). `--planner his_short` = his `fuse` of the plain minimum-rectangle plan (his planner without the silhouette search). Rerunning
  `--planner his` reproduced his earlier rows exactly (139/144, 89/97, 118/125, 137/142).
* **Table, his sim, 150 of his cases (first try / with retries; Wilson 95 percent interval of the first try; SIM ONLY, his success rule: 30 mm rise, both pads, 0.5 s):**

| Friction (jaws and object) | his planner | his, no silhouette search | ours, oracle yaw |
|---|---|---|---|
| as drawn (0.55 / 0.85 / 1.2) | 139 / 144 (0.87-0.96) | 136 / 143 (0.85-0.94) | 137 / 138 (0.86-0.95) |
| 0.4 | 137 / 142 (0.86-0.95) | 135 / 140 (0.84-0.94) | 132 / 137 (0.82-0.92) |
| 0.3 | 118 / 125 (0.71-0.84) | 117 / 123 (0.71-0.84) | 116 / 123 (0.70-0.83) |
| 0.2 | 89 / 97 (0.51-0.67) | 90 / 102 (0.52-0.67) | 87 / 95 (0.50-0.66) |

  Every interval overlaps: no clear difference. At the drawn friction, per kind first try of 25 (his / no search / ours): box 25/25/25, bottle 25/25/24, clipped 23/23/21,
  taper 22/22/24, crumple 23/23/21, elbow 21/18/22. Paired against his planner at the drawn friction, ours wins 4 cases and loses 6. The silhouette search is worth at most 3 cases
  of 150 here (elbow 21 against 18 is the only hint, n = 25). His shapes are mostly wider than they are long in one direction, so the short axis already gives the closing axis; the
  `clipped` shape fails 15 of 25 at friction 0.3 for all three planners, which points at the sim or the shape, not the planner. First-attempt failure reasons (his / no search / ours):
  lost_hold 5 / 8 / 6, one_pad 2 / 3 / 2, ik_rejected 3 / 2 / 3, workspace 1 / 1 / 2. Reproduce: `bash research/m4_his_sim_sweep.sh`, then `python3 -m grasp_bench.m4_table research/results`.
* **What this says about the sims.** The same planners that agree in each sim disagree across sims in one place: small boxes at friction above 0.55 (his sim 137-139 of 150, ours 82 and 43 at
  0.85 and 1.2). The full table is above; the cause is still not known. Not done: the one-at-a-time ablation (follow-up 2).
* **Still not done:** (2) the ablation of the high-friction small-box failures in our sim (jaw hulls to his pad boxes, 0.4 N m gripper limit, his success rule); (3) his own shapes in our sim; (4) full-size
  litter in his sim. The item stays unchecked; `research/notes/2026-12-25-m4-planner-comparison.md` has the plan.
* **What "his planner in our sim" means.** His code (`research/christopher_port/`, `planner.py` and `runtime.py` from his branch, unchanged
  except that `MaskSession` was removed) gets a 256 x 256 binary mask on a 1 mm grid drawn from the TRUE footprint, shifted by the position estimate; the mask window is
  centred on the estimate (his fixed window starts at x 0.107 m, our zone starts nearer). `decide()` returns the point, closing axis and width. Our motion then runs
  (`grasp_bench/christopher.py`, `Scripted` with a forced closing axis and target): the same tuned `yaw_aligned` approach, close and lift, and the same retry rule as M3
  (up to 3 attempts, object must be on the floor, in the zone, not tipped). His retry memory is kept (`diverse()` after an attempt that closed on nothing, stop after one that
  did not close fully). Both planners see the same 5 detections per case (the mean for ours; the newest mask at the mean for his, which is what his `fuse` computes).
  It is NOT his controller: his controller drives a table level with the arm base.
* **Cases.** Full-size: the M3 150 reachable (7 objects). Small: 150 new reachable cases (seeds 4000 upward, `research/cases/small_150_reachable.json`): a rigid box 18-30 mm wide, 32-44 long,
  18-30 high (his `world.library` sizes), 5-32 g, jaw-object friction 0.55 / 0.85 / 1.2; position, yaw, floor friction, servo lag and torque as in every v2 episode. These are his plain "box"
  kind only. The upright can is in the full set and nobody grasps it (no pinch window).
* **Table** (first try / with retries of 150, 5 mm per frame unless stated; "no clear difference" = Wilson intervals overlap, which they do in every row):

| Set | Setting | ours, oracle yaw | his planner |
|---|---|---|---|
| full | 0 mm | 65 / 68 | 56 / 57 |
| full | 5 mm per trial | 60 / 64 | 53 / 54 |
| full | 5 mm per frame | 60 / 63 | 54 / 56 |
| full | 5 mm per frame, open 56 (his 0.9 rad) | 39 / 44 | 34 / 34 |
| full | friction 0.2 / 0.3 / 0.4 (open 100) | 5 / 19 / 29 | 6 / 9 / 20 |
| small | 0 mm | 77 / 80 | 80 / 83 |
| small | 5 mm per trial | 79 / 85 | 74 / 86 |
| small | 5 mm per frame | 76 / 79 | 75 / 77 |
| small | 5 mm per frame, open 56 | 73 / 78 | 76 / 82 |
| small | friction 0.2 / 0.3 / 0.4 (open 100) | 112 / 113 / 111 | 114 / 118 / 112 |
| small | friction 0.55 / 0.85 / 1.2 | 110 / 82 / 43 | 108 / 89 / 45 |

  The tuned `open` of `yaw_aligned` is already 100, so the "open 100" rows equal the plain ones except for the friction.
  By object, full set, 5 mm per frame (first try of 21 or 22): can_lying 13 and 13, bottle_lying 16 and 16, paper_cup 15 and 14, paper_ball 14 and 9, can_crushed 2 and 2, can_upright 0 and 0,
  flat_wrapper 0 and 0 (ours, his). All records pass `grasp_log` (`export check`).
* **Jaw widths** (pinch windows, our jaw hulls, fingertip 30 mm up; `research/notes/2026-12-25-m4-planner-comparison.md`): the upright can (66 mm) and the flat wrapper have no window at any opening; the paper cup
  needs the full opening (46-68 mm); the paper ball fits at 56 or more; lying can, bottle and crushed can fit at every opening; boxes 18 mm high have none at this fingertip height. His planner only
  proposes finger contacts 12-38 mm wide, so every full-size item uses its fall-back.
* **His planner in his sim**, level `offset5`: 139 / 144 as he reported (first try / with retries of 150), and at jaw and object friction 0.4: 137 / 142, 0.3: 118 / 125, 0.2: 89 / 97. In his sim friction below 0.4 costs
  a lot; above, nothing. In ours, small boxes lose from 0.55 up and full-size litter gains.
* **Outside his window.** His runtime accepts targets x 0.14-0.33 m, |y| <= 0.095 m (arm frame) only. 48 of our 150 full-size and 61 of the 150 small cases are inside; I ignored the limit. First-try successes inside / outside: full, ours 26 of 48 and 34 of 102,
  his 24 / 30; small, ours 34 of 61 / 42 of 89, his 34 / 41.
* **What each needs on the real robot:** a segmentation mask or a fitted rotated box with the long axis (the detector gives a plain box), the 0-100 to jaw angle mapping, a jaw width measurement, the arm mount position. Biggest sim-to-real risk: the
  rigid, perfectly segmented mask.
* **Not done / caveats:** "ours in his sim"; explaining the high-friction small-box failures; his other shapes (clipped, bottle proxy, taper, L, crumpled) in our sim; full-size litter in his sim; one set of cases each, no tuning for either planner; his planner never ran on a real or noisy segmentation.

## M6: shelf height tolerance (simplified frame, kinematic, SIM ONLY, run 1 of 3, NOT finished)

Code `research/shelf_tolerance/` (README there), data `research/results/shelf_tolerance_v1_*.csv`. Christopher's study code is not in the repo, so the
frame is boxes from `docs/ROBOT_GEOMETRY.md` and STATE.md ("simplified frame"). 25 floor points per setting, 9 shelf heights, no dynamics, so these are
route counts, not held counts. Nothing here is measured.

* **Headline: the bag mouth cannot be reached with the numbers we have.** With the arm base 0.267 m ahead of `base_link` and robot.yaml's pan limit of
  +-110 degrees, the arm cannot point at anything behind x = 0.198 m (at y 0.19) to 0.231 m (at y 0.10) (`envelope` output). A 420 mm bin centred on `base_link` has its front rail at
  x = 0.21, so layout A found **0 release poses at every shelf height and every rail height** (0 IK solutions, not a collision effect). So I could not reproduce Christopher's
  129 of 180; his CAD must put the bag mouth somewhere the arm reaches, or the pan range is larger on the real arm. This is a question for Bryan, not a result about the shelf.
* **Height reach above the shelf** (`shelf_tolerance_v1_envelope.csv`, pan 0, tested up to 0.25 m above the shelf top): at radius 0.20 m the gripper frame reaches 0.15 m above the shelf at pitch 30-60 and 0.20 m only at
  pitch 30; at 0.10 m radius it reaches no higher than the shelf top at pitch 90 (the one exception, 0.25 m at pitch 0 with the arm straight up, is not a usable release). So a release over a rim
  more than about 0.15 m above the shelf needs a radius of 0.20 m or more, which together with the pan limit leaves only the front corners of a bin.
* **Pickup and lift only (the part that does not depend on the bin)**, layout A, routes that pass stages 1 and 2 out of 25 (identical for all three rail heights):
  180-190 mm 18, 195 and 200.5 mm 20, 205 mm 18, 210 / 215 / 225 mm 16. Pickup failures are 5 of 25 up to 200.5 mm, 7 at 205 and 9 from 210 mm, mostly no IK for floor points
  (the farthest column of the zone and the sides); one of them at 190-205 mm is the arm touching the shelf. The loss at 190 mm and below is the lifted arm touching its own shelf (2 points). No best parking distance
  is given: no route reaches the bag in layout A, so it would be meaningless. Coarse: 25 points, one seed, so differences of one or two points are noise.
* **Layouts C and D (front rail at x 0.35 and 0.40) are ILLUSTRATIVE and inconsistent**: the bin then stands in the pick zone (0.35-0.56 m), so most pickups fail by collision with the bin
  (`pickup` 16-25 of 25). D with rail top 0.22-0.25 m gives 7-9 of 25 complete routes, but those numbers describe an invented layout; do not read a tolerance from them. In that layout a rail top 20 and 50 mm above the shelf top
  gave routes and 100 mm did not.
* **Not done (continue from here):** (1) get the real bin position, rail height and hoop from Bryan or the CAD and rerun the sweep for that one layout; (2) per-part contact map for the lift and travel failures
  (only the parts named in the CSV `contacts` column so far); (3) payload as the real can instead of a sphere; (4) the dynamic hold at each shelf height (M7). Finding on the side: `ik.solve` seeds the pan guess
  with the wrong sign (the model's +pan turns toward -y); floor grasps still converge (checked at 12 points), so no v2 row changes.

### M6 run 2 of 3 (Dec 26): where the bag mouth has to be (SIM ONLY, simplified frame, kinematic, NOT finished)

Code `research/shelf_tolerance/reach_map.py`, data `research/results/shelf_tolerance_v2_reach.csv` (+ `_summary.csv`), reproduce with
`PYTHONPATH=research:src/trash_vision python3 -m shelf_tolerance.reach_map --out research/results/shelf_tolerance_v2_reach.csv` (about 9 minutes). It needs no bin position:
the bin is parked out of the way, only shelf and camera mast can be hit, and the arm holds the 0.06 m payload sphere. For each shelf height and each release height (payload centre above the floor) it
tests a grid of x 0.00-0.52 (step 0.04) by |y| <= 0.24 (step 0.04), 182 points, and counts points that have a collision-free release pose within the robot.yaml joint limits (pan +-110 degrees).
A real rail, hoop or bin wall can only remove points, so these counts are upper bounds. One seed, deterministic, no dynamics: free means "arm can be there", not "item stays held".

Free points of 182 (release height = rim top + 0.04 m, so 0.26 m means a rim at 0.22 m):

| Shelf (mm) | 0.26 m | 0.30 m | 0.35 m | 0.40 m |
|---|---|---|---|---|
| 180 | 59 | 9 | 5 | 4 |
| 190 | 67 | 15 | 5 | 4 |
| 200.5 | 71 | 29 | 5 | 3 |
| 210 | 75 | 51 | 5 | 3 |
| 225 | 77 | 62 | 9 | 5 |

* **The shelf matters through the rim height above the shelf top, not the shelf height alone.** At a release height of 0.30 m the free area grows from 9 points at 180 mm to 29 at 200.5 and 62 at 225 mm;
  at 0.26 m it moves only from 59 to 77. A lower shelf loses reach for a fixed rim, which fits Christopher's drop from 129 routes at 200.5 mm to 0 at 175.5 mm. It does NOT explain his 108 at 225.5 mm
  (here more shelf height gives more free points), so the loss at 225.5 mm in his study must come from something this model leaves out (the hoop, the bin walls, the pickup side). This is a hint, not a reproduction.
* **A rim at 0.445 m (a 420 mm cube standing on its clearance) is out of reach at every shelf height**: at release height 0.40 m and above only 3-5 points are free, all at x >= 0.40-0.44 and |y| <= 0.04-0.08
  (the arm straight ahead at full stretch), with no point over a bin whose mouth lies behind x 0.40.
* **Where the free points are:** at release height 0.30 m and a 200.5 mm shelf they lie at x 0.36-0.52 and |y| <= 0.16, so the bag mouth has to be in front of the arm base's own x (0.267), roughly 0.10 m or more beyond it,
  and its rim has to be low (about 0.22-0.26 m above the floor, 0.02-0.06 m above the shelf top). At 0.26 m the free area starts at x 0.24 and covers the full |y| <= 0.24.
* The `best_rail_x_m` column of the summary is NOT usable: the free area runs to the edge of the grid (x 0.52), so the best rail position always lands at the grid limit. Extend the grid before reading a parking or bin position from it.
* Still not done (continue from here, run 3): (1) the real bin position, rail height and hoop from Bryan or Christopher's CAD, then rerun `shelf_tolerance.run` for that layout for the tolerance in mm, failing step and parking distance; (2) extend the grid
  past x 0.52 and add the real rail; (3) per-part contact map; (4) real can as payload; (5) dynamic hold (M7). If run 3 still has no layout, tick M6 with this reach map and the layout-A finding as the result.

### M6 run 3 of 3 (Dec 26): grid extended, item closed with what exists (SIM ONLY, simplified frame, kinematic)

No real bin position, rail height or hoop is on any branch (checked `dev`, `research`, `christopher/geometry-grasping`, `christopher/pi-perception`, `docs/ROBOT_GEOMETRY.md`),
so the shelf tolerance in mm, the failing-step table and a parking distance CANNOT be given. This run extended the run-2 grid in x to 0.80 m for release heights 0.26 and 0.30 m
(0.35 and 0.40 m stay at x <= 0.52; their free points all lie at x 0.40-0.52 and are few, so they stay grid-limited). Reproduce:
`PYTHONPATH=research:src/trash_vision python3 -m shelf_tolerance.reach_map --xmin 0.56 --xmax 0.80 --zs 0.26 0.30 --merge research/results/shelf_tolerance_v2_reach.csv --out research/results/shelf_tolerance_v3_reach_ext.csv`
(about 3 minutes; data and `_summary.csv` next to it). The free area now ends inside the grid at x 0.72, so `best_rail_x_m` is usable for these two heights.

Reachable share of a 420 mm bin mouth (90 grid points) with the front rail at the best x, 0.58 m (the rail x with the most free points, candidates 0.20-0.60 m):

| Shelf (mm) | rim 0.22 m (release 0.26 m) | rim 0.26 m (release 0.30 m) |
|---|---|---|
| 180 | 51 of 90 | 12 of 90 |
| 190 | 54 | 18 |
| 200.5 | 56 | 34 |
| 210 | 60 | 48 |
| 225 | 60 | 53 |

* **Rim 0.26 m is where the shelf height matters:** the reachable share of the mouth goes from 12 of 90 at 180 mm to 34 at 200.5 and 53 at 225 mm. At rim 0.22 m the shelf matters little (51 to 60). Free area at 0.30 m ends at x 0.72 and |y| <= 0.08 (180 mm) to 0.24 (225 mm).
* **Same direction as Christopher's drop at low shelves** (0 of 180 at 175.5 mm); NOT the same at 225.5 mm (his 108 vs more free area here), so something he models and this does not (hoop, bin walls, pickup side) removes routes there. Not a reproduction.
* **Caveat:** a bin whose mouth spans x about 0.16 to 0.58 stands in the 0.35-0.56 m pick zone (the layout-C/D inconsistency from run 1). The numbers say how far the arm can reach for a given rim, not where the bag is. A real rail, hoop or wall only removes points, so all counts are upper bounds. One deterministic grid, no dynamics.
* **Not done, and why:** tolerance in mm per step, contact map, parking distance (all need the real layout: Bryan's tape measurement of bin position, rail height and hoop, or Christopher's CAD); real can as payload; dynamic hold (that is M7). The run-1 note on `ik.solve` pan seeding still stands.
* **Proposal for Bryan (not for dev):** measure bin mouth centre x, rail top height above the floor and hoop position; with those, `shelf_tolerance.run` gives the tolerance in one rerun.

## M7: drop into the bag (grasp_bench v2 + `drop.py`, SIM ONLY, CLOSED after three runs, parts NOT done: see run 3)

Code `research/grasp_bench/drop.py`, `drop_run.py`, `drop_table.py` (README of `grasp_bench`, section "Drop into the bag"); data
`research/results/grasp_bench_v2_m7_{tune_*,test_*}.csv`; reproduce with `bash research/m7_sweep.sh tune` and `bash research/m7_sweep.sh test`
(about 10 minutes each on 2 cores). The grasp is `scripted_yaw_aligned` (oracle yaw, unchanged); then carry, release over the mouth, 2 s settle.
**The bag position, rim height and hoop are NOT in the CAD notes on any branch, so the layout is illustrative** (mouth centre x 0.55 m, 0.30 m wide, rim 0.22 m,
0.18 m deep; chosen so the reach map of M6 says the arm can be there and the rear wall stays clear of the shelf). It lies in the pick zone, so the bag is parked
until the carry ends (arm contacts with the bag while carrying are NOT seen). Every number is SIM ONLY, rigid litter, nothing measured.

Stages are cumulative and out of ALL 1680 requests of a row (a request that never reaches the bag counts as a failure at the stage where it stopped):

| Bag | route found | held after lift | held at release | in the bag | in bag, no hard contact |
|---|---|---|---|---|---|
| `hard` | 1512 = 0.900 (0.885-0.913) | 400 = 0.238 (0.218-0.259) | 323 = 0.192 (0.174-0.212) | 323 = 0.192 (0.174-0.212) | 306 = 0.182 (0.164-0.201) |
| `soft` liner | same | same | 323 | 323 = 0.192 | 306 = 0.182 |
| `none` (floor) | same | same | 323 | 319 = 0.190 (0.172-0.209) | 302 = 0.180 (0.162-0.199) |

* **The bag does not decide the outcome here.** With the release point at the mouth centre, every item that is still held at the release pose lands inside the mouth in
  `hard` and `soft` (0 misses), and in `none` only 4 of 323 roll off the footprint. Hard against soft against none: overlapping intervals, NO CLEAR DIFFERENCE in success.
  (The `hard` row also has 3 unstable simulations, MuJoCo reset after a NaN, counted as failures; `soft` and `none` have none.)
* **The loss is on the way, not in the bag.** Of 400 items held after the lift, 77 (19 percent) were no longer held at the release pose: `can_crushed` 29 of 81, `paper_ball` 15 of 56,
  `bottle_lying` 15 of 106, `can_lying` 14 of 90, `paper_cup` 4 of 67; by jaw friction 15 of 47 (0.3), 26 of 166 (0.6), 36 of 187 (1.0). I have not looked at why. "Held after lift" is
  judged 0.5 s after the lift, so it is higher than the 361 of 1680 of R4, which holds the last command for 2 s.
  `can_upright` and `flat_wrapper` are never held (as in R4), so they stop at stage 2.
* **Contact by pair** (items held at release, `hard`; peak force and deepest penetration over the carry and the drop, solver values for a rigid, position-controlled arm, not loads on real parts):
  bag-item 111 N / 5.2 mm (`none`: floor-item 113 N / 6.6 mm); `soft` bag-item 23 N / 16 mm, so the liner cuts the peak force by about five times and lets the item sink 11 mm further; arm-item 34 N (the grip);
  **arm-arm 17 of 323 requests, peak 38 N, 0.1 mm** (two arm links touching at the release pose; that is the whole difference between stage 4 and stage 5, and I did not identify the link pair); arm-shelf and arm-mast none;
  item-shelf 4 requests, 16 N. Touching the bag is not counted as a crash.
* **Sweeps on the TUNE seeds** (560 requests each, jaw friction 1.0, `hard`, one factor at a time; stages in the bag out of 560, base 150): release height above the rim 0.04 / 0.08 / 0.12 m: 150 / 153 / 158 (overlapping,
  no clear difference); gripper opening speed 25 / 100 / 400 units per second: 150 / 150 / 150 (no effect); opening to 50 instead of 100: 130 (20 `bounced_out`, so open fully); release point shifted toward the far wall by 0.08 / 0.12 / 0.16 m: 129 / 18 / 0
  (0.12 m: 71 bounced out, 64 released outside the mouth; 0.16 m: all 149 released outside the footprint). The mouth half-width is 0.15 m, yet a release 0.08 m off centre already loses 21 items over the wall, so the usable part of the mouth is much smaller than its width (item length and the roll after the fall were not examined separately). No setting beat the default, so the TEST rows use the default; nothing was tuned on TEST.
* **Not done (continue from here, run 2):** (1) the real bag layout from Bryan (mouth centre, rim height, hoop) or Christopher's CAD; until then these numbers describe an invented bag; (2) the frame, rail and hoop as obstacles during the carry, and the bag present during the carry; (3) why 19 percent of held items are lost between the lift and the release pose (a slower carry, wrist roll kept, a path with a lift first) and which two arm links touch; (4) jaw friction 0.2 and 0.8 (only 0.3, 0.6, 1.0 were run); (5) `docs/HARDWARE_TESTS.md` on dev has no drop-test counts (checked Dec 26), so no comparison with the real robot; (6) deformable bag, bounce (the v2 contacts are critically damped, so bouncing out is probably understated), non-rigid litter.
* **Needs on the real robot:** the bag mouth position and rim height measured; a gripper calibration that matches the 0-100 mapping; a yaw estimate for the grasp. Pi 5 compute: none (fixed waypoints). Biggest sim-to-real risk: rigid litter and critically damped contacts, which make a drop into a wide mouth look easier than a floppy bag with a swinging liner.

### M7 run 2 (Dec 26): why held items are lost on the way, and jaw friction 0.2 and 0.8 (SIM ONLY)

Code: `drop.carry_move`, `--carry-speed` and `--via-up` in `drop_run`, `research/m7_run2_sweep.sh tune|test` (about 10 and 9 minutes on 2 cores); data
`research/results/grasp_bench_v2_m7r2_*.csv`. Same illustrative bag as run 1 (the real layout is still on no branch; dev's `ROBOT_GEOMETRY.md` and `HARDWARE_TESTS.md` hold
no bag position or drop counts, checked Dec 26). The default settings reproduce run 1 on the TUNE seeds (150 of 560 held at release at friction 1.0), so no row of run 1 changes.

* **Carry speed decides the loss, and slower is worse.** TUNE seeds, friction 1.0, `hard` bag, stages out of 560 (185 held after the lift in every row), held at release (Wilson 95 percent):
  10 deg/s 84 (0.123-0.182), 15 deg/s 112 (0.169-0.235), 30 deg/s (default) 150, 60 deg/s 166 (0.260-0.336). 10 against 60 do not overlap; 30 against 60 overlap, so faster than the default is
  not shown to help. The loss grows with the time the item hangs in the jaws, which looks like slow slip under gravity, not a jolt from the motion. At 10 deg/s the 101 lost items are spread over the
  whole path (`lost_at` column, progress 0-1 of the carry move). I did not vary the grip force, so "slip" is the reading that fits, not a proven cause.
* **Lifting higher first does not help:** via point 0.10 m / 0.20 m above the release point gave 141 / 134 held at release (against 150), no clear difference, and it adds time.
* **Which items:** at 10 deg/s the lost items are `paper_ball` 30, `can_lying` 23, `can_crushed` 23, `bottle_lying` 16, `paper_cup` 9 (same order of kinds as run 1).
* **The arm-arm contact of run 1 is the gripper link against the shoulder link** (`gripper|shoulder`, above 5 N in 19 of the 560 base requests; `lower_arm|shoulder` in 1). So the release pose folds the wrist back against the shoulder. A different release pitch or a higher release point would avoid it; not tried. It does not change whether the item reaches the bag.
* **Jaw friction 0.2 and 0.8, TEST seeds, run once, 1120 requests per bag variant (560 per friction), held at release = in the bag, all stages out of ALL requests:**

| Bag | friction 0.2 held after lift / in bag / no hard contact | friction 0.8 held after lift / in bag / no hard contact | both |
|---|---|---|---|
| `hard` | 31 / 26 (0.032-0.067) / 24 | 171 / 143 (0.221-0.293) / 135 | 169 of 1120 in the bag (0.131-0.173), 159 with no hard contact |
| `soft` | 31 / 26 / 24 | 171 / 143 / 135 | 169 (0.131-0.173), 159 |
| `none` | 31 / 25 / 23 | 171 / 143 / 135 | 168 (0.130-0.172), 158 |

  Together with run 1 (0.3, 0.6, 1.0) the success rises steeply with friction up to about 0.6 and the bag variants never differ: hard, soft and none have overlapping intervals at every friction, so NO CLEAR
  DIFFERENCE between them. At friction 0.2 almost nothing is lifted (31 of 560), so a smooth jaw pad is the first thing to fix, not the bag. `hard` had 3 unstable simulations at friction 0.8 (counted as failures).
  Of 202 items held after the lift, 33 (16 percent) were not held at the release pose, against 19 percent in run 1.
* **Not done (run 3 closes M7 with what exists):** the real bag layout; frame, rail and hoop as obstacles during the carry and the bag present during the carry; grip force or a squeeze-hold during the carry
  as the way to stop the slip (not varied); a release pitch that avoids the gripper-shoulder contact; deformable bag, bounce, non-rigid litter. Every number above is SIM ONLY and nothing was measured.

### M7 run 3 (Dec 26): release pitch and the bag present during the carry; item closed (SIM ONLY)

Code: `DropParams.pitch` and `.bag_early`, `--pitch` and `--bag-early` in `drop_run`, `research/m7_run3_sweep.sh pitch|early`; data
`research/results/grasp_bench_v2_m7r3_tune_{pitch,early}.csv`. Same illustrative bag as runs 1-2. TUNE seeds only, jaw friction 1.0, `hard` bag, 560 requests per row;
no TEST row was run because nothing beat the default (research rule 3), so **no row of runs 1-2 changes**. Checked on dev (Dec 26): `docs/ROBOT_GEOMETRY.md` has no bag position, rim or hoop,
and the Dec 24 "Bag drop test" row of `docs/HARDWARE_TESTS.md` has an empty Result, so there is still nothing real to compare with.

| Setting (TUNE, friction 1.0, out of 560) | held after lift | held at release | in the bag (Wilson 95%) | no hard contact | gripper-shoulder contact above 5 N |
|---|---|---|---|---|---|
| default, release pitch 90 | 185 | 150 | 167 (0.262-0.337) | 137 | 19 |
| release pitch 75 | 185 | 160 | 175 (0.275-0.352) | 146 | 19 |
| release pitch 60 | 185 | 166 | 179 (0.282-0.359) | 149 | 19 |
| release pitch 45 | 185 | 167 | 180 (0.284-0.361) | 148 | 19 |
| bag in place during the carry (pitch 90) | 185 | 46 | 129 (0.197-0.267) | 46 | 30 |

* **Release pitch: no clear difference.** 45, 60 and 75 degrees give 175-180 in the bag against 167, all intervals overlap. The pitch is not what makes the gripper touch the shoulder link: the count stays 19 at every pitch (and 2 at 75 degrees were unstable simulations, counted as failures), so the cause of run 2's reading is not the release pitch; that contact is probably earlier on the path (not examined). Nothing is proposed.
* **Bag present during the carry: worse.** With the bag walls in place, `arm-bag` contact above 5 N occurs in 125 of the 185 lifted requests, 8 requests were unstable, and held at release falls from 150 to 46. So the straight joint-space carry from the lift pose to the release pose runs through the illustrative bag, which stands in the pick zone. This says the invented bag position conflicts with this path, not that a real bag would; peak forces in that row (up to 100 kN) are solver spikes, not loads. A path that goes around or over the bag (R8, RRT-Connect) is the fix to test once a real layout exists.
* **Not done, and not doable from here:** frame, front rail and hoop as obstacles (no real positions on any branch); deformable bag, bounce, non-rigid litter; grip force during the carry (the gripper command is already 0, the minimum, so the squeeze cannot be raised by the command; only the torque limit sets it); the real-robot comparison. 
* **Closed under the three-run rule.** What the item gives Bryan: bag hard, soft or none make no clear difference (runs 1-2); success rises steeply with jaw friction (0.2: almost nothing is lifted); 19 percent of held items are lost on the way and slower carries lose more; the release height, opening speed and release pitch do not matter, an off-centre release by 0.08 m or more does. Everything is SIM ONLY with an invented bag; the one real test that would confirm it is the Dec 24 bag drop test, which has no Result yet.


## R23: which design parameters matter (nav_bench v2 + dev behavior, SIM ONLY, TUNE seed, one run)

Command: `research/r23_sweep.sh` (code in `research/sensitivity/`, data and tables in `research/results/r23/`, tests in `research/tests/test_sensitivity.py`).
**Every number is SIM ONLY. Nothing was measured on the robot, all ranges are design questions, not measurements.**

* **Method.** The behavior is the real `dev` code (`DevBaseline`, snapshot in `research/dev_snapshot`). A design point sets 13 factors (table below) and is scored as the mean over six fixed
  (layout, litter) conditions, one seed each (TUNE seed 1000, the same worlds at every point, so points differ only by the factors; sensitivity analysis is exploration, not a reported method row, so TEST seeds were
  not used). Stage 1: Morris screening, 10 trajectories x 13 factors = 140 points. Stage 2: Sobol indices (Saltelli sampling, Jansen total order, own numpy code checked on the Ishigami function in the tests)
  for the 7 factors with the largest Morris mu* (rule: sum over both outputs of mu* / max mu*), N=32, 288 points, the other 6 at nominal. Bootstrap 95 percent intervals, 500 resamples. The nominal design reproduces the
  dev baseline exactly on those six conditions (0.62 items per minute, 0.54 collected, 20 collisions, checked against `nav_bench.run`).
* **What one number means.** Morris mu* is the typical change of the output when that factor alone moves across its WHOLE range (units: items per minute or fraction). Ranges are wide on purpose, so mu* ranks factors,
  it does not say that the robot will ever vary that much. Over the Morris design the output ranges from 0 to 0.75 items per minute (mean 0.13, the nominal design is 0.62): many corners of the space are poor.

| Factor | Range (nominal) | mu* items/min | mu* collected | mu* collisions | Plain-language reading |
|---|---|---|---|---|---|
| `sonars` (fitted, rear and sides dropped first, software configured for the number fitted) | 2 to 8 (8) | 0.30 | 0.23 | 36.7 | FEWER sonars gave MORE items and far MORE collisions. The metric does not punish collisions, so read this as "dev's sonar stop rules cost time", not "fewer sonars are better" |
| `sonar_gap` (delay between pings) | 0.03 to 0.30 s (0.06) | 0.28 | 0.24 | 15.9 | Slower sonar cycles cost items and collisions. Largest single effect on the fraction collected |
| `cam_height` | 0.40 to 0.90 m (0.627) | 0.19 | 0.13 | 8.3 | Camera geometry together (height, vfov, pitch) is the second block, each worth about half the sonar effect |
| `slip` (skid steer) | 0 to 1 (0.5) | 0.16 | 0.11 | 10.9 | More slip: fewer items, clear and one-directional (mu = -0.15). Gyro fusion from R20 attacks this |
| `cam_vfov` | 30 to 60 deg (41) | 0.15 | 0.12 | 7.0 | Wider is better on average (mu +0.07) but depends on the other camera values (sigma 0.22) |
| `cam_pitch` | 25 to 60 deg (35) | 0.14 | 0.12 | 5.3 | Same: matters through interaction with height and field of view, not alone (Sobol S1 about 0) |
| `zone_scale` (arm pick zone) | 0.4 to 1.6 x (1) | 0.12 | 0.12 | 1.3 | Bigger zone, more items; clear and one-directional. The easiest one to buy with arm design |
| `speed` | 0.5 to 1.5 x (1) | 0.11 | 0.08 | 6.2 | Faster approach gives more collisions and slightly fewer items |
| `detect_hz` | 1 to 15 Hz (5) | 0.07 | 0.04 | 5.9 | Small above about 5 Hz |
| `odom_err` | 0 to 3 x (1) | 0.04 | 0.04 | 11.9 | Little effect on items, notable effect on collisions |
| `detect_p` (detector hit rate) | 0.60 to 0.99 (0.90) | 0.03 | 0.02 | 2.1 | Almost no effect in this range: false negatives only delay a pick |
| `pick_time` | 4 to 16 s (8) | 0.03 | 0.02 | 4.1 | Almost no effect: the arm is busy a small part of the time |
| `grasp_p` (STAND-IN for grasp position error and gripper torque) | 0.40 to 1.00 (1.0) | 0.02 | 0.02 | 1.2 | Almost no effect on search, because a failed grasp just retries |

* **Sobol, items per minute (ST = total effect, with interactions; bootstrap 95 percent).** `sonars` 0.63 (0.32-1.27), `sonar_gap` 0.49 (0.21-0.87), `cam_pitch` 0.16 (0.03-0.39), `cam_height` 0.16 (0.04-0.41),
  `cam_vfov` 0.10 (0.03-0.21), `slip` 0.06 (0.02-0.15), `zone_scale` 0.06 (0.01-0.16). Sum of S1 is 0.94 for items per minute and 0.71 for the fraction collected, so the fraction collected has more interactions.
  Fraction collected gives the same order (sonars 0.64, sonar_gap 0.53, camera three about 0.1-0.2, zone and slip 0.05-0.06). Read: **the sonar block (count and delay) explains roughly half or more of all
  the variance, the three camera numbers together about 0.4 in summed total effect and almost entirely through interactions (S1 about 0), slip and pick-zone size are small but their effect is direct.** With
  N=32 the intervals for `sonars` and `sonar_gap` overlap, so NO CLEAR DIFFERENCE between them, and the order among the four middle factors is not resolved either (see plots `morris.png`, `sobol.png`).
* **Answer to "which design parameters most affect pickup accuracy and efficiency" (sim only):** (1) how the sonar safety logic is configured, i.e. how fast the sonar cycle is and how much the robot stops for them,
  (2) camera geometry as a set (choose pitch, height and view together, any one alone matters little), (3) skid-steer slip, (4) arm pick-zone size. Detector hit rate, pick time and grasp reliability did not matter
  for the pickup rate in the tested ranges, which is a statement about this bench (where a failed grasp only costs a retry), not about the real arm.
* **Not done / limits.** (a) `grasp_p` stands in for grasp position error and gripper torque: `grasp_bench` was not rerun, so those two are NOT measured here, and the factor's tiny effect says only that retry-on-failure is cheap
  in the nav sim. Their real effect on the pick success itself is in the M-items (shelf and friction tables). (b) Landscape or portrait camera mounting is categorical and was left to R3. (c) The study uses the dev
  behavior with its parameters unchanged except where a factor sets them, so a factor's effect is "what happens if the design changes and the software is not retuned". For example, the camera geometry
  would need `pick_floor_y` and the blind approach re-checked. (d) One seed per condition and N=32: indices carry wide intervals, only the top block is clear. (e) The output does not penalize collisions, which is why fewer sonars
  looks good. A score with a collision cost would change the sign of the sonar-count effect; that was not run. (f) The detector's far-range probability is scaled with `detect_p` (0.35/0.90 of it), an assumption.
* **What it needs on the real robot (rule 9).** Nothing new: this is analysis only. The shortest real tests it points to: time the real sonar cycle (the `sonar_gap` row in `docs/HARDWARE_TESTS.md` item 15 already asks for it) and
  measure real slip (turn ratio) with `calibrate_drive`; the biggest sim-to-real risk is that every range and the six conditions are assumptions.
* **Decisions, agent's:** 13 factors and ranges as in the table; Morris with 4 levels, 10 trajectories, unoptimized; Sobol on the top 7 by the rule above (speed, rank 8, was left out); sonars removed means software configured
  without them (they report "nothing", fresh), the front pair never removed; episodes at the sim's 600 s; TUNE seed because this is not a method row.
