# Method comparison (research branch)

Bryan asked (Dec 22, 2026) to compare every reasonably viable way to grab litter
and to navigate, on this robot's hardware, including reinforcement learning.

This branch is for experiments. It is **never merged into `dev`**. A method that
wins here is proposed in `RESULTS.md`; Bryan decides, and only then does it get
an item in `docs/TODO.md` on `dev`.

## Rules (read every run)

1. One item from `QUEUE.md` per run: branch `agent/<date>-research-<topic>` from
   `research`, PR with base `research`. CI merges it.
2. Same benchmark for every method: `nav_bench` (item R1) or `grasp_bench` (R2).
   Never change a benchmark to help a method. If a benchmark is wrong, fix it,
   bump its version and rerun every row already in the table.
3. Tune on the TUNE seeds only. Report on the held-out TEST seeds, run once.
   Give each method in a family the same tuning budget and write the budget down.
4. Report success with its Wilson 95 percent interval and the number of trials.
   Overlapping intervals mean "no clear difference", not a win.
5. Report failures and negative results. Never report a number that a script in
   this folder did not produce. Each row names the command that reproduces it.
6. Every number here is SIM ONLY. Say so wherever a number appears.
7. Compute: 2 CPU cores, no GPU, about 8 GB RAM. A single command is limited to
   10 minutes, and background work dies with the session. Save checkpoints, use
   both cores, and use at most 40 minutes of training per run. If a method needs
   more, write "not trained enough to judge", with its learning curve, not "worse".
8. Commit code, configs, CSVs (under 1 MB) and small policies (under 2 MB). No
   videos, meshes or datasets. Slow work never runs in CI; tests in
   `research/tests` must take under 2 minutes in total.
9. Every method states what it needs on the real robot: sensors, Pi 5 compute,
   calibration, training data, and the biggest sim-to-real risk.

Setup: `pip install -r research/requirements.txt`, `bash research/fetch_models.sh`
(official SO-101 MuJoCo model, pinned commit).

## Hardware facts the benchmarks must respect

From `docs/STATE.md` on `docs/consolidated-state` (CAD or estimates, not measured):
skid steer, track 0.481 m, wheelbase 0.335 m, plan for 0.40 m/s, about 6.1-6.4 kg;
Camera Module 3 fixed on a mast (x 0.248, y -0.1575, 0.627 m above ground, 35
degrees down, 66 x 41 degree view); arm pick zone 0.35-0.56 m ahead of base_link;
8 HC-SR04 sonars, 2 per side, read one at a time (1 to 1.4 s before a new obstacle
shows, per the review); SO-101 with 6 STS3215 servos that report position and
load, gripper limited to 50 percent torque; IMU and GPS not confirmed; no lidar,
no depth camera, no wrist camera.

Measured on the Pi 5 (Dec 23, one dashboard reading): 257 ms from capture to detection result, 147 ms of it inference,
4 detections per second. Use these in `nav_bench` and in any camera-guided grasp instead of guesses, and also test 8 per
second. The detector gave false hits at 27, 32 and 54 percent on the arm, a circuit board and a cord, so model false
positives near the arm. For all dimensions `docs/ROBOT_GEOMETRY.md` wins over the list above.

**The camera sees the ground from 0.69 m to 2.73 m ahead, so with these numbers an
item inside the pick zone is out of view.** Any method that needs to see the item
while grasping is not usable on the current mounting. Test it only as a
"needs camera change" variant, labelled that way.
