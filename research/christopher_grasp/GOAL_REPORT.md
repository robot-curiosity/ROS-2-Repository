# Curiosity | Can a known coordinate guide a pickup?

[Paired episodes](docs/phase1/episodes.jsonl) and [protocol](docs/phase1/protocol.json)

## Starting evidence and audit

The December 10 feedback screen varied actuator delay, gains, load, mass,
friction and joint starts. The saved summary adds to 100/100 across 20
conditions at (250, 0, 12) mm. Its five starts per condition all used one
location. The 89 original feedback files matched the SHA-256 index in
the uncertainty run. The selected V3.1 BC archive also matched
b63ce06066423e4c92586f012d051e82e3c3eb4024949c3c5a0eaba83cf04591.
These are archive checks. Historical scores below come from saved reports.

* [V1 audit](docs/V1_AUDIT.md) found repeated contact could earn
  more reward than completing pickup. V1 stays paused.
* [V2 results](docs/V2_RESULTS.md) used corrected termination
  with narrow 4 mm XY jitter and privileged observations. Procedural,
  initial imitation and selected SAC each scored 100/100. V1 300k scored
  99/100 and random 0/100. Those final seeds are spent.
* [V3](V3_BC_DIAGNOSIS.md) drifted before closing. [V3.1](V31_RL_COMPARISON_REPORT.md)
  added command memory. Behavioral cloning (learning from demonstrations)
  achieved 3/3 nominal and 2/12 perturbed. After 1,000 soft actor-critic
  updates both counts fell to zero. [Diagnostics](SAC_REGRESSION_DIAGNOSIS.md)
  did not establish a successful repair. Leave those checkpoints frozen.
* [Feedback](FEEDBACK_BASELINE_REPORT.md) already accepts a declared center.
  It tracks commanded positions using joint feedback and a kinematic model.
  The old reset computes the starting arm pose from the configured cube XY.
  Changing those values alone would put the hand above every new cube.

## Controlled experiment

In goals.py the cube starts at a sampled point, and the reset IK adapter always
aims the arm at (250, 0, 100) mm before settling. The normal MuJoCo reset,
settling, joint dynamics and scoring are inherited. The same 24 mm, 25 g,
axis-aligned free cube sits on a horizontal table. No pose edits during pickup.
The coordinate given to the controller is the intended center before settling.
There are no live cube observations. Every comparison uses nominal dynamics.

Draw x uniformly from 140 to 330 mm and y independently from -95 to 95 mm.
The center height is 12 mm. Inverse kinematics (IK) finds joint angles q that
put the pinch point f(q) near each target while pointing the gripper down.
The grasp point is 10 mm above the center. Approach and lift are 70 and
90 mm above it. Accept a proposal if the joint-limited solver reaches the
grasp within 1 mm and 3 degrees, and both transit points within 5 mm and
9 degrees. This tests endpoints, without using pickup outcomes. A feasible
endpoint does not guarantee a clear path. Save all rejections.

The original development screen used 1 mm and 3 degrees everywhere
(seed 231201, 227 rejected, 23/32 pickups, nine one-pad misses). That filter
even rejected the known nominal lift (about 1.86 mm IK error). We broadened
the transit filter before training. Keep the two distributions separate.
On the first four misses, 0.5 mm offsets along -Y, +Y, -Z, +X recovered
1, 2, 2, 1 grasps respectively. These were selected failures, so the probes
only motivated a comparison.

Every 20 ms, move the target memory toward the waypoint by at most 4 mm
per axis. The arm setpoint changes by at most 0.05 rad per joint per tick.
Start descent at 0.5 s, close at 1.8 s, lift at 3.8 s, end by 6 s.
Success requires at least 30 mm lift and continuous force on both pads
without other support for 0.5 s (250 consecutive 2 ms physics samples).
The scoring state never determines the control action.

* Error is the Euclidean length of the XYZ difference between the pinch
  point just before closing and the intended grasp point above the original
  cube center. It measures placement accuracy. Cube drift is the maximum
  horizontal distance from initial XY at control-step endpoints.
* Elapsed time is simulated time until termination. Report mean completion
  time over successes. Timeout reasons distinguish zero, one or two
  simultaneous force-bearing pads at peak contact. A bilateral miss failed
  the full lift-and-hold test. Drops and tracking stops have separate labels.
* Collision counts record physics samples per unexpected contact pair above
  0.000001 N normal force. Exclude cube-table and cube-pad contact. Count
  an episode once if any pair occurs. This covers modeled contacts after reset.

## Goal-conditioned residual experiment

We used a contextual bandit, a one-decision form of reinforcement learning.
For target angle atan2(y,x) below -10 degrees, within ±10 degrees or above
10 degrees, learn separate action scores. Try each of zero, +Y and -Z on
every training position. The signed unit action requests 0.5 mm at most,
changing by at most 0.1 mm per tick. The baseline controls grip. Reward is
one for pickup minus one for any unexpected collision. Q(context, action)
is the sum of rewards divided by the number of trials for that pair.
Choose the largest Q, favoring zero on ties. This small table lets us inspect
every choice. There is no neural network or online adaptation at test time.

| Split | Seed | Rejected | Feedback | Comparison |
|---|---:|---:|---:|---|
| Training | 231202 | 9 | 37/40 | +Y and -Z each 35/40 |
| Validation | 231203 | 7 | 17/20 plus nominal 1/1 | identical |
| Held out | 231204 | 16 | 47/50 | identical |

Zero won in every region. The frozen candidate missed the promotion gate
(strict validation gain, no extra collision episodes, nominal retained).
The held-out comparison is a check of that frozen decision. Both columns
repeat the same actions. No extra independent evidence from counting twice.
There were zero unexpected collision episodes. Test mean error was 0.157 mm
(max 0.229), with 4.455 s mean successful completion. All three timeouts
had one pad at most. Median peak sideways drift was 47.4 mm for failures
and 6.2 mm for successes. Accurate approach alone did not secure the cube.

## Does gripper orientation explain the misses?

At (200, 80) mm the original fixed-roll IK turns the pad normal about
24 degrees away from the cube's X axis. A finger can push a corner sideways.
We changed one term of the IK least-squares problem and froze a new paired
comparison (seed 231205, 15 rejected, 50 new positions).

Minimize ||f(q) - goal||² + 0.08² ||approach(q) - down||² + 0.01² h(q)²
within joint limits. The weights convert direction errors to comparable
position costs. Originally h was wrist roll in radians. Now h is the X
component of the pinch frame's Y axis. Driving it to zero with the gripper
pointing down tends to align the pad faces with the cube. This uses the
known cube orientation. The wrist is free to compensate for shoulder pan.
The coordinate, home, gripper command, tracking guards and timing stay fixed.

| Controller | Pickups | Mean error (mm) | Mean success time (s) | Collision episodes |
|---|---:|---:|---:|---:|
| Original feedback | 46/50 | 0.151 | 4.451 | 0 |
| Face-aligned IK | 50/50 | 0.150 | 4.457 | 0 |

![Paired target map and horizontal cube drift](docs/goal-alignment.png)

All four differences favored alignment. Each baseline miss involved at most
one pad and 40–53 mm of drift. Median peak drift for aligned pickups was
3.38 mm. Only four pairs distinguish the policies. Under equal odds of
either winning each independent discordant pair, all four pointing the
same way has probability 2/16 = 0.125. This is promising evidence for
another experiment. It does not establish a universal improvement.

## Future Raspberry Pi input

Detection is a transport-free Python record. A future calibrated perception
system would project a detected object center to metric camera coordinates
using depth or a known plane. Convert by p_base = R p_camera + t, where R
rotates camera axes into base axes and t locates the camera origin in meters.
Pixels alone are insufficient. Use the same monotonic clock domain for
capture and evaluation, compensating for clock offset upstream.

~~~python
packet = Detection(center_m=(0.20, 0.08, 0.012), frame="arm_base",
                   captured_s=12.00, calibration_id="example")
placement = packet.placement(now=12.03, expected_id="example")
if not reachable(env.ik, placement):
    raise ValueError("No feasible grasp plan")
~~~

Use an independently verified calibration ID in place of the example.
Reject mismatched frames, invalid geometry, nonfinite values, future
timestamps and samples over 100 ms old. Latch a single goal per attempt.
The simulation passes an exact estimate separately from the reset center.
This prototype assumes a stationary cube at known height. It has no
network client, servo interface, camera calibration or real-world safety
validation. Unknown trash needs orientation, size and uncertainty estimates.

## Reproduction and next tests

From experiment with Python 3.12.1, NumPy 2.4.6, SciPy 1.18.0, MuJoCo
3.3.7 and the pinned repository model (original local revision a33cd7c, published as 485e12e). Use fresh
output names. The run folders are local and ignored by Git.

~~~powershell
$env:CUDA_VISIBLE_DEVICES = '-1'
$env:OPENBLAS_NUM_THREADS = '1'
$env:MKL_NUM_THREADS = '1'
$env:OMP_NUM_THREADS = '1'
.venv/Scripts/python.exe goal_bandit.py runs/repeat-bandit
.venv/Scripts/python.exe face_alignment.py runs/repeat-face
.venv/Scripts/python.exe summarize_goals.py runs/repeat-bandit runs/repeat-face
.venv/Scripts/python.exe plot_goals.py runs/repeat-face runs/repeat-face/chart.png
.venv/Scripts/python.exe -m pytest -q
~~~

Original outputs are in runs/goal-bandit-v1 and runs/goal-face-v1 with
protocols, code copies, accepted and rejected targets, and JSONL episodes.
The bandit saves policy.json and decision.json. The earlier strict sampler
is preserved in runs/goals-dev/goals.py (arguments output directory,
231201, 32). Its diagnostic offsets are in runs/goals-probes. Replaying
the same seeds checks reproducibility. New claims require new positions.

Keep learned offsets disabled. Next compare alignment on rotated objects
and noisy coordinates with independent starts, friction and actuator delay.
A learned wrist correction could use measured object yaw and uncertainty.
Slip recovery needs live observations. Varying XY here does not test
arbitrary 3D placement, clutter, different trash shapes or lower surfaces.
