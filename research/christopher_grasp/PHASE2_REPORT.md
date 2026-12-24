# Curiosity Phase 2 • Grasping under uncertainty

**Design target for the first camera tests: 1 mm radial XY error and 5°
yaw error together.** The final cube study achieved 158/160 (98.75%).
The 95% interval was 95.6–99.7%. This is the strongest combined setting
that passed the final confidence rule. The study does not establish a
universal maximum across all positions, error directions or objects.
The short-axis planner achieved 88/100 on the separate varied-object test.

The full archive is retained offline. This branch includes aggregate scores and figures. There were 6,232 scored
requests including 5,976 motion attempts across 648 distinct targets.
Matched policies and conditions reuse targets.

## The question

If vision gives the arm an imperfect coordinate, how often can it still
pick up the object? We measured the complete request including rejected
targets. A second question was whether learning how to aim the wrist
beats a simple rule based on measured object geometry.

[Vision contract](VISION_INTERFACE.md) · [Complete results](docs/phase2/results.csv) ·
[Baseline experiment](GOAL_REPORT.md)

## Method and controls

We froze the previous FaceEnv and FaceIK. Both face_alignment.py and
goals.py matched the files from runs/goal-face-v1 byte for byte. No
checkpoint was loaded for training. The simulated hand starts at the
same home position regardless of each new target. Trials retain the
existing 6 s limit, tracking guards, joint limits, bounded actuator
commands, physical contact model and 20 ms controller period. There
are no attachments or post-reset pose corrections.

Draw X uniformly over 140–330 mm and Y over −95 to +95 mm. Screen the
three waypoints for joint-limited downward reach as in Phase 1. Record
rejected proposals separately before assigning a case. Then draw yaw
uniformly over [0,360) degrees. Use identical cases and perturbation
directions across methods within each split. A noisy estimate that fails
the workspace or IK check counts against success. We never resample it.

The cube experiment levels the settled 24 mm cube at reset with a
quaternion [cos(θ/2),0,0,sin(θ/2)]. The controller receives a single
estimate. The simulator alone owns true pose, contacts and scoring.
For unknown yaw the frozen solver aims the fingers along world X.
For known or estimated yaw, let n = (cos θ, sin θ, 0) point across the
desired grasp and t be the finger tangent. Replace the original wrist
cost 0.01² t_x² with 0.01² (n · t)². A zero dot product means the
directions are perpendicular. Keep position and downward costs unchanged.
Square faces are equivalent every 90 degrees, so choose the target in
[−45,45). The approach is soft-constrained and can miss its desired angle.

### What the measurements mean

* A success requires at least 30 mm lift relative to settled height, both
  pads carrying positive force and no extra support continuously for 0.5 s.
  A timeout records whether zero pads, one pad or two pads without the
  full hold were observed. This is independent of learning reward.
* Mean error is the 3D distance immediately before closing to the nominal
  pinch waypoint above the original XY, measured on trials reaching that
  stage. The pinch height stays 22 mm for all objects. This measures
  targeting, not estimated object height. Drift is the mean of per-attempt
  maximum horizontal movement from nominal XY at control endpoints.
  Time averages successful simulated motions and excludes image age.
* A collision episode has unexpected normal force above 0.000001 N at
  any monitored 2 ms sample. Cube or object contact with either pad or
  the table is expected. Pad/table, palm/object and self contacts count.
  Contacts are logged independently even if a pickup succeeds.
* Let p = successes/n, z = 1.96. The 95% Wilson interval has center
  (p + z²/(2n))/(1 + z²/n) and half-width
  z √(p(1−p)/n + z²/(4n²))/(1 + z²/n). Intervals apply to each
  level separately. They do not certify every intermediate value or
  correct for testing many levels. The same scenes recur within a
  sweep, so adding denominators across conditions would exaggerate evidence.

## A and B • Cubes and perception

| Split | Seed | Reachable scenes | Excluded proposals | Purpose |
|---|---:|---:|---:|---|
| Screen | 232301 | 64 | 32 | All requested error levels and temporal checks |
| Confirmation | 232302 | 96 | 36 | Finer XY and yaw comparison |
| Boundary | 232303 | 128 | 51 | Independent fixed and Gaussian errors |

For an XY error of r millimeters, add r(cos φ,sin φ) with uniform random
direction φ. For angular error a, add +a or −a with equal probability.
The other coordinate is exact unless labeled joint. These are synthetic
sensitivity tests. We have no measured IMX708 error distribution.

| Screen condition | Pickups | 95% interval |
|---|---:|---:|
| Yaw unknown, exact XY | 59/64 | 83.0–96.6% |
| Yaw known, exact XY | 64/64 | 94.3–100% |
| Estimated yaw ±10°, exact XY | 64/64 | 94.3–100% |
| +5 mm X calibration bias | 62/64 | 89.3–99.1% |
| +5 mm Y calibration bias | 61/64 | 87.1–98.4% |
| 80 ms old | 64/64 | 94.3–100% |
| 150 ms old | 0/64 | 0–5.7% |
| 50% independent frame loss | 51/64 | 68.3–87.7% |

With exact yaw, mean peak drift fell from 13.31 to 3.73 mm compared with
unknown yaw. The two biases produced 20.67 and 8.77 mm of drift respectively.
The same error magnitude can push along the jaws or across them.

A stationary target has no motion-induced lag. The 100 ms admission limit
rejected every 150 ms sample before motion. For loss we searched four
frames aged 0, 40, 80 and 120 ms, taking the freshest available. Nine
requests had no frame, four only stale data. The theoretical chance of
at least one fresh frame is 1 − 0.5³ = 87.5%. At speed v, lag Δt could
add v Δt of positional error. Moving targets were not simulated.

The screen exceeded 90% through 5 mm and 15° separately. Confirmation
gave 87/96 at 7 mm and 85/96 at 8 mm. At 7 mm eight requests failed
admission and one missed during grasp. At 8 mm ten failed admission and
one missed. This is partly a workspace-edge effect. At 15° confirmation
gave 89/96 with seven one-pad failures. Joint 2 mm and 10° gave 61/64
in screening and 93/96 in confirmation (91.2–98.9% for the latter).

![Perception sweeps](docs/phase2/tolerance.png)

The boundary set changed the conclusion. With perfect yaw, 3 mm gave
117/128, then 4 and 5 mm each gave 115/128 (89.8%). At 6 and 7 mm the
rate rose to 119/128, then 117/128 at 8 mm. An error can shift a cube
into a different contact pattern. These observations do not establish
that a larger error is beneficial. With perfect XY, 12° gave 127/128,
15° gave 105/128 and 18° gave 96/128. Both signs of 15° produced misses.
Joint 2 mm and 10° gave 114/128 (82.5–93.4% interval), below the
target by point estimate. No unexpected collisions occurred in the
three cube sweeps.

A separate model adds independent zero-mean normal errors to X and Y
and a 10° standard deviation normal error to yaw. At 2 mm standard
deviation per axis it scored 116/128 (84.3–94.6%), at 5 mm it scored
104/128 (73.6–87.1%). The same standard normal draws were scaled across
these conditions. A per-axis standard deviation σ implies radial RMS
√2 σ, so these rows cannot be interpreted as fixed-radius tests.

## Independent camera target check

The final protocol uses seed 232304 with 160 new scenes. For each
ordered series (XY only, yaw only, combined), stop crediting levels at
the first pointwise 95% Wilson lower bound under 90%. We tested every
declared level regardless of the decision. These are engineering targets
for this simulated distribution. A radial error and a yaw error that
separately pass may fail when combined.

![Camera checks](docs/phase2/camera.png)

| Final isolated or joint error | Pickups | 95% interval |
|---|---:|---:|
| 1 mm alone | 158/160 | 95.6–99.7% |
| 2 mm alone | 151/160 | 89.7–97.0% |
| 3 mm alone | 143/160 | 83.6–93.3% |
| 12° alone | 160/160 | 97.7–100% |
| 13° alone | 159/160 | 96.5–99.9% |
| 14° alone | 158/160 | 95.6–99.7% |
| 1 mm and 5° | 158/160 | 95.6–99.7% |
| 2 mm and 5° | 145/160 | 85.1–94.2% |
| 2 mm and 10° | 146/160 | 85.8–94.7% |

**Isolated limits.** The last passing tested levels were 1 mm with
perfect yaw and 14° with perfect XY under the final confidence rule.
The 2 mm point estimate passed 90% but its lower bound narrowly missed.
The adjacent 15° level was inconsistent in earlier sets. Do not combine
the isolated limits. At the recommended joint target, both failures were
pre-motion rejections. All 158 admitted attempts succeeded, with 1.00 mm
mean error, 4.456 s completion, 5.70 mm mean peak drift and zero unexpected
collisions. No final setting incurred an unexpected collision.

See [camera results](docs/phase2/camera.csv) for each denominator,
interval, admission count, failure breakdown, collision count, error,
completion time and drift.

## C and D • Rigid objects and policy choice

Object trials mix boxes, upright cylinders and asymmetric convex prisms
with one corner removed. The cut removes 8% of rectangular volume. We
enable MuJoCo multi-contact collision detection for all three shapes in
this study. An initial reset check found single-point contact let a sample
clipped prism sink about 2.4 mm below its ideal center height. Multiple
contacts reduced this discrepancy to about 0.3 mm. All policies share
the same model per scene. The varied object settles for 100 extra physics
steps after setting its height and yaw. Use these results within the
object comparison, separately from the cube sweep.

Widths or diameters are 18, 22, 26 or 30 mm, lengths 32, 38 or 44 mm
for prisms, heights 18, 24 or 32 mm. Density ranges from 0.45 to 1.15
g/cm³ and mass equals density times volume. Test masses ranged from 3.103
to 42.646 g. Sliding friction on both pads and the object takes values
0.55, 0.85 or 1.2. The table is unchanged. There is no assumption that
every requested width will fit or every load can be held. The simulation
retains gripper limits and force caps. These ranges are not payload ratings.

All arms use 2 mm radial error. Prisms have a measured width-axis angle
with ±10° error, equivalent modulo 180°. Cylinders have no identifiable
yaw and use the world axis. The observed width and length include independent
1 mm standard deviation Gaussian errors. The measured normal, dimensions
and position are synthetic vision inputs. Mass, friction, actual pose,
shape geometry, contacts, success and displacement are unavailable to the
policy at decision time. The generator assumes it can identify circular
objects and label the short axis correctly before adding noise.

The bandit selects once per trial from short-axis, world-aligned or
perpendicular grasp. It groups observed length/width ratios below 1.35
as compact and others as elongated. For each group, estimate Q as the
average of pickup indicator minus unexpected collision indicator for
each action. Choose the largest Q, breaking ties toward the short axis.
This is a single-step learning problem. It does not learn joint commands.

* Training seed 232310, 60 scenes per action. Short scored 53/60, fixed
  and perpendicular each 46/60. Collision episodes were 1, 1 and 3
  respectively. The learner chose short for both groups.
* Validation seed 232311, 40 scenes. Learned and short each scored 37/40
  versus fixed 32/40. No collisions. Promotion required beating both
  controls without extra collision episodes. The learner failed that gate.
* Held-out seed 232312, 100 scenes. The frozen learned policy repeated
  the short-axis choice. There is no incremental learning gain.

| Held-out result | Fixed | Short axis | Short 95% interval |
|---|---:|---:|---:|
| Rectangular boxes | 29/34 | 32/34 | 80.9–98.4% |
| Cylinders | 31/33 | 31/33 | 80.4–98.3% |
| Clipped prisms | 15/33 | 25/33 | 59.0–87.2% |
| All | 75/100 | 88/100 | 80.2–93.0% |

![Matched object comparison](docs/phase2/objects.png)

Short-axis won 19 pairs and lost six. Under equal win odds the two-sided
exact paired sign test gives p = 0.0146 across 25 discordant pairs.
The fixed interval was 65.7–82.5%. Neither arm had a held-out unexpected
collision. Mean error went from 4.71 to 3.70 mm, peak drift from
14.51 to 11.12 mm and successful completion from 4.449 to 4.451 s.
Three requests per arm failed admission. Short-axis had six one-pad
timeouts and three bilateral failures. The clipped subset remains the
weakest. One asymmetric convex shape cannot stand in for arbitrary litter.

Keep the fixed controller as the frozen comparator. Prefer conventional
orientation planning for further simulation. A useful follow-up is to
estimate parallel contact surfaces and grasp center from a segmented
outline, especially near missing corners. Closure timing, opening width
and regrasp were not trained. Reliable recovery needs observations after
closure, such as an updated camera track or measured jaw position. Using
the simulator's contact flag directly would inflate transfer expectations.

## E and F • Reproduction and integration

Run from experiment with the existing pinned model and virtual environment.
The recorded stack was Python 3.12.1, NumPy 2.4.6, SciPy 1.18.0 and MuJoCo
3.3.7. Six CPU workers run matched scenes sequentially within each worker.
The GPU is unnecessary. Check free resources first and run one study at
a time. Each destination must be new.

~~~powershell
$env:CUDA_VISIBLE_DEVICES = '-1'
$env:OPENBLAS_NUM_THREADS = '1'
$env:MKL_NUM_THREADS = '1'
$env:OMP_NUM_THREADS = '1'
.venv/Scripts/python.exe phase2.py runs/new-screen
.venv/Scripts/python.exe confirm_perception.py runs/new-confirm
.venv/Scripts/python.exe boundary.py runs/new-boundary
.venv/Scripts/python.exe camera_targets.py runs/new-camera
.venv/Scripts/python.exe object_study.py runs/new-objects
.venv/Scripts/python.exe phase2_stats.py runs/new-screen runs/new-confirm runs/new-boundary runs/new-camera
.venv/Scripts/python.exe phase2_figures.py runs/new-screen runs/new-confirm runs/new-boundary runs/new-objects runs/new-plots
.venv/Scripts/python.exe camera_figure.py runs/new-screen runs/new-confirm runs/new-boundary runs/new-camera runs/new-plots
.venv/Scripts/python.exe -m pytest -q
~~~

Local raw evidence lives under runs/p2-perception-01, p2-confirm-01,
p2-boundary-01, p2-camera-01 and p2-objects-01. Each folder preserves
the relevant source versions and protocol. JSONL includes simulation
truth for offline scoring only. The object folder also has split case
manifests, policy scores and the validation decision. The CSVs in
docs/phase2 are compact summaries for sharing. The runs tree is ignored
by Git. Replaying a seed is a reproduction, not a fresh test.

The [vision interface](VISION_INTERFACE.md) specifies metric coordinates,
yaw, clock, validation and proposed result messages. The offline parser
returns a placement and yaw. There is no robot connection. The next
measurement is a calibration error distribution across the workspace,
including depth assumptions, clock offset, yaw estimation and the
frequency of missing frames. No camera or hardware accuracy is claimed.
