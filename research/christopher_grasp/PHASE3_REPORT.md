# Curiosity Phase 3 • Planning from masks and recovering failed grasps

**Five-frame position averaging plus bounded recovery achieved 144/150
pickups (96.0%, 95% interval 91.5–98.2%) with independent 5 mm offsets
per frame.** With the same offset across five frames, success fell to
132/150 (88.0%). The dominant question for the camera is how much error
persists across frames. Keep the Phase 2 calibration target until measured.

[Integrated results](docs/phase3/integrated.csv) ·
[Mask interface](MASK_INTERFACE.md) · [Unchanged cube interface](VISION_INTERFACE.md) ·
[Phase 2](PHASE2_REPORT.md)

![Final paired comparison](docs/phase3/integrated.png)

## Final independent experiment

Each row uses the same 150 fresh placements, 25 per shape. The integrated
simulation follows one path per request. The initial grasp uses the hybrid
rule below. Retries use fresh observations and penalize previous candidates.
A burst contains five views of one stationary scene, with nominal ages
0, 20, 40, 60 and 80 ms. The synthetic errors are translations of the
rendered mask rounded to pixel resolution. Ages are modeled, with no
inference or transport time added to the physics clock.

| Per-frame XY perturbation | 1 attempt | Up to 2 | Up to 3 | Final 95% CI | Collision episodes |
|---|---:|---:|---:|---:|---:|
| 5 mm independent direction | 139 | 144 | 144 | 91.5–98.2% | 0 |
| 10 mm independent direction | 130 | 139 | 140 | 88.2–96.3% | 0 |
| 5 mm same direction within burst | 129 | 132 | 132 | 81.8–92.2% | 1 |
| 5 mm constant +X bias | 125 | 131 | 132 | 81.8–92.2% | 2 |

Independent noise changes direction every frame. Shared noise changes
direction only after retreat. Bias persists across all attempts. The
predeclared decision required the lower 95% limit to clear 90%. Only
independent 5 mm passed. At this level, the four admission failures were
three IK rejections and one workspace rejection. Two lost holds went
undetected. Mean success time was 6.31 simulated seconds, mean final
preclosure offset 3.31 mm and mean peak per-attempt drift 8.89 mm.
Boxes, clipped prisms and bottle proxies each scored 25/25, tapers 22/25,
elbows 23/25 and crumpled proxies 24/25. Small subsets have wide intervals.

All three unexpected contacts were palm/object contacts. Two occurred
during pickups that met the hold criterion. At 10 mm the point estimate
exceeded 90%, but the lower bound did not. At 5 mm independent noise the
five extra wins from retries gave a two-sided paired p of 0.0625. This is
weak evidence for the retry increment alone at that level. See the
[complete metrics](docs/phase3/integrated.csv) and [paired counts](docs/phase3/integrated-paired.json).

## A • From pixels to candidate grasps

The synthetic pinhole camera is centered at (235, 0, 600) mm looking
down. MuJoCo casts 256 × 256 rays through a 1 mm grid at z = 12 mm.
The nearest visible object parts form one binary instance mask. The
renderer uses object IDs to label pixels. The planner receives only the
mask and its fixed registration, never IDs, hidden dimensions, pose,
friction, mass, object class or contact forces. It assumes perfect instance
identification before injected imperfections. No detector was trained.

![Six captured masks with competing candidates](docs/phase3/masks.png)

1. Keep the largest external contour. Reject tiny regions and silhouettes
   reaching an image edge. The foreground mean c = Σpᵢ/N is the centroid.
2. **Short axis** uses the minimum-area oriented rectangle around the convex
   hull. Close across its shorter dimension at its center. This implements
   the Phase 2 short-axis rule with a mask-derived pose. Phase 2 had a
   synthetic width-axis estimate, different objects and start conditions.
   Its historical 88/100 is context only.
3. **PCA** uses the centroid and the smaller-eigenvalue eigenvector of
   Σ(pᵢ − c)(pᵢ − c)ᵀ/(N−1). A near-square can have an unstable axis.
4. **Core** uses the rectangle orientation at the near-maximum of the
   Euclidean distance transform nearest the centroid. Distance measures
   the radius of an inscribed disk and may favor the wrong end of a shape.
5. **Contact score** scans the rectangle and PCA axes, rectangle offsets
   ±10°, ±20° and the perpendicular. Across each 13 mm pad neighborhood
   it finds the outer occupied pixels along the closing direction.
   The two extreme points approximate opposing, antipodal contacts.
   Low variation in each edge favors parallel surface patches. It is a
   2D heuristic and cannot certify friction cones or 3D force closure.

For a candidate midpoint with mask distance D, centroid distance C, edge
standard deviations L and R, extra width I in a wider 17 mm neighborhood,
local width W and N occupied slices, maximize

    0.20 min(D,12) − 0.16 C − 1.4(L + R) − 0.45 I − 0.055 W − 0.35(13 − N)

Lengths use millimeters. Require N ≥ 9, D ≥ 4 and 12 ≤ W ≤ 38 for scored
pairs. Keep up to six candidates separated by at least 4 mm or 12°.
Fallback is the rectangle if the search is empty. These heuristic limits
apply to the search only. Simulated contact and actuator limits determine
actual fit. No full path clearance guarantee follows from a mask.

| Clean-mask method | Pickups | 95% CI | Collision episodes |
|---|---:|---:|---:|
| Short axis | 54/60 | 79.9–95.3% | 1 |
| PCA | 53/60 | 78.2–94.2% | 0 |
| Core | 49/60 | 70.1–89.4% | 0 |
| Contact score | 51/60 | 73.9–91.9% | 0 |

Contact scoring beat short axis on two matched scenes and lost five
(p = 0.453). It helped elbows (10/10 vs 8/10) but hurt clipped prisms
(5/10 vs 7/10). For this reason we tested a hybrid on **new scenes**.
Use contact scoring when silhouette solidity, contour area divided by
convex hull area, is below 0.84. Otherwise use short axis. This threshold
is exploratory. On 120 fresh clean scenes the hybrid scored 115/120 versus
112/120 for short axis (three wins, zero losses, p = 0.25).

## B • Perception robustness and temporal averaging

![Camera perturbations and five-frame comparison](docs/phase3/perception.png)

The [60-scene screen](docs/phase3/mask.csv) used the same starting masks
for each method within a condition. Perturbations included a smooth random
boundary warp (64 × 64 normal displacement field upsampled and scaled by
1.6 pixels), 5 × 5 erosion, removal of the leftmost 30% of silhouette span,
lowering the camera to 320 mm, wrongly projecting to the floor, moving
the camera (+6,−4) mm, +5 mm calibration bias, 2/5/10/15 mm radial offsets
and a combination of warp and 5 mm shift. Under partial occlusion short
axis scored 47/60 and contact scoring 46/60. At 10 mm they scored 37/60
and 40/60. At 15 mm they fell to 28/60 and 26/60. Static 80 ms inputs
reproduced clean results. The inherited 100 ms admission rule rejected
all 150 ms inputs. Movement during latency remains untested.

For five frames keep the latest orientation and local grasp offset, then
translate by mean centroid minus newest centroid. Independent, zero-mean
errors of equal radial magnitude r yield expected squared mean error
r²/5 because the cross terms average to zero. At r = 5 mm this predicts
2.24 mm RMS translation before rasterization and projection error. A
constant bias survives intact.

| 120 paired scenes | Short | Hybrid | Five-frame hybrid | Fused 95% CI |
|---|---:|---:|---:|---:|
| Random 5 mm | 99 | 100 | 113 | 88.4–97.1% |
| Random 10 mm | 77 | 73 | 101 | 76.6–89.6% |
| Fixed 5 mm | 99 | 99 | 99 | 74.7–88.3% |

Against single-frame hybrid, averaging won 15 and lost two at 5 mm
(p = 0.00235), won 31 and lost three at 10 mm (p < 0.00001), and
changed no outcomes under bias. Fused trials had one collision episode
at 5 mm and two at 10 mm. The matched methods reused exact duplicate
actions within a case. [Metrics](docs/phase3/fusion.csv) ·
[Paired tests](docs/phase3/fusion-paired.json)

## C • Rigid bodies and mechanics

Each family has uniformly randomized yaw. Nominal envelope widths are
18, 22, 26 or 30 mm, lengths 32, 38 or 44 mm and heights 18, 24 or 30 mm.
Mass is uniform from 5 to 32 g and object/pad sliding friction is 0.55,
0.85 or 1.2. These independent stress settings are not measured waste
properties. A box and a clipped prism anchor the comparison. The bottle
has a narrower rectangular neck. The L-shaped elbow is concave. Both
use two adjacent collision boxes on a single rigid body with distributed
mass. A trapezoidal footprint makes the taper. A faceted convex hull with
an uneven roof approximates a crumpled item. There is no paper deformation,
crushing, flexible packaging, hollow bottle behavior, clutter or rolling
bottle model. The scorer recognizes contact on all parts.

The initial reset places the arm at a parked observation pose. After each
admitted observation it physically interpolates to the original home pose
and runs the bounded feedback tracker with yaw-aware IK. The controller
targets a fixed 22 mm pinch height and never reads actual object height.
It closes at 1.8 s and lifts at 3.8 s. Phase 3 uses a fixed 5 s window
after transit so privileged termination cannot trigger a retry. The
first attempt takes 6.04 simulated seconds including transit. This also
makes direct comparisons to Phase 2 timing inappropriate.

A scored hold requires ≥30 mm lift relative to the original settled height,
simultaneous positive pad forces and no extra support continuously for
the final ≥0.5 s. A 2 ms physics check monitors contact. Unexpected
force-bearing pairs above 0.000001 N count, excluding pad/object and
object/table contacts. A collision episode counts once regardless of
duration. This is a model contact metric, not proof of safe motion.

## D and E • Recovery and sequential learning

The decision uses the measured end-of-lift jaw angle. If it is within
0.005 rad of −0.15 rad, the simulation estimates an empty grasp. Otherwise
stop with occupancy unverified. A pilot threshold of −0.12 rad would
have released some narrow successful holds. The narrower empty window
was fixed before training. The privileged scorer can label a false stop
but cannot change the action. A workspace rejection, tracking stop or
unavailable mask ends the request. Only a completed, estimated-empty
attempt triggers recovery.

The simulated arm opens, retreats through home and parks. A new ray image
captures the object's displaced position. No reset or object teleport
occurs between attempts. The next mask supplies a centroid and axis.
To diversify, remember the previous grasp relative to that mask centroid.
Subtract 4 max(0, 1 − d/7 − a/35) for each previous candidate, where d is
relative position difference in mm and a is the smaller angle modulo 180°
in degrees. The same pair can still win if alternatives are poor. This
memory compensates translation but does not explicitly undo object rotation.

All four arms begin with the same contact-scored grasp. Each fresh mask
has 5, 10 or 15 mm random translation, balanced across the total sample.
The radius stays fixed per scene and the direction redraws per observation.
The repeat arm runs the identical planning rule on each updated mask.
The adaptive arm penalizes old candidates. The learned policy chooses
between them. This is a harder distribution than the final burst study.

![Matched recovery budgets](docs/phase3/recovery.png)

| Held-out policy | One | Two | Three | Final 95% CI | Mean success time |
|---|---:|---:|---:|---:|---:|
| Single | 83/120 | 83/120 | 83/120 | 60.4–76.7% | 6.04 s |
| Repeat strategy | 83/120 | 92/120 | 94/120 | 70.1–84.8% | 7.14 s |
| Adaptive | 83/120 | 94/120 | 96/120 | 72.0–86.2% | 7.27 s |
| Learned | 83/120 | 93/120 | 94/120 | 70.1–84.8% | 7.05 s |

Repeat rescued 11 over single with no losses (p = 0.00098).
Adaptive beat repeat in three pairs and lost one (p = 0.625). The best
observed rate does not demonstrate superiority over repeating. There
were zero held-out collision episodes in this study. Of 37 first-round
failures, 11 were admission failures, three appeared occupied despite
failure and 23 triggered reobservation. With adaptive recovery, 15 final
failures were rejections and nine involved failed physical holds. Five
failed requests appeared occupied. No verified hold was released on the
held-out paths. A jaw reading alone remains an imperfect success signal.

### Sequential Q experiment

From each observed retry state the simulator branches by copying the
complete current physical state. Different actions can move the object
differently, changing whether the next view is available and its content.
One policy follows only its chosen path. The final integration experiment
runs without branching. This distinction prevents selecting the best
outcome with knowledge of the future.

State consists of attempt index (2 or 3) and whether the measured
centroid moved at least 20 mm since the previous mask. The policy uses
no true pose, contact, mass, simulator reward or branch result at inference.
For each state-action pair, average the target below working backward
from attempt 3.

    Q target = continuation − 0.03 − 0.25 × collision indicator

At a terminal branch continuation is the verified retained pickup
indicator. Otherwise use max Q at the next measured state. Training
labels use the independent scorer. The collision indicator is cumulative
along the branch, so a persistent collision history can be penalized at
both stages. Both actions are simulated from each training node. Related
branches are correlated and are never counted as independent test scenes.

Only 27 training nodes reached the second decision and 20 reached the
third. The fitted table chose diversity on attempt 2 after a large
displacement and repeat elsewhere. Validation scored 50/60 learned,
50/60 repeat and 49/60 adaptive. Promotion required beating both controls
with no extra collision episodes. It failed. On held-out scenes learned
won one pair and lost one against repeat. **Do not promote the learned
policy.** Extra retries, burst averaging and calibrated failure sensing
are better-supported priorities.

[Validation](docs/phase3/validation.csv) · [Test metrics](docs/phase3/test.csv) ·
[Paired contrasts](docs/phase3/paired.json)

## F • Reproduction and limitations

| Study | Seed | Unique targets | Proposals excluded before assignment |
|---|---:|---:|---:|
| Mask development screen | 33101 | 60 | 20 |
| Recovery training | 33201 | 120 | 63 |
| Recovery validation | 33202 | 60 | 25 |
| Recovery test | 33203 | 120 | 34 |
| Hybrid and averaging comparison | 33301 | 120 | 53 |
| Integrated final check | 33401 | 150 | 59 |

All 630 scene centers are distinct. Pose and error conditions are matched
within each study. As in Phase 2, draw X uniformly over 140–330 mm and
Y over ±95 mm, then screen intended positions for endpoint reachability.
The IK tolerances are 1 mm and 3° at grasp, 5 mm and 9° at transit
endpoints. Estimated positions rejected later stay in the denominator.
All success intervals are pointwise 95% Wilson intervals. For p = k/n
and z = 1.96, the endpoints are

    (p + z²/(2n) ± z sqrt(p(1−p)/n + z²/(4n²))) / (1 + z²/n)

Paired p-values use a two-sided exact binomial test over disagreements.
They are exploratory, with no multiple-comparison adjustment. Subsets
are small. Do not pool repeated scenes, methods or budgets.

Error is the preclosure 3D distance to the 22 mm waypoint above the
object body's XY at the start of that attempt. A deliberate noncentral
grasp may increase this number. Drift is peak horizontal displacement
from that XY at 20 ms control endpoints. Retry summaries report last
executed targeting error and maximum per-attempt drift. They exclude
displacement during retreat. Time averages successful paths, including
motion and recovery, excluding perception compute. Failure labels include
no pad, one pad, lost hold (bilateral contact without the final criterion),
no mask, stale, workspace and IK rejection. Single-frame screen detector
flags reflect the early pilot threshold and never control retries. Use
the recovery and integrated tables for false-stop and release counts.

### Audit trail

* A workspace validator exception interrupted the first mask run after
  28 scenes. The corrected runner counted out-of-range estimates as
  rejections. The original prefix is intact in runs/p3-mask-01. The
  combined runs/p3-mask-02 includes that prefix and the remaining 32
  cases, preserving the same protocol.
* In runs/p3-recovery-01 the original logger recorded effective budget
  one for all requested single-arm budgets. The raw decision JSON's
  single-arm [0,0] entry is an empty selection. Analysis restores the
  requested budget by declared order and exactly replays every field
  from each saved tree. Correct single counts are 41/60 validation and
  83/120 test. The decision compared only repeat, diverse and learned,
  so the promotion result is unchanged. New runs record both the
  requested budget and actual attempt count.
* runs/p3-fusion-01 and runs/p3-integrated-01 contain the independent
  follow-ups. Snapshots record executed versions. After extraction of
  the simulator-free runtime and centroid-only processing of older
  frames, one multi-attempt path per shape reproduced exactly, including
  hashes and physics results. No Phase 2 files were edited.

### Raspberry Pi considerations

See [MASK_INTERFACE.md](MASK_INTERFACE.md). The lightweight runtime
requires NumPy and OpenCV. On this laptop 60 local first-grasp calls
cycling through six stored clean masks took about 5.1 ms median for
one frame and 6.7 ms for five copies of one view. These are illustrative
planner costs, excluding camera exposure, segmentation, calibration,
transport, IK and physics. No Pi speed is established.

Before physical use, validate mounting rigidity, lens distortion, exposure
timestamps, cross-frame correlation, inference latency, segmentation
accuracy, table and object height, pixel-to-base registration, independent
track association, arm zeros, FK and backlash, grip aperture and force,
jaw sensor noise and quantization, load, friction, object deformation,
arm occlusion, safe transit and parking, emergency stops and independent
confirmation of lift and release. The simulated retreat assumes clearance.
The simulated jaw threshold must not authorize physical opening. No
camera, Pi, servo or other robot hardware was accessed.

### Running again

Use the experiment virtual environment with Python 3.12.1, NumPy 2.4.6,
SciPy 1.18.0, MuJoCo 3.3.7, OpenCV 5.0.0 and Matplotlib. Retain the pinned
model and existing Phase 2 modules. Run sequentially on a machine with
room for six CPU workers. Each output directory must be fresh.

~~~powershell
$env:CUDA_VISIBLE_DEVICES = '-1'
$env:OPENBLAS_NUM_THREADS = '1'
$env:MKL_NUM_THREADS = '1'
$env:OMP_NUM_THREADS = '1'
.venv/Scripts/python.exe -m phase3.screen runs/new-mask
.venv/Scripts/python.exe -m phase3.recovery runs/new-rec
.venv/Scripts/python.exe -m phase3.fusion runs/new-fusion
.venv/Scripts/python.exe -m phase3.integrated runs/new-final
.venv/Scripts/python.exe -m phase3.analysis runs/new-mask runs/new-rec runs/new-results
.venv/Scripts/python.exe -m phase3.figures runs/new-mask runs/new-rec runs/new-fusion runs/new-results
.venv/Scripts/python.exe -m phase3.final_metrics runs/new-final runs/new-results
.venv/Scripts/python.exe -c "from pathlib import Path; from phase3.archive import chart; chart(Path('runs/new-results'))"
.venv/Scripts/python.exe -m pytest -q
~~~

The offline archive, excluded from Git, includes raw per-scene records, sampled masks, source
snapshots, the current scripts, figures, tables and a SHA-256 index.
It complements the repository and does not duplicate model assets.
Replaying the same seeds checks reproducibility. Use new seeds for
any future claim.
