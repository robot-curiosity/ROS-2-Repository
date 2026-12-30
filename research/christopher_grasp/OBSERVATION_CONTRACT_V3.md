# Actor observation audit and separate V3 contract

Hardware-access hold remains in force until explicit authorization. Everything
here was implemented/tested locally. There is no serial/SSH/motor transport in V3.

## Actual V2 actor, not just environment metadata

V2 uses SB3 MlpPolicy/FlattenExtractor,29 ->64 ->64 ->4 action distribution.
All29 flattened entries feed the actor first layer. There is no actor-only mask,
and the critic receives the same29 entries plus4 actions. The saved-model audit
in runs/v3-proprio-fixed-development-20261209/v2-actor-audit.json records actual
layer dimensions, model hash, extractor class and nonzero weights per column.
Connectivity is not a causal feature-importance analysis.

| V2 indices | Feature | Source/category and redundancy |
|---|---|---|
|0-5|six joint angles rad|Physically measurable encoders after model-zero/sign/gripper calibration. Raw encoders already read successfully.|
|6-11|six joint velocities rad/s|Defensible estimate from timestamped calibrated angles; derived from encoder history. Exact MuJoCo qvel is not a hardware measurement.|
|12-14|object minus pinch XYZ|Simulation exact object pose; physically possible with calibrated3D tracking, currently unavailable. Derived from two positions.|
|15-17|pinch XYZ|Derived from calibrated joint angles and validated model/TCP/base transform; exact simulation FK currently masks calibration uncertainty.|
|18|lift above initial supported height|Derived object-height feature; privileged in V2. Appropriate for reward/evaluation.|
|19|continuous valid-hold duration|Privileged history of exact lift/contact/support; reward/success bookkeeping, not current hardware sensor input.|
|20|environmental support|Exact simulator contacts; reward/evaluation. Not established by camera presence or gripper load.|
|21|bilateral positive-force contact|Exact simulator finger contacts; reward/evaluation. Single servo stall/current cannot replace both contacts.|
|22|step/300|Available controller clock/phase after explicit reset; software state.|
|23-25|object velocity XYZ|Exact simulator state. Can be estimated from calibrated3D tracking, currently unavailable; derived from pose history.|
|26-28|target minus pinch XYZ|Controller target history minus derived FK. Redundant with target state and FK, which itself follows joint state.|

Object-relative pose + pinch reconstructs object XYZ. Lift is largely derivable
from it and recorded initial height; object velocity is pose history. Hold mixes
privileged contact and height history. Redundant does not mean harmless: all are
wired into V2, so none can silently disappear from an existing checkpoint.

## V3: so101-proprio-fixed-v3.0-17

Separate fresh actor/critic, both17 inputs,64x64 hidden layers. No V2 actor or
replay loads, no slicing of old weights, no privileged critic. Reward and physical
success remain corrected V2: lift>=3cm, continuously>=0.5s bilateral positive-
force contact, no environmental support. Exact contact/support/hold remains in
the simulator's reward/termination/evaluation info, never the actor vector.

| V3 indices | Meaning | Physical source |
|---|---|---|
|0-5|six calibrated model hinge angles rad|Verified ID mapping plus model-zero/sign and gripper-hinge calibration.|
|6-11|estimated joint velocity rad/s|Difference of two timestamped calibrated angle samples divided by actual elapsed seconds. Derived feature.|
|12-15|previous normalized policy action,4 floats|Local controller state, clipped[-1,1]; defined reset action is zero, not an invented sensor reading.|
|16|episode step/300|Controller phase;6s maximum at50Hz.|

Normalization identity. Sim velocity uses encoder-position differences over
actual elapsed simulated seconds, not exact qvel. Reset uses two post-settle
samples20ms apart. Physical EncoderHistory requires two real samples, matching
verified calibration ID; rejects missing/nonfinite/stale/future/duplicate/gapped
samples and invalid action/phase. It never emits a placeholder velocity. The
calibration ID is a caller prerequisite, not proof that calibration was done.
There is no live adapter or claim that its physical timing was validated.

Cartesian actions retain4mm increments/50Hz, bounded target and IK, absolute
gripper hinge target[-0.15,0.9]rad, joint-command increment cap0.05rad. Actor no
longer needs pinch FK as input, but the Cartesian action executor still requires
calibrated FK/TCP/base and conservative physical limits. V3 is an observation-
compatible architecture, not an authorized/validated physical controller.

## Clearly bounded first task

Initial cube center XY=(0.250,0.000)m exactly, zero XY jitter.24mm cube,25g,
axis-aligned reset; same fixed robot reset pose. No mass/friction/shape/noise/camera
randomization. Cube settles under physics and remains a free dynamic body.
V3 adds20ms of settling for two encoder samples before the episode clock starts.
The inherited8mm-square V2 task and this exact-location task are different
distributions; do not compare raw success counts as equal difficulty.

No object coordinates are fed to V3 or assumed constant after contact. This actor
is blind to object motion. It can execute a learned proprioceptive fixed-location
skill, but cannot identify displaced objects, explicitly track a slip, or recover
using unseen object state. Selecting this architecture trades feedback capability
for an encoder-only contract. Deployment cannot be claimed from simulation.

During physical contact/lifting, independent supervision/evaluation still needs:
- Metric object pose/height through time (calibrated depth/stereo or a visible
  known-size fiducial with camera-to-base registration), including occlusion rules.
- Both finger contact forces and absence of environmental/palm support, or a
  validated conservative measurement method; servo stall alone is insufficient.
- Timestamped lift/hold measurement to establish continuous physical success.

Those measurements are not V3 actor inputs. They are needed to score/supervise
a physical grasp under the same criterion and to implement any object-aware stop
or recovery. If object-aware adaptation is required, add validated visual/metric
feedback in a later architecture version and train it separately. An initial
manually measured location or a table-plane homography is not later3D object pose.

## Experiment integrity

20 freshly simulated procedural demonstrations (privileged teacher labels clearly
allowed, no privileged features), fresh17-input model/critics/optimizers/replay,
5000 BC updates. Save and evaluate initial BC before any SAC update; train a
bounded separate development run, preserve BC hash, save RL at5k/10k, choose by
pickup count only and retain earlier BC on ties. BC and RL use the same physical
success criteria. Repeated development seeds10000-10009 on an exactly fixed
deterministic reset do not provide10 independent randomized scenes. No V3 final
test or broad generalization claim. V2's already used20000-20099 final set is
excluded from V3 development; a future frozen V3 final evaluation needs a new
uninspected randomization protocol, not merely new labels for identical resets.

Existing V2 finished3,374,000 updates: initial BC100/100, selected RL100/100 on
matched final seeds. No pickup-success improvement was demonstrated. Its reward
return difference is not evidence of improved pickup reliability. V1/V2 and their
checkpoints/results remain preserved. No new long V2 training is authorized here.

## Measured V3 outcome

Bounded development run runs/v3-proprio-fixed-development-20261209 completed in
245.45s. Initial BC0/10, RL5000 0/10, RL10000 0/10; all failures timeout. Best
pointer retains initial BC on ties. Videos/traces and model/replay/RNG artifacts
are preserved independently for every phase; initial BC hash is unchanged.
These10 repeated labels correspond to the same deterministic reset, not10 distinct
scenes. No pickup improvement or deployment readiness is established.

The saved BC has training-action MSE~0.00603 when recomputed across4460 rows,
but only223 unique demonstrated observations:20 repeats of one fixed trajectory.
Its rollout achieves max lift~5mm and zero qualifying hold. This is evidence that
action regression fit alone did not produce successful closed-loop execution;
the exact causal contribution of imitation drift/partial observability is not
established. Previous action alone also does not reconstruct the accumulated
Cartesian target; explicit controller-target history or recurrence is a sensible
next software design check before increasing RL duration, alongside richer
rollout/BC data. Do not infer a need for privileged object/contact actor inputs
from this first failed run.

Run/source preserves the exact executed implementation and manifest hashes.
After it finished, review fixes added phase-end best-selection coverage and
actual BC/demo counts with refusal of partial initialization;57 local tests pass.
The executed full10k milestone path was unaffected by the phase-end fix.
Current V3 checkpoints are phase-boundary artifacts, not a claim of exact
mid-episode recoverability; V2's original full resume format remains unchanged.
