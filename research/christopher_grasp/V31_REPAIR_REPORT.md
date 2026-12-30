# V3.1 bounded simulation repair

Hardware-access hold remains active. No SSH, serial, torque, physical movement or
RL updates occurred. Original V1/V2/V3 source/checkpoints/data remain preserved.
New namespace so101_rl_v31; artifacts runs/v31-controller-repair-20261209/.
The45min diagnostic ceiling began22:38:36 PST Dec9, deadline23:23:36. The training,
recovery and probe program completed in77.92s; the remaining work was local
implementation, tests, review and reporting, all before that deadline.

## Contract: so101-controller-v3.1-29

These29 inputs are different from the privileged V2 actor's29 inputs. Version,
field order and normalization must all match before a checkpoint can load; equal
vector lengths do not establish compatibility. Fresh128x128 actor and critics,
fresh BC Adam3e-4, fresh empty replay. No old weights/replay loaded. Critics and
SAC optimizers were initialized but not trained. BC optimizer, demonstrations,
model/empty replay/RNG/contract are saved at every2000 BC updates.

| Indices | Raw feature / units | Encoding and real source |
|---|---|---|
|0-5|six model joint positions, rad|Unscaled; calibrated encoder-to-model angles, including gripper hinge.|
|6-11|six estimated joint velocities, rad/s|Divide by10; two timestamped calibrated encoder samples, finite difference.|
|12-15|previous normalized policy action|Unscaled[-1,1]; controller memory. Reset zeros are a sentinel, not a servo command.|
|16|episode step/300|Unscaled; explicit50Hz episode clock/reset.|
|17-19|accumulated Cartesian target XYZ, m|Subtract[.25,0,.06], divide by.1; controller's accepted target state.|
|20-25|current commanded six hinge setpoints, rad|Unscaled; retained bounded actuator commands, including absolute gripper command.|
|26-28|target minus FK-derived TCP XYZ, m|Divide by.01; target memory minus FK from calibrated measured joint positions. This is not independent Cartesian sensing.|

Fixed offsets/scales only, no learned normalization or running statistics. All
features finite and dimension/action/phase checked. No object XYZ/velocity,
contact, support or held-success inputs. Simulator contacts remain reward and
evaluation data, with unchanged lift>=3cm,>=0.5s continuous bilateral positive
finger force and no environmental support.

Real path remains conditional on deferred model-zero/gripper/TCP/base validation.
EncoderHistory needs two fresh real samples; FK must use those calibrated angles.
Keep command memory in model radians/meters after conversion/filtering and
successful command acceptance, not raw ticks or an unconstrained policy proposal.
Unknown command history must cause refusal/reset, not substitution of measured
angles or stale/zero goal registers. Future supervised initialization must
establish adopted commands explicitly. No such hardware initialization occurred.

Reset timing: same fixed object/robot reset and post-settle two-sample velocity
measurement as V3. Target starts at FK-derived TCP; commanded setpoints retain
the actual simulated actuator commands. Previous-action sentinel=zero,phase=0.
Unlike previous action alone, new commanded-gripper input covers reset where the
sentinel does not describe the current grip setpoint. At each20ms policy action,
XYZ target accumulates4mm times action and clips to workspace; IK updates arm
commands with0.05rad increment caps, gripper maps to[-.15,.9]rad. Physics advances
in2ms samples, stopping immediately on valid success. Returned observation is
post-step current command/sensor state and applied previous action, before the
next policy call. Final partial physics duration is used for velocity estimates.

## Data, corrective recovery and selection

Fresh nominal demonstration:223 transitions, pure procedural expert pickup.
No reuse of the old17-input dataset. Nominal-only BC at2000 updates still failed.
At failed milestones, saved exact states the learner actually visited at steps
5,10,20,40,70. A separately restored expert continuation had to complete physical
pickup before its labeled trajectory entered BC data.34/35 continuations passed;
the failed6k/step70 continuation was preserved but excluded. Final dataset6859
transitions =223 nominal +6636 admitted corrective transitions.

This is verified-recovery dataset aggregation in simulation. Expert uses simulator
object state for labels, never as actor input. Learned evaluations execute only
the neural actor plus the common IK/limits, without scripted/expert blending.
No hybrid-controller result is counted as repaired-policy success.

Closed-loop evaluation every2000 BC updates records per-axis action error versus
expert queried on that learner state, teacher-forced dataset errors separately,
peak approach/descent TCP errors against a matching expert reset, and first
5mm divergence. Selection: pickup first, then peak early TCP, then worst per-axis
action RMSE; mean regression loss never selects the baseline.

## Actual outcomes

| Test | Pickups | Meaning |
|---|---:|---|
|Fresh expert, fixed reset|1/1|Nominal feasibility|
|Fresh controller-state BC at2k|0/1|Added state alone with short BC was insufficient|
|Corrective-data BC at16k|1/1|First successful pure BC checkpoint,228 actions|
|Frozen16k BC repeated identical resets|3/3|Deterministic reproducibility only|
|Frozen16k BC, modest robot-start offsets|2/12|Distinct diagnostic starts; fragile|
|Matching expert on those offsets|12/12|These starts are feasible for expert|

Repaired pickup reaches83.97mm max lift and0.500s valid continuous hold. Frozen
checkpoint: runs/v31-controller-repair-20261209/checkpoints/bc-016000/model.zip;
frozen-baseline.json has itsSHA256. Freeze preceded all start-state probes and
probes never selected a different checkpoint.

The12 probes each perturb exactly one of six initial joint angles by+/-0.01rad
(+/-0.573deg); other angles unmodified, object stays fixed atXY(.25,0). Commands
adopt the perturbed pose in simulation,20ms settling and fresh TCP target reset.
Only lift-joint negative offset and gripper negative offset succeeded. There is
no object-location, shape, mass, friction or observation-noise generalization test.

## Trajectory improvement and remaining errors

Old and new expert reference trajectories match exactly. For the first1.8s:

| Metric | Original V3 BC | Repaired V3.1 BC16k |
|---|---:|---:|
|First TCP error>5mm|0.14s|0.24s|
|Peak approach TCP error|21.62mm|16.34mm|
|Peak descent TCP error|77.50mm|17.99mm|

The repair reduces early peak error and achieves pickup, but does not faithfully
track the expert trajectory. Repaired early per-axis action RMSE on its own
visited states is[X.358,Y.259,Z.673,gripper.486] normalized units; maximum errors
reach[X1.645,Y.373,Z2.000,gripper2.000]. Teacher-forced errors on the expanded
dataset are much smaller: RMSE[X.0512,Y.0196,Z.0936,gripper.1083]. These are
different metrics, not interchangeable evidence. Large local errors and2/12
perturbation success preclude a robust grasping or hardware-readiness claim.

Controller state, normalization/network width and corrective data all changed;
these results do not isolate the causal contribution of each change. Do not
attribute the complete gain to one added feature alone.

## Artifacts, checks and next step

Videos (fresh saved-model inference; TCP replay error0):
- repaired-bc-pickup.mp4
- initial-state-feedback-bc-failure.mp4
- repaired-bc-perturbed-pan-failure.mp4

Plots: bc-repair-trajectories.png, early-tcp-errors.png. Every rollout and verified
recovery has full state/action/error traces; recovery snapshots and admitted
labels, model/optimizer/RNG/corpus per milestone, exact executed source under
source/, and dependency/code hashes are preserved. No final test seeds used.

68 local tests pass, including privileged-state isolation, visibility of hidden
commands, exact snapshot continuation, incompatible same-dimension rejection,
normalization mismatch rejection and selection. Review fix after the completed
run excludes budget-interrupted/incomplete trajectories from best selection;
executed successful baseline/probe outcomes were unaffected.

Prepared only: rl-comparison-plan.json specifies a separate maximum5000-step/
15min comparison, exact frozen BC actor and normalization, fresh critics/
optimizers/replay, initial-policy evaluation before updates, matched criteria,
checkpointing and objective-fault/deadline stops. No RL was launched. Given2/12
start robustness, additional verified corrective BC on development starts is a
better next step than substantial RL or overnight training. Any later comparison
must retain this baseline and report paired success counts, not return alone.

Physical execution remains disabled. This remains an encoder/controller-state,
fixed-location simulation skill, blind to object displacement/slip. Independent
object-height/contact/support measurements are still needed for physical success
supervision, and live object feedback for object-aware recovery.
