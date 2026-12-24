# SAC regression diagnosis and separate BC correction attempt

Original BC remains selected. Hardware-access hold stayed active: no SSH, servo
access or motion. The lower-surface curriculum remains unstarted. No completed
comparison was repeated and no failed run was extended.

Diagnostic budget:2026-12-10 17:29:50 to17:59:50 PST,30min including local code,
tests and analysis. Unique artifacts: runs/v31-sac-diagnostics-20261210/.
All diagnostic jobs stopped within that budget; no overnight job was started.

## Initialization and replay findings

Reference is the preserved V3.1 BC16k model, SHA256
b63ce06066423e4c92586f012d051e82e3c3eb4024949c3c5a0eaba83cf04591.
Every RL alternative starts independently from the SAME saved zero-update
comparison checkpoint: exact BC actor including log_std, same fresh seeded128x128
critics/target/Adam/entropy initial states, same4460 freshly generated nominal
expert transitions, same6859-row teacher-label corpus/lambda3 imitation penalty,
same environment snapshot and Python/NumPy/Torch RNG. Contract/layout/fixed
normalization and physical success are unchanged. No privileged actor inputs.

The previously completed1000-update run retains ALL4460 demonstration transitions:
observations,next observations,actions,rewards,done masks match the initial prefix
exactly. Capacity50000, final size5460; demos remain81.685% of replay. Eviction or
loss of demonstrations is ruled out for this run. Coverage is still narrow:
20 nominal episodes provide only223 unique initial demonstration observations.
Corrective BC labels are retained for actor imitation, not silently converted into
critic replay/reward transitions. Replay and supervised-corpus retention are
different mechanisms.

## Actor step, entropy, exploration and gradient audit

Common fixed512-state probe set from the original BC corpus:

| Quantity | Initial BC | Saved RL1000 |
|---|---|---|
|Actor/critic/entropy Adam LR|3e-4 each|3e-4 each|
|Alpha|0.010000|0.010994|
|Mean pre-tanh sigma X,Y,Z,gripper|.0498,.0498,.0498,.0498|.3396,.2618,.3568,1.0809|
|Deterministic action RMSE from BC X,Y,Z,gripper|0,0,0,0|.0477,.0334,.1083,.1038|
|Fraction abs(action)>.98 X,Y,Z,gripper|.0039,0,.1172,.9395|.0039,0,.0039,.3066|

Pre-tanh sigma is NOT applied-action sigma.16 stochastic samples/state estimate
applied action std changing from[.0484,.0489,.0409,.00134] to
[.2965,.2398,.2647,.2504]. These sample estimates have Monte Carlo variation.
At4mm/action, initial X/Y sample std already corresponds to~0.2mm commanded
increments; after1000 it is~1mm. Gripper is initially heavily saturated.

A disposable one-update clone shifts deterministic actions by RMSE
[.0389,.0144,.0999,.0209], while sigma rises only to~.05057. Therefore large later
exploration growth cannot by itself explain the first-update deterministic
regression. Fresh Adam state and successful-but-imperfect BC fitting also matter.

First actor-update gradient diagnostics after that step's critic update:
Q term norm.1292, entropy term.2357, cosine(Q,entropy)=-.0896. A fixed128-row
teacher imitation probe has norm.7735, but this is NOT necessarily the random
minibatch used by the actual imitation hook. Do not infer a precise total
gradient decomposition or single dominant cause from those unequal batches.
The entropy term is substantial; the critic term is not a validated improvement
direction. Dataset-label imitation is not the same as anchoring the successful
frozen BC distribution.

Review found a generic RNG-reset ordering pitfall when loading an audit model
after restoring initial RNG. Added isolated audit loading and a regression test;
recomputed the single-update probe immediately after restoring saved initial RNG.
Gradient norms and common-probe deterministic action drift agreed exactly in
this run. Original audit retained; corrected probe and verification.json record
the check. Each alternative independently restored initial state and was
unaffected. No full comparison was rerun.

## Critic accuracy: physical-return discrepancy and proper soft-return check

Cold twins predict near0 on successful expert/BC trajectories, while mean
discounted physical return along them is3.35/3.18. After1000, twins still predict
about-.1 on those logged actions, and about+.38 on the failed learner trajectory
whose mean discounted physical return is-.875. Those are diagnostic discrepancies,
NOT unbiased soft-Q calibration errors: SAC evaluates stochastic maximum-entropy
continuations, not the deterministic recorded policy or physical reward alone.

To check the right quantity, sampled4 common stochastic continuations per model
from exact frozen-BC states at steps0,70,190. First action is fixed to the logged
BC action. The estimator is sum(gamma^t*r_t) minus FUTURE-only alpha*logpi terms,
gamma.99; no entropy term on the fixed initial action. Seeds75000..75003.

| Model/state | Predicted Q1,Q2 | Soft Monte Carlo mean (SD),4 samples |
|---|---|---|
|Initial/step0|-.097,.039|-24.29(2.43)|
|Initial/step70|-.057,.076|-20.08(4.63)|
|Initial/step190|-.066,.179|-18.87(4.31)|
|Saved1000/step0|-.067,-.041|-1.68(.31)|
|Saved1000/step70|-.322,-.317|-2.50(.17)|
|Saved1000/step190|-.541,-.544|3.62(.40)|

These small noisy estimates support significant calibration problems, including
late-state pessimism, not uniform optimism. The last row is conditional recovery
from a BC-provided late state, NOT successful full RL pickup. No robustness claim
is based on4 samples. Soft TD RMSE fell from[.606,.657] to[.423,.426] in the saved
run despite worse pickup; self-consistency is not the same as useful calibration.

## One-factor alternatives: actual counts and stopping

Same3 identical nominal resets and12 inspected +/-0.01rad joint-start development
cases. They are NOT fresh tests. Every row changes one declared factor from the
original initialization; other settings above remain unchanged. Original saved
1000-update comparison supplies the historical reference, not a rerun control.

| Alternative | Actor updates checked | Last nominal | Last perturbed | Decision |
|---|---:|---:|---:|---|
|Original frozen BC|0|3/3|2/12|Keep selected|
|1000 critic-only warm-up updates|1|0/3|1/12|Reject/stop|
|Actor LR3e-5; critic/entropy LR unchanged|1,10|0/3 at10|1/12|Reject/stop; at1 nominal3/3|
|Add frozen-BC Gaussian KL beta1|1|0/3|0/12|Reject/stop|
|Initial auto-alpha.001 instead of.01|1|0/3|2/12|Reject/stop|

Warm-up updates only online/target critics, actor and alpha hashes unchanged;
RNG consumption is isolated so subsequent rollout streams match. Its one-step
soft TD RMSE drops to[.471,.472], but warm-up is not established to have made
critics adequately calibrated. Failure of this warm-up does not rule out cold
critics as a contributing cause.

KL anchor is KL(current pre-tanh Gaussian||frozen BC Gaussian), mean over batch
and4 action dimensions, deterministic corpus minibatches, beta1, added to the
existing teacher lambda3 penalty. Its gradient is ZERO exactly at the reference,
so it cannot constrain the first step. This rejected test does not show every
BC anchoring/trust-region method is ineffective.

Lowering alpha did not meaningfully reduce the first sigma step: Adam can
normalize scalar gradient magnitude at fresh initialization. Smaller actor LR
delayed failure but did not produce perturbed-start improvement. No alternative
was silently continued after nominal loss without a perturbed gain. Only13
candidate actor updates total, plus separate disposable one-step inspections.
All per-axis errors, approach/descent TCP errors and trajectories are retained.
Selection never uses reward or average regression loss alone.

## Frozen-actor exploration and feedback sensitivity

With NO actor-mean/RL updates, fixed initial world and8 paired action-noise seeds:
original sigma0.0498 gives0/8 pickups; sigma0.00498 gives2/8; sigma0.000498 gives
1/8. These are stochastic-inference diagnostics, not8 new scenes or fresh tests.
Lower noise is not a monotonic cure. Deterministic3/3 reproduction is fragile.

At frozen BC trajectory states, +/-0.1mm changes ONLY to software target reveal
partial wrong-sign feedback: at step10, d(a_Z)/d(target_Z)=+114/m versus expert
-250/m; at step80,+323/m versus expert-250/m. The partial command-integrator
Jacobian has amplification modes>1 at inspected states. Physical q/qvel and
commanded joint setpoints are held fixed for these probes. This is NOT a full
robot/policy closed-loop stability proof, but it identifies a specific poor
corrective response in an already noise-sensitive BC reference.

## Separate corrective BC work, not RL improvement

Collected frozen-BC trajectories for its10 failed perturbed-start development
cases, snapshots at steps0,20,70. Expert recovery succeeded22/30 times. Only those
22 full successful continuations entered data:4416 new labeled transitions plus
original6859 =11275. Eight failed continuations were retained but excluded.
These are actual learner-visited states, not nominal-demo repeats.

Separate fresh BC Adam1e-4,1000 supervised updates, no critic/RL update:0/3 nominal,
1/12 perturbed. Rejected. Exact executed source is retained; an audit noted that
loading the BC archive reset its pre-batch RNG after an earlier seed request.
The source-loaded RNG was reconstructed and saved with an initialization note;
future helper seeds after load. No historical result was relabeled or rerun.

Screened five PREDECLARED independent BC parameter steps toward that rejected
fit:theta=original+fraction*(corrective-original), with fractions
.01,.025,.05,.10,.25. These are single neural networks, not hybrid action blends.
Counts respectively:(3/3,2/12),(0/3,0/12),(0/3,1/12),(0/3,0/12),(0/3,1/12).
The1% step swaps one perturbed success for another; it does not improve the total
and worsens some trajectory errors. Original BC stays selected on ties. No new
BC candidate is promoted and no BC result is called RL improvement.

## Concrete next decision

STOP SAC here. Keep original BC selected and all alternatives rejected. The skill
is not stable enough for the lower-surface curriculum or another long RL run.

Next experiment should be BC-only and feedback-focused, maximum10min, with the
22 verified recovery trajectories already collected. Add paired small command-
target perturbations around those visited states, clearly labeled as simulated
counterfactual data, and require expert recovery before admitting labels. Train
the corrective target-response direction, not merely more copies of trajectories.
Use rollout-constrained/function-space step acceptance, preserving3/3 nominal
and the existing successful development cases; require a NEW perturbed success
before considering promotion. Reject/rollback losses immediately. Do not just
increase loss weights, actor steps or runtime.

If such a BC candidate improves development counts, freeze it and evaluate a
predeclared fresh start set before any robustness claim or new actor-training
RL comparison. The current inspected/trained probes cannot supply that claim.
This next experiment is proposed, not launched. No original stack/task redesign,
new privileged actor input, geometry change, hardware access or further job is
authorized by this report.

Artifacts include saved-run-audit.json, soft-MC-calibration.json,
first-update-corrected-RNG/, per-candidate settings/checkpoints/evaluations,
separate-BC-corrections/ recovery snapshots/data, BC-step-size-screen/,
frozen-actor-exploration.json, local-command-feedback.json and diagnostic figures.
77 local tests pass, including actor-only LR isolation, KL identity, return
discounting, rejection gates and RNG-safe audit loading. Original BC SHA verified.
