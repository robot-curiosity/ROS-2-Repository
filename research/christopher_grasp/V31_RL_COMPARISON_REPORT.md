# Completed V3.1 BC versus RL comparison

Verified on resume2026-12-10. HANDOFF previously omitted this completed milestone.
The actual comparison already ran2026-12-09 in its unique directory
runs/v31-rl-comparison-20261209/. No comparison process is active. It was not
duplicated, extended or restarted from an expired deadline on resume.
Hardware-access hold stayed active: no SSH, servo access or physical motion.

## Budget, initialization and preservation

The comparison had an explicit absolute deadline2026-12-09 23:23:19 PST and
maximum5000 SAC steps/900s. It started23:11:24 PST, stopped after70.90s at1000
steps/1000 updates on pickup regression, before either ceiling. No automatic
extension/restart followed. Global PID/creation-time lock prevents duplicate jobs;
the lock was released and status.json records complete/pickup_regression.

Preserved baseline:
runs/v31-controller-repair-20261209/checkpoints/bc-016000/model.zip

SHA256:
b63ce06066423e4c92586f012d051e82e3c3eb4024949c3c5a0eaba83cf04591

Every file in that BC checkpoint was copied to comparison/frozen-bc/ and hashed.
Source and copy hashes still match, including model, contract, BC optimizer,
supervised corpus, empty replay and RNG. Initial model remains selected by actual
pickup counts; the1k RL checkpoint is preserved separately, never replacing BC.

Reused exactly:
- Entire128x128 BC actor state_dict, including log_std.
- V3.1 fixed observation layout/normalization, unchanged29 sensor/controller
  inputs; no privileged object/contact/support/hold added.
- Compatible6859-row BC observation/action corpus for the existing lambda3
  actor imitation-MSE regularizer. This was demonstration-regularized SAC,
  not pure unregularized SAC.

Fresh: random online/target critics (seed20261211), actor/critic Adam3e-4 and
entropy optimizer, auto-alpha0.01. BC optimizer and critic weights were not
inherited. Replay started empty, then20 new procedural rollouts supplied4460
current-contract transitions and corrected rewards. No old replay loaded or BC
label arrays reinterpreted as replay transitions/rewards. initialization.json
records hashes and exact settings. Resume verification confirms zero-update actor
parameters equal BC and fresh critic hash equals the recorded initialization.

Before training, zero-update actions matched frozen BC exactly on every case.
Critics/optimizers had zero updates. Evaluation RNG was isolated from training.

## Matched development outcomes

Cases:3 identical nominal resets and12 previously inspected one-joint start
offsets+/-0.01rad, with fixed cubeXY(.25,0),24mm/25g, no object jitter or other
domain randomization. These are development cases, NOT fresh tests. Nominal
repeats measure reproducibility, not independent success probability.
Success unchanged:>=3cm lift,>=0.5s continuous bilateral positive finger force,
no environmental support. Same expert references/reset options for every actor.

| Policy | Nominal pickups | Perturbed-start pickups |
|---|---:|---:|
|Frozen BC|3/3|2/12|
|Copied actor, zero updates|3/3|2/12|
|RL1000 updates|0/3|0/12|

Paired outcomes: nominal BC-only3/RL-only0; perturbed BC-only2/RL-only0.
No2k-5k checkpoint was attempted because the first intermediate evaluation
regressed in both groups. No final-test seeds were used. best.json retains
checkpoints/initial-zero-updates, whose actor is exactly the frozen BC actor.

## Trajectory errors and failure characterization

Mean of each episode's peak TCP deviation from its matching expert, millimeters:

| Actor/cases | Approach peak | Descent peak |
|---|---:|---:|
|BC nominal|16.34|17.99|
|RL1000 nominal|35.42|71.01|
|BC perturbed|38.42|58.90|
|RL1000 perturbed|35.07|68.76|

The nominal first5mm divergence moved from0.24s (BC) to0.06s (RL1000).
All15 RL failures first crossed the5mm trajectory threshold during approach.
BC's10 perturbed failures first diverged during approach9/descent1. Raw JSON's
legacy failure_stages key means FIRST TRAJECTORY DIVERGENCE, not a proven causal
physical failure phase. All RL episodes terminated by timeout, with no pickup.
Per-case/per-axis errors and complete pre/post action/control/physics traces are
preserved; trajectory error alone does not override actual pickup counts.

No objective_violation.json was produced. This establishes observed learning
regression, not a newly confirmed reward exploit or a proven instability cause.
Do not redesign/extend this stack solely to hide the regression.

## Artifacts and next work

In comparison directory: results.json, initialization.json, evaluations.json,
manifest.json, best.json, all expert/BC/zero/1k case traces, frozen-bc/, initial
and1k checkpoints with replay/RNG/environment snapshots, exact executed source.
Videos preserved-bc-pickup.mp4 and rl-1000-regression.mp4 were generated on resume
from saved actors; both match original recorded TCP trajectories exactly.
Plot bc-vs-rl-trajectory.png compares them. resume-verification-20261210.json
records integrity checks. Evaluation-reporting edge fixed with regression test:
deadline-interrupted cases are now retained unscored, not counted as failures.
This completed run had no interrupted evaluations, so its counts are unaffected.
Full local suite72 passed.

Prioritize verified expert recovery/corrective demonstrations from failed
start-pose BC rollouts before another RL comparison. Preserve BC and all current
RL evidence. No new overnight job or duplicate comparison is running. Eventual
lower-surface reaching is recorded separately in LOWER_SURFACE_CURRICULUM.md;
neither scene nor task was changed during this comparison.
