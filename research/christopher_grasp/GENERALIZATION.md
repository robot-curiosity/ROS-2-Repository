# Separate generalization evaluation

**DISABLED FOR REWARD AUDIT.** The queued observer was stopped and
`runs/overnight/REWARD_AUDIT_HOLD` blocks automatic/manual generalization.
The preparation below is preserved for later review, not an active queued job.
Do not broaden while the objective/hold audit is unresolved.

The live training job keeps its original distribution: object center uniform
X=[0.246,0.254) m and Y=[-0.004,0.004) m, an 8 mm square. This preparation does
not change the trainer, rewards, replay, deadline, checkpoint selection or hardware
status. Simulator-only; no robot transport is available.

After the existing run and its original final test finish, the separate observer
evaluates the **same frozen checkpoint** recorded in the original final results.
No checkpoint is selected or tuned from generalization outcomes. Final original
seeds 20000-20099 are never used by this evaluator.

Offsets are relative to nominal object center [0.25,0] m. Uniform area sampling
uses square annuli, so easier inner positions cannot inflate wider-band scores:

| Band | max(abs(dx),abs(dy)) | Outer X / Y bounds | Seeds | Candidates |
|---|---|---|---|---:|
| +/-1 cm | (0.4,1] cm | X=[0.24,0.26], Y=[-0.01,0.01] m | 70000-70099 | 100 |
| +/-2 cm | (1,2] cm | X=[0.23,0.27], Y=[-0.02,0.02] m | 71000-71099 | 100 |
| +/-4 cm | (2,4] cm | X=[0.21,0.29], Y=[-0.04,0.04] m | 72000-72099 | 100 |

These are per-axis offsets; diagonal corners have larger Euclidean distance.
No orientation, size, mass, friction or noise randomization is added. Arm initial
IK target remains [0.25,0,0.10] m, with initial gripper 0.8 rad; moving the object
does not recenter the robot's initial pose. Success is the unchanged physical
contact lift/continuous-hold criterion.

## Reachability evidence and exclusions

Preparation ran eight procedural contact-pickup boundary probes at each outer
radius, using independent seeds 80000-80023 (zero position jitter):

- +/-1 cm: 8/8 successful physical pickups.
- +/-2 cm: 8/8 successful physical pickups.
- +/-4 cm: 5/8 successful. Failed offsets in meters were [0,-0.04],
  [+0.04,-0.04] and [+0.04,+0.04], all contact without lift.

Those failures do not prove kinematic unreachability. They show the existing
scene/controller has not demonstrated pickup there. No claim is made that the
whole outer square is verified. Before each sampled learned-policy test, run a
full procedural physical pickup at that **exact** position. Only passing samples
enter the matched procedural/random/learned comparison. Count and preserve every
failed procedural probe separately, with position and failure type.

This screening conditions the reported rates and makes the eligible procedural
baseline 100% by construction. It does not establish performance over the full
annulus, nor does it prove excluded positions impossible. Report eligible counts,
candidate counts, exclusions, returns, failures and actual matched episode counts.
Do not silently replace failed candidates until a preferred count is achieved.

## Commands and outputs

Prepared plan and raw boundary probes: `runs/generalization-plan/plan.json`.

```powershell
# Already prepared; use a NEW output directory to repeat preparation:
.venv/Scripts/python.exe -m so101_rl.generalization --prepare --out runs/new-plan
# Observer waits without controlling/restarting the trainer:
.venv/Scripts/python.exe -u generalize_after.py
# Manual evaluation refuses until original run and all 100-per-policy final tests finish:
.venv/Scripts/python.exe -m so101_rl.generalization --run runs/overnight --plan runs/generalization-plan/plan.json --out runs/new-generalization-results
```

The observer state is in `runs/generalization-plan/observer.json`. Its logs are
`observer.out.log` / `observer.err.log`. No training process is launched or resumed.
The separate evaluator has a 30-minute budget and the original 10 PM Pacific
absolute ceiling. It runs only after the original supervisor exits successfully.
Failure/incomplete original testing blocks it. Output is
`runs/overnight-generalization/results.json` and `REPORT.md`, separate from
`runs/overnight/final_evaluation` and its original 8 mm-square scores.

## Recommendation after evaluation

The report recommends whether a *future separate run* should resume from the
frozen checkpoint into a broader-position curriculum. It never starts that run.
If original fresh-test pickup is below 80%, stabilize that task first. Fewer than
50 matched samples per offset band is insufficient coverage for stage selection.
If original pickup is reliable but +/-1 cm drops by more than 20 percentage points,
recommend starting a future curriculum there, retaining original-task replay,
adding demonstrations across verified positions, and using new training,
validation and held-out seeds. Wider bands guide later stages.

Validation already exposed a reward-alignment concern: at 350k, 0/10 pickups
earned mean return 85.85, above successful checkpoints. Audit reward and continuous
holding behavior before resuming any broader curriculum; preserve the current
run unchanged. Narrow successes and a limited screened offset test do not establish
broad grasping ability or sim-to-real transfer.
