# V3 BC diagnosis: Cartesian rollout drift before grasping

Hardware-access hold remained active. All work was local; zero RL updates,
hardware accesses or final-test seeds. Existing V1/V2/V3 artifacts were preserved.
Diagnostic artifacts: runs/v3-bc-diagnostic-20261209-02/. The initial incomplete
diagnostic directory is also preserved; its checker used float32 gripper arithmetic
against the controller's float64 computation. The checker was corrected; no
environment/controller behavior was changed and no fitting ran in that attempt.

## Expert and action recording pass

The procedural expert succeeds in the exact unchanged PickupEnvV3, seed10000,
zero object-position jitter and original controller settings. It terminates after
223 actions/4.442 simulated seconds, lift76.72mm and continuous hold0.500s.

Saved expert-recording.npz contains224 observations and223 actions. Resetting the
same environment and replaying the loaded actions reproduces pickup with ZERO
observation difference at every step. All observations include joint state, so
joint-state differences are also zero. This is exact fixed-reset replay, not a
generalization or learned-policy result.

The original saved BC demonstration arrays equal20 copies of this single episode:
max observation difference0, max action difference0. There are223 unique
observations, not20 independently different trajectories. No shifted action label,
different initial pose or controller setting explains the failure.

## Alignment audit

capture() asserts these boundaries on every expert/replay/BC step:
- Pre-action observation phase=step/300; reset previous action=zero; next observation
  previous action is the current applied clipped action.
- Observation joint angles equal pre-step q; velocity is (q_next-q)/actual physics
  elapsed seconds. Ordinarily20ms; last successful expert action is2ms, correctly
  reflected in the velocity estimate and log. Episode clock starts after settling.
- Raw action has four finite normalized values in[-1,1]; accumulated XYZ command
  changes by4mm times action then workspace clipping. Gripper command is
  -0.15+(float(a3)+1)*0.525rad; q rad, velocity rad/s, Cartesian values meters.
- Deterministic inference gives identical repeated predictions for each observation.
- Reset, observations and action labels exactly match original recorded data.

No recording/alignment/normalization/clipping bug was found. Full records include
pre-step simulation timestamps, observation, action, oracle action on that state,
accumulated target, actuator command, q/TCP/object pose, and post-step reward/info.
Object/contact data is diagnostic/evaluation-only, not passed to the actor.

## First meaningful divergence

Thresholds chosen before comparison: normalized action disagreement>0.1, or
Cartesian-command/TCP error>5mm, or jaw-angle error>0.1rad. State errors refer to
PRE-action snapshots; step7 is0.14s, before the eighth action. Action differences
on diverging trajectories are not teacher-forced regression errors.

| Event | Phase/time | Evidence |
|---|---|---|
| First action disagreement>0.1 | approach,0.08s/step4 | BC Z=-0.00364 vs expert=-0.12694; difference+0.12330. TCP error only0.249mm then. |
| First trajectory threshold | approach,0.14s/step7 | TCP error5.452mm, accumulated-command error4.905mm. Z action BC~+1 vs expert0 on reference trajectory. |
| Next step | approach,0.16s/step8 | Z-command error8.901mm, TCP Z error9.139mm. BC Z=+1 while oracle queried on BC's own state requires-1. |
| Closure begins |1.80s/step90 | TCP Z is49.0mm too high; BC gripper action~+0.988 vs expert-1. Initial failure already happened during approach. |

On recorded expert states, original BC action MSE=0.00603062, per-channel RMSE
[0.04993,0.00957,0.09049,0.11554], worst absolute error1.648. That average loss
does NOT mean every critical prediction is accurate. At step7 teacher-forced
Z error is only-0.0142; on the BC rollout the Z error versus the oracle on BC's
own state is almost+2.0. Small early errors move the policy off its demonstrations,
then wrong corrections accumulate in the Cartesian command.

See expert-vs-bc.png and first-approach-errors.png; original-comparison.json has
every step. original-bc.json and expert.json retain both pre/post states.

## Component interventions isolate the immediate episode failure

Two diagnostic hybrids use the same frozen original BC model:

| Intervention | Outcome |
|---|---|
| Replay recorded expert XYZ; retain BC gripper prediction | pickup,223 actions,76.70mm lift,0.500s hold |
| Retain BC XYZ; substitute recorded expert gripper | timeout,300 actions,no qualifying hold |

This supports Cartesian actions/trajectory as the primary immediate failure in
this episode. Correcting gripper closure alone does not repair it. These are
oracle mixtures, NOT learned BC successes or a deployable policy. After the
recorded episode end, a substituted component holds its last recorded value.
Data is in hybrid-expert-XYZ.json, hybrid-expert-gripper.json, hybrid-summary.json.

## Hidden controller state is real, but its sole causality is unproven

Counterexample: change only accumulated target X by+8mm while holding all actor
inputs identical. Expert X action changes+0.14232 ->-1.0. V3 observations do not
distinguish those states. Current five arm actuator setpoints are also absent;
actual joint positions differ from these lagging/rate-limited command values.
Previous action alone cannot reconstruct accumulated target or actuator history.

Gripper command is different: its current absolute value is already derivable
from previous_action[3] through the known affine map; adding it is redundant under
this controller. It must still be initialized/adopted consistently on hardware.

The injected target counterexample proves structural observation aliasing. It
does NOT prove that the same alias occurs naturally on the one expert trajectory,
or that missing state is the sole cause of this failed BC rollout. The observed
failure chain is action approximation error -> Cartesian command/trajectory drift
-> out-of-demonstration-state actions -> missed grasp. Missing command state is a
confirmed design gap that makes reliable corrective behavior underspecified.

## Bounded single-demonstration BC attempt

Warm-started a separate copy of the preserved original BC model, fitting only
the223 recorded successful observation/action pairs; no new scenes, no replay
reward updates, no SAC. Fresh Adam0.001, full-batch deterministic action MSE,
maximum20,000 extra BC updates/120s fitting budget. Actual whole diagnostic took
38.51s. The original BC ZIP hash remained unchanged.

| Extra BC updates | Training MSE | Fixed-reset rollout |
|---:|---:|---|
|1000|0.00317509|timeout|
|5000|0.00556672|timeout|
|10000|0.00540601|timeout|
|20000|0.00499010|timeout|

Models and full trajectories are preserved per milestone. This procedure did not
reproduce even one pickup. Loss was not uniformly reduced and worst-case critical
errors remain relevant; this does not prove memorization is impossible or that
another optimizer/data representation cannot work. No claim of a successful BC
baseline is made. No further RL was launched.

## Next corrective experiment

Before more RL, use a separately versioned contract including the current
accumulated Cartesian command and five arm actuator setpoints, sourced from
software state, preserving existing checkpoints. Do not add simulator contacts.
Then test closed-loop BC with corrective/off-trajectory examples collected only
in simulation (e.g. expert labeling BC rollout states), or compare an absolute-
waypoint BC head with explicit command feedback to avoid unchecked integration
of increment error. Merely repeating the same trajectory or extending RL is not
supported by this diagnosis. Re-establish single-demo pickup before a larger run.

Reproduction: python -m so101_rl_v3.diagnostics --run runs/NEW-UNIQUE-DIRECTORY
--bc-seconds 120. Existing directories are never overwritten. Regression suite:
61 passed; focused review found no blocking metric/alignment defect and required
the causal qualifications above. Hardware hold stays in effect.
