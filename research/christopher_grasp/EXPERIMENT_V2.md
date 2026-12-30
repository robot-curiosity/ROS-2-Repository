# SO101 pickup V2: potential reward and absorbing finite-horizon completion

Objective ID: `so101-pickup-v2.0-potential-terminal`. Implementation is isolated
under `so101_rl_v2/`. Original V1 env.py/success.py, checkpoints, replay and audit
remain unchanged. The original job is checkpoint-paused, not silently resumed.
Generalization/curriculum and reserved final tests remain on audit hold.

## Confirmed V1 findings

See `runs/reward-audit/REPORT.md`. Frozen 300k/350k/375k policies on the same
validation seeds reproduced 10/10, 0/10, 0/10 pickups. Higher-return failure is
real, including discounted return: repeatable contact/lift income favors avoiding
successful termination. The hold timer itself correctly counts simulated seconds
and resets at every invalid sample. A separate latent caller bug can erase a
mid-action completion; no such event occurred in the 30 audited episodes.

## Versioned changes

- Remove recurring positive contact/lift/proximity income. Use nonnegative
  bounded potential Phi = 0.5*exp(-30*distance) + 0.25*bilateral_contact +
  clip(lift/0.03,0,1)*bilateral_contact*unsupported +
  0.25*clip(continuous_hold/0.5,0,1). Phi is in [0,2].
- Shaping reward is gamma*Phi(next)-Phi(previous), with gamma=0.99 matching SAC.
  All terminal potentials are zero. Discounted shaping telescopes to -Phi(initial)
  for complete episodes, independent of hover/drop/relift trajectory.
- Reward adds a one-time 10 for pickup and costs 0.1 per simulated second.
  A terminal failure costs 2 plus the remaining episode time cost, so early
  dropping cannot avoid the full six-second failure time cost. Completed failed
  episodes cannot generate positive undiscounted return through shaping loops.
- End physics immediately at the first valid 0.5 s success sample, rather than
  overwriting success during the rest of the 20 ms action. Terminal action can
  be shorter; time cost uses its actual simulated duration.
- Reject step calls after terminal states. Treat the six-second finite horizon
  as an absorbing failure, not a continuing-MDP truncation bootstrap. This
  terminal/reward semantic change is explicitly part of the V2 objective.
- Physical success remains >=3 cm lift, bilateral physical finger contact,
  no environmental support, continuous >=0.5 s. Same model, object distribution,
  masses, contact settings, observations and action interface. No broadening.

## Replay and checkpoint isolation

V2 builds a new SAC model and fresh replay. Procedural demonstrations are run
again under V2 so stored rewards/terminal flags match V2. No V1 model or replay
is loaded by the smoke command. An intentional future actor-only warm start
would require explicit documentation; old critics and reward replay are not
valid new-objective training data.

Each V2 checkpoint includes objective.json before the checkpoint directory and
latest pointer are published. It records objective parameters and additional
reward state. restore_v2 rejects missing/wrong objective IDs, parameter mismatch
and task mismatch (including horizon, timestep/frame_skip) BEFORE deserializing
model/replay. Numerical reward-state restoration and continued learning are tested.

The first V2 smoke attempt exposed a checkpoint metadata filename collision.
It is preserved under `runs/reward-v2-smoke`; the variable collision was fixed,
with a failing-then-passing multiple-generation regression test. The rerun uses
a separate directory and does not overwrite either V1 or the failed attempt.

## Reproducible checks

```powershell
.venv/Scripts/python.exe -m pytest -q
# Always choose a new directory; never point this at the held original run:
.venv/Scripts/python.exe -m so101_rl_v2.smoke --run runs/new-v2-smoke
```

The smoke command runs environment checks, fresh demonstration initialization,
1000 SAC updates, a saved-policy validation on existing seeds 10000-10009, and
checkpoint reload/resume. Its metadata records exact V2 source hashes. This is
a short mechanical/objective verification, not convergence or broader ability.
No eight-hour V2 run, broader curriculum, final-seed test or hardware deployment
is launched automatically.

Verified rerun `runs/reward-v2-smoke-02/results.json`: fresh empty replay plus
4459 newly rewarded V2 demonstration transitions; 1000 SAC updates changed actor
weights; saved-policy validation 9/10 on existing seeds10000-10009; checkpoint
resume continued to1010 steps. Wall time42.65s. This is demonstration-assisted
mechanical verification, not convergence, held-out performance or RL improvement.
