# Reward and success audit: confirmed bugs; V1 checkpoint-paused

Frozen checkpoints were re-evaluated on identical existing validation seeds 10000-10009, CPU deterministic prediction and original task settings. Reserved final seeds 20000-20099 were not used. Original physics/success/config/scene source hashes match launch commit 20871ed.

| Checkpoint | Pickups | Mean return | Discounted return (gamma .99) | Contact reward | Lift reward | Success bonus |
|---|---:|---:|---:|---:|---:|---:|
| 300k | 10/10 | 76.8751 | 20.8726 | 19.4300 | 43.6607 | 10.0 |
| 350k | 0/10 | 85.8512 | 21.0183 | 24.9700 | 56.7749 | 0.0 |
| 375k | 0/10 | 38.5346 | 11.1784 | 11.5100 | 25.5166 | 0.0 |

## Why failed episodes earn more

V1 adds, each 20 ms action, 0.1 for bilateral contact and up to 0.24 for unsupported lift, plus up to 0.02 proximity. These rewards do not require an unbroken half-second hold and continue to pay after every hold reset. Success gives 10 once, then ends the episode and removes the remaining income. A continuing contact/lift stream of 0.34 has an infinite-horizon discounted value of 34 at gamma=.99, above the terminal 10. The actual task is capped at 300 actions, so valid callers cannot accumulate literally forever; nevertheless, the finite-episode exploit is observed even in discounted returns.

For 350k, contact+lift contributes 81.7449 of the 85.8512 mean return, with no success bonus. The object is physically airborne; this is reward/objective misalignment, not evidence of teleportation or fake lift. Progress reward telescopes and is not the main source.

Representative 350k seed 10000 accumulated 4.818 simulated seconds of qualifying lift/contact, but its longest continuous hold was 0.414 s, with 26 resets. Every episode timed out. Relaxing the success definition would hide the problem.

## Success and timing checks

- Every physics-sample hold update was independently checked against lift >=0.03 m, no other support, positive-force bilateral contact, and dt=0.002 s. Invalid samples reset hold to zero. Tests verify 249 samples fail and 250 samples reach 0.5 s, including interruption/reset cases.
- Logged simulator time increments match 10 x 0.002 = 0.020 s per V1 action. All 30 audit episodes match original validation success counts and mean returns exactly.
- V1 training and evaluation use the same environment/task definitions; saved-policy evaluation uses the frozen weights. Their matching task is flawed in its reward, not mismatched between callers.
- A separate latent bug exists: V1 overwrites success each physics sample. A 0.5 s completion can be lost if contact breaks later in the same 20 ms action. None of these 30 episodes exhibited this (zero suppressed events); it does not explain their observed failures.
- Maintained training/evaluation callers reset immediately after termination/truncation. V1 does not itself reject postterminal step calls, so direct misuse could keep collecting bonuses. This was not observed in training; V2 adds a guard.

## Preservation and pause

All original checkpoints are retained. Full model/replay/RNG/simulator-state copies of 300k,350k,375k were hash-verified under frozen/. The 300k policy remains the best by validation pickup success (10/10); zero-pickup higher-return checkpoints are not selected.

After confirmation, STOP ended learning at a complete 1000-step boundary. The worker saved final-000462000-1796584903975037000 with 462000 steps / 461000 updates. Supervisor retries were disabled and worker/supervisor were stopped after the durable checkpoint, before automatic final testing. See paused_for_audit.json and pause_request.json. No final evaluation directory exists. Generalization observer is disabled and REWARD_AUDIT_HOLD blocks restart/broadening.

## Separate V2 objective

V2 uses bounded nonnegative potential Phi in [0,2] and gamma=.99 matching SAC: reward = gamma*Phi(next)-Phi(previous) - 0.1*dt + one-time success bonus 10. Terminal potential is zero. Failure additionally costs 2 plus the remaining episode time cost, so early dropping cannot escape the full 6 s failure time cost. No repeatable positive contact/lift income remains. For an unsuccessful episode, undiscounted shaping plus time/failure reward is nonpositive; discounted potential shaping telescopes to -Phi(initial), independent of hover/drop/relift path.

V2 ends physics at the first qualifying success sample, rejects posttermination stepping, and treats the finite 6 s timeout as absorbing (no timeout bootstrap). This terminal-semantic change is versioned. V1 replay is not relabeled or reused: V2 creates new replay and new demonstration rewards; its loader rejects missing/different objective markers or task configurations before deserializing replay.

A short V2 SAC smoke test is separate from the frozen V1 run and is not a convergence claim. No broader curriculum or hardware deployment is started.

## Trajectories

Full steps/reward components and 2 ms physics logs: evaluation/*-steps.jsonl and *-physics.jsonl. Representative videos: evaluation/300000-seed10000-success.mp4, 350000-seed10000-failed.mp4, 375000-seed10000-failed.mp4. Per-episode summaries and source hashes are in evaluation/results.json.

## Verified V2 smoke and plots

V2 smoke rerun completed in42.65s:4459 newly rewarded demonstration transitions,1000 SAC updates with actor changes,9/10 saved-policy existing-validation pickups, and successful resume to1010steps. No V1 model/replay loaded. This is not a convergence or held-out claim. V2 source version and exact objective/replay compatibility are documented in EXPERIMENT_V2.md.

Representative time plots: evaluation/reward-hold-audit.png. Human-readable component CSVs: evaluation/300000-seed10000.csv,350000-seed10000.csv,375000-seed10000.csv. The plot shows physically elevated objects and repeated hold resets while reward increases.

Audit hold also rejects reserved-seed evaluation before constructing an environment. Original final_evaluation remains absent.
