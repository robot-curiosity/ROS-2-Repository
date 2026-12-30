# Bounded V2 pickup experiment results

Source: `6dc92718355e9026709229dc1f597756b8139739`; objective `so101-pickup-v2.0-potential-terminal`.
Started 2026-12-08T23:53:39.699002-08:00. Deadline 2026-12-09T07:53:37.788486-08:00. Training steps 3,374,000, SAC updates 3,374,000; elapsed before final evaluation 7.585 hours.

Initial saved V2 policy, BEFORE SAC updates: 10/10 validation pickups. See initialization.json for actor, demonstrations, critics, optimizer and normalization provenance.

All final policies use the same corrected physical criterion: >=3 cm lift, continuous >=0.5 s bilateral positive-force finger contact, no environmental support. Same object reset seeds for every policy.

| Policy | Pickups / matched episodes | Mean return under V2 | Failures |
|---|---:|---:|---|
| procedural | 100/100 | 8.326031256090266 | {} |
| random | 0/100 | -2.7515380107236354 | {'timeout': 100} |
| v1_300k | 99/100 | 6.028950734911596 | {'timeout': 1} |
| initial_v2 | 100/100 | 8.55279422543863 | {} |
| trained_v2 | 100/100 | 8.938114795216322 | {} |

Returns in this table are all computed with V2. Historical V1 reward returns are not directly comparable and are not reused. V1_300k refers only to its frozen actor acting in the common V2 environment.

Paired trained-vs-initial outcomes: {'trained_only_success': 0, 'initial_only_success': 0}. Equal or worse counts do not establish improvement from V2 SAC updates.

Final selection used the historical V1 300k comparison and the initial and selected 50k V2 actors. Checkpoint paths are omitted.

Task distribution: object center X uniform [0.246,0.254) m and Y uniform [-0.004,0.004) m: an 8 mm x 8 mm square. Fixed 24 mm cube, 25 g, axis-aligned reset; no mass/shape/friction/noise/domain randomization. This establishes only narrow in-distribution simulation performance. No broad grasping or sim-to-real claim.

Full rows, reward components, initial object positions, checkpoint paths and video/trace paths are in final_evaluation/results.json. Raw unmatched/incomplete episodes are excluded from matched counts. Hardware deployment and broader curriculum stayed disabled.