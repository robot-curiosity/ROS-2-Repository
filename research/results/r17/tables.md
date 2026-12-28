TUNE, planner setting (first 2 TUNE seeds, 24 episodes each, sonar memory 0):

| planner | setting | values tried: items/min | chosen |
|---|---|---|---|
| potfield | k_rep | k_rep=0.004: 0.75, k_rep=0.016: 0.76 | k_rep=0.016 |
| vfh | enlarge | enlarge=0.4: 0.69, enlarge=0.55: 0.83 | enlarge=0.55 |
| dwa | w_clear | w_clear=0.5: 0.77, w_clear=2.0: 0.79 | w_clear=2 |
| pursuit | brake | brake=0.25: 0.58, brake=0.6: 0.61 | brake=0.6 |
| mppi | lam | lam=0.5: 0.65, lam=2.0: 0.62 | lam=0.5 |

TUNE, sonar memory (chosen setting, 2 TUNE seeds):

| planner | memory s: items/min | chosen memory s |
|---|---|---|
| filter | 0.0: 0.60, 2.0: 0.68 | 2 |
| potfield | 0.0: 0.76, 2.0: 0.93 | 2 |
| vfh | 0.0: 0.83, 2.0: 0.89 | 2 |
| dwa | 0.0: 0.79, 2.0: 0.76 | 0 |
| pursuit | 0.0: 0.61, 2.0: 0.62 | 2 |
| mppi | 0.0: 0.65, 2.0: 0.60 | 0 |

TEST (10 TEST seeds, 120 episodes per method, run once; collisions, near miss and distance are means per episode):

| method | items/min (95%) | collected | collisions | near miss | distance m | coverage |
|---|---|---|---|---|---|---|
| dev_baseline (dev rules) | 0.61 (0.54-0.68) | 732/1631 = 0.449 | 17.7 | 6.8 | 35 | 0.72 |
| filter,mem=2 | 0.66 (0.59-0.73) | 791/1631 = 0.485 | 9.8 | 4.6 | 43 | 0.75 |
| potfield,k_rep=0.016,mem=2 | 0.85 (0.77-0.93) | 1019/1631 = 0.625 | 1.6 | 1.4 | 41 | 0.87 |
| vfh,enlarge=0.55,mem=2 | 0.84 (0.76-0.93) | 1013/1631 = 0.621 | 3.1 | 0.9 | 39 | 0.83 |
| dwa,w_clear=2 | 0.71 (0.64-0.78) | 852/1631 = 0.522 | 5.7 | 2.5 | 44 | 0.81 |
| pursuit,brake=0.6,mem=2 | 0.63 (0.55-0.70) | 752/1631 = 0.461 | 8.5 | 4.1 | 37 | 0.73 |
| mppi,lam=0.5 | 0.61 (0.54-0.68) | 732/1631 = 0.449 | 5.8 | 3.6 | 35 | 0.71 |

Paired difference against dev_baseline (dev rules) (same world and seed; mean over episodes, 95%):

| method | items/min | collisions per episode | better / equal / worse (items/min) |
|---|---|---|---|
| filter,mem=2 | +0.05 (-0.01 to +0.11) | -7.8 (-12.2 to -3.4) | 0.43 / 0.21 / 0.36 |
| potfield,k_rep=0.016,mem=2 | +0.24 (+0.17 to +0.31) | -16.0 (-20.2 to -11.9) | 0.62 / 0.17 / 0.22 |
| vfh,enlarge=0.55,mem=2 | +0.23 (+0.16 to +0.31) | -14.5 (-18.7 to -10.4) | 0.58 / 0.16 / 0.26 |
| dwa,w_clear=2 | +0.10 (+0.03 to +0.17) | -12.0 (-16.2 to -7.8) | 0.47 / 0.25 / 0.28 |
| pursuit,brake=0.6,mem=2 | +0.02 (-0.05 to +0.08) | -9.2 (-13.8 to -4.6) | 0.38 / 0.21 / 0.41 |
| mppi,lam=0.5 | +0.00 (-0.06 to +0.06) | -11.8 (-16.0 to -7.7) | 0.37 / 0.21 / 0.42 |

Paired difference against filter,mem=2 (same world and seed; mean over episodes, 95%):

| method | items/min | collisions per episode | better / equal / worse (items/min) |
|---|---|---|---|
| dev_baseline (dev rules) | -0.05 (-0.11 to +0.01) | +7.8 (+3.4 to +12.2) | 0.36 / 0.21 / 0.43 |
| potfield,k_rep=0.016,mem=2 | +0.19 (+0.13 to +0.25) | -8.2 (-10.5 to -5.9) | 0.52 / 0.36 / 0.12 |
| vfh,enlarge=0.55,mem=2 | +0.19 (+0.12 to +0.25) | -6.7 (-9.3 to -4.1) | 0.47 / 0.38 / 0.15 |
| dwa,w_clear=2 | +0.05 (-0.00 to +0.10) | -4.1 (-6.2 to -2.0) | 0.33 / 0.43 / 0.25 |
| pursuit,brake=0.6,mem=2 | -0.03 (-0.08 to +0.02) | -1.4 (-4.2 to +1.5) | 0.25 / 0.42 / 0.33 |
| mppi,lam=0.5 | -0.05 (-0.10 to +0.01) | -4.0 (-6.5 to -1.5) | 0.25 / 0.38 / 0.37 |

Items per minute (mean, 95% over episodes) by layout:

| method | corridor | open_yard | walls_corners | yard_obstacles |
|---|---|---|---|---|
| dev_baseline (dev rules) | 0.52 (0.41-0.63) | 0.90 (0.76-1.05) | 0.45 (0.33-0.56) | 0.57 (0.44-0.70) |
| filter,mem=2 | 0.68 (0.55-0.81) | 0.88 (0.72-1.04) | 0.56 (0.43-0.70) | 0.51 (0.40-0.63) |
| potfield,k_rep=0.016,mem=2 | 0.95 (0.77-1.13) | 0.91 (0.74-1.07) | 0.87 (0.72-1.01) | 0.67 (0.54-0.80) |
| vfh,enlarge=0.55,mem=2 | 0.96 (0.78-1.14) | 0.91 (0.74-1.08) | 0.88 (0.74-1.02) | 0.63 (0.50-0.76) |
| dwa,w_clear=2 | 0.81 (0.66-0.96) | 0.88 (0.71-1.04) | 0.62 (0.50-0.74) | 0.54 (0.42-0.65) |
| pursuit,brake=0.6,mem=2 | 0.63 (0.48-0.78) | 0.88 (0.72-1.04) | 0.48 (0.35-0.60) | 0.52 (0.43-0.61) |
| mppi,lam=0.5 | 0.62 (0.49-0.75) | 0.90 (0.74-1.07) | 0.44 (0.32-0.55) | 0.48 (0.37-0.58) |

Collisions per episode by layout (mean):

| method | corridor | open_yard | walls_corners | yard_obstacles |
|---|---|---|---|---|
| dev_baseline (dev rules) | 12.0 | 0.0 | 21.7 | 36.9 |
| filter,mem=2 | 18.5 | 0.0 | 15.1 | 5.7 |
| potfield,k_rep=0.016,mem=2 | 3.6 | 0.0 | 0.5 | 2.4 |
| vfh,enlarge=0.55,mem=2 | 3.8 | 0.0 | 6.7 | 2.0 |
| dwa,w_clear=2 | 6.8 | 0.0 | 10.5 | 5.5 |
| pursuit,brake=0.6,mem=2 | 14.9 | 0.0 | 13.1 | 5.9 |
| mppi,lam=0.5 | 8.8 | 0.0 | 6.5 | 8.0 |

SLOWER SONAR CYCLE (settle gap 0.15 s instead of 0.06 s, first 5 TEST seeds, 60 episodes per method); the same methods at the normal gap on the same 5 seeds in brackets:

| method | items/min slow (95%) | at normal gap | collisions slow | at normal gap |
|---|---|---|---|---|
| dev_baseline (dev rules) | 0.69 (0.59-0.79) | 0.61 | 20.6 | 18.5 |
| filter,mem=2 | 0.73 (0.63-0.84) | 0.65 | 11.9 | 9.2 |
| potfield,k_rep=0.016,mem=2 | 0.80 (0.70-0.90) | 0.87 | 6.0 | 0.9 |
| vfh,enlarge=0.55,mem=2 | 0.89 (0.78-1.01) | 0.83 | 1.7 | 3.0 |
| dwa,w_clear=2 | 0.76 (0.66-0.86) | 0.71 | 6.5 | 5.5 |
| pursuit,brake=0.6,mem=2 | 0.69 (0.58-0.80) | 0.60 | 8.2 | 9.6 |
| mppi,lam=0.5 | 0.67 (0.57-0.77) | 0.63 | 8.8 | 5.4 |
