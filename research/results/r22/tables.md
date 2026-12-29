### R22 end to end, TEST seeds (SIM ONLY)

| Row | items/min | collected / items (Wilson) | paired change in items/min vs its dev row | grasp-adjusted items/min (upper bound) | collisions/ep | false picks/ep | coverage |
|---|---|---|---|---|---|---|---|
| dev_baseline, rerun now (the reference for the stack rows) | 0.61 (0.53-0.68) | 729 / 1631 = 0.45 (0.42-0.47) | - | 0.07 (0.06-0.08) | 17.8 | 3.9 | 0.71 |
| pose: gyro (R20), alone on dev, as run in its own item | 0.80 (0.72-0.89) | 966 / 1631 = 0.59 (0.57-0.62) | 0.20 (0.14-0.26) | 0.13 (0.12-0.14) | 16.4 | 3.5 | 0.83 |
| search: expanding square (R14), alone on dev, as run in its own item | 0.82 (0.74-0.89) | 978 / 1631 = 0.60 (0.58-0.62) | 0.20 (0.14-0.27) | - | 14.4 | 3.8 | 0.82 |
| order: nearest, 2 sightings (R16), alone on dev, as run in its own item | 0.75 (0.67-0.83) | 898 / 1631 = 0.55 (0.53-0.57) | 0.14 (0.07-0.20) | - | 12.5 | 4.1 | 0.73 |
| avoid: potential field, 2 s memory (R17), alone on dev, as run in its own item | 0.85 (0.77-0.93) | 1019 / 1631 = 0.62 (0.60-0.65) | 0.24 (0.17-0.31) | - | 1.6 | 5.6 | 0.87 |
| approach: tight stop rule, lat=1 (R19), alone on dev, as run in its own item | 0.60 (0.52-0.67) | 714 / 1631 = 0.44 (0.41-0.46) | -0.01 (-0.07-0.04) | 0.07 (0.07-0.08) | 19.1 | 3.4 | 0.72 |
| FULL stack | 1.07 (0.97-1.17) | 1287 / 1631 = 0.79 (0.77-0.81) | 0.46 (0.38-0.55) | 0.14 (0.13-0.16) | 1.5 | 2.8 | 0.87 |
| full without pose (odom) | 0.77 (0.69-0.84) | 921 / 1631 = 0.56 (0.54-0.59) | 0.16 (0.09-0.23) | 0.09 (0.08-0.10) | 1.6 | 4.2 | 0.79 |
| full without search (dev lawnmower) | 1.02 (0.93-1.12) | 1230 / 1631 = 0.75 (0.73-0.77) | 0.42 (0.34-0.49) | 0.13 (0.12-0.15) | 2.1 | 3.0 | 0.86 |
| full without order (no item memory) | 0.96 (0.88-1.05) | 1155 / 1631 = 0.71 (0.69-0.73) | 0.35 (0.28-0.43) | 0.11 (0.10-0.12) | 2.4 | 4.7 | 0.88 |
| full without avoidance (dev rules) | 1.05 (0.96-1.15) | 1262 / 1631 = 0.77 (0.75-0.79) | 0.44 (0.36-0.52) | 0.14 (0.12-0.15) | 10.7 | 2.5 | 0.85 |
| full without approach (dev tolerances) | 1.07 (0.98-1.17) | 1290 / 1631 = 0.79 (0.77-0.81) | 0.47 (0.39-0.55) | 0.15 (0.14-0.17) | 2.5 | 3.2 | 0.87 |
| full with belief search instead of square | 1.07 (0.97-1.17) | 1287 / 1631 = 0.79 (0.77-0.81) | 0.46 (0.39-0.54) | 0.14 (0.13-0.16) | 1.6 | 2.8 | 0.88 |

### What each layer adds INSIDE the stack (full minus the row without it; paired, items/min, SIM ONLY)

| Layer | full - without it | alone on dev (vs dev) |
|---|---|---|
| pose: gyro | 0.30 (0.23-0.38) | 0.20 (0.14-0.26) |
| search: square | 0.05 (-0.01-0.11) | 0.20 (0.14-0.27) |
| order: nearest | 0.11 (0.05-0.17) | 0.14 (0.07-0.20) |
| avoid: potfield | 0.02 (-0.03-0.07) | 0.24 (0.17-0.31) |
| approach: tight | -0.00 (-0.05-0.04) | -0.01 (-0.07-0.04) |

### The full stack against each layer alone on dev (paired, items/min, SIM ONLY)

| Layer alone | full - that row |
|---|---|
| pose: gyro (R20) | 0.27 (0.19-0.35) |
| search: expanding square (R14) | 0.26 (0.19-0.32) |
| order: nearest, 2 sightings (R16) | 0.32 (0.25-0.40) |
| avoid: potential field, 2 s memory (R17) | 0.22 (0.16-0.29) |
| approach: tight stop rule, lat=1 (R19) | 0.48 (0.40-0.56) |

### Per layout, items/min (mean over 30 episodes each)

| Row | open_yard | yard_obstacles | walls_corners | corridor |
|---|---|---|---|---|
| dev_baseline | 0.90 | 0.48 | 0.42 | 0.64 |
| FULL stack | 1.29 | 0.80 | 1.11 | 1.09 |
