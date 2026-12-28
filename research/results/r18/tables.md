TUNE (first TUNE seed, 12 episodes per cell), items/min by planning radius:

| planner | 0.30 m | 0.40 m | chosen |
|---|---|---|---|
| glob:astar | 1.04 | 0.97 | 0.30 |
| glob:thetastar | 0.95 | 0.92 | 0.30 |
| glob:rrtstar | 1.02 | 0.92 | 0.30 |
| glob:astar,map=prior | 0.92 | 0.84 | 0.30 |

TEST (10 TEST seeds, 120 episodes per method, run once):

| method | items/min (95%) | collected | collisions | near miss | distance m | coverage |
|---|---|---|---|---|---|---|
| dev_baseline | 0.61 (0.54-0.68) | 732/1631 = 0.449 | 17.7 | 6.8 | 35 | 0.72 |
| R17 potfield (mem 2) | 0.85 (0.77-0.93) | 1019/1631 = 0.625 | 1.6 | 1.4 | 41 | 0.87 |
| astar,inflate=0.30 | 0.88 (0.80-0.95) | 1054/1631 = 0.646 | 0.8 | 0.9 | 46 | 0.90 |
| thetastar,inflate=0.30 | 0.88 (0.81-0.96) | 1062/1631 = 0.651 | 1.0 | 0.8 | 47 | 0.90 |
| rrtstar,inflate=0.30 | 0.88 (0.80-0.96) | 1054/1631 = 0.646 | 0.9 | 0.7 | 45 | 0.88 |
| astar,map=prior,inflate=0.30 | 0.88 (0.80-0.96) | 1057/1631 = 0.648 | 1.6 | 0.7 | 45 | 0.90 |

Paired difference against R17 potfield (mem 2) (same world and seed; mean over episodes, 95%):

| method | items/min | collisions per episode | better / equal / worse (items/min) |
|---|---|---|---|
| dev_baseline | -0.24 (-0.31 to -0.17) | +16.0 (+11.9 to +20.2) | 0.22 / 0.17 / 0.62 |
| astar,inflate=0.30 | +0.03 (-0.02 to +0.08) | -0.8 (-2.0 to +0.4) | 0.33 / 0.42 / 0.26 |
| thetastar,inflate=0.30 | +0.04 (-0.01 to +0.08) | -0.7 (-1.8 to +0.5) | 0.37 / 0.39 / 0.24 |
| rrtstar,inflate=0.30 | +0.03 (-0.02 to +0.08) | -0.7 (-1.8 to +0.4) | 0.37 / 0.38 / 0.25 |
| astar,map=prior,inflate=0.30 | +0.03 (-0.01 to +0.08) | -0.1 (-1.5 to +1.3) | 0.30 / 0.46 / 0.24 |

Items per minute by layout (mean, 95% over episodes):

| method | yard_obstacles | walls_corners | corridor |
|---|---|---|---|
| dev_baseline | 0.57 (0.44-0.70) | 0.45 (0.33-0.56) | 0.52 (0.41-0.63) |
| R17 potfield (mem 2) | 0.67 (0.54-0.80) | 0.87 (0.72-1.01) | 0.95 (0.77-1.13) |
| astar,inflate=0.30 | 0.69 (0.58-0.81) | 0.99 (0.84-1.14) | 0.94 (0.78-1.09) |
| thetastar,inflate=0.30 | 0.67 (0.54-0.80) | 1.00 (0.86-1.13) | 0.97 (0.81-1.13) |
| rrtstar,inflate=0.30 | 0.65 (0.52-0.78) | 1.00 (0.85-1.16) | 0.96 (0.81-1.11) |
| astar,map=prior,inflate=0.30 | 0.70 (0.57-0.83) | 0.95 (0.82-1.08) | 0.98 (0.80-1.15) |
