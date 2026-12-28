TUNE (`order:nearest`, 2 seeds, 24 episodes each):

| min sightings | items/min | collected fraction |
|---|---|---|
| 2 | 0.84 | 0.604 |
| 3 | 0.78 | 0.562 |

Shared setting (best on TUNE): ms=2

| method | items/min (95%) | collected | false picks | distance m | m per item | collisions | near miss | coverage |
|---|---|---|---|---|---|---|---|---|
| dev_baseline (forgets, takes what it sees) | 0.61 (0.54-0.68) | 732/1631 = 0.449 | 4.1 | 35 | 5.8 | 17.7 | 6.8 | 0.72 |
| order:nearest | 0.75 (0.67-0.83) | 898/1631 = 0.551 | 4.1 | 35 | 4.6 | 12.5 | 6.3 | 0.73 |
| order:tour | 0.76 (0.67-0.84) | 907/1631 = 0.556 | 3.9 | 34 | 4.5 | 12.6 | 7.2 | 0.74 |
| order:orient | 0.74 (0.66-0.82) | 891/1631 = 0.546 | 4.0 | 34 | 4.6 | 12.7 | 7.2 | 0.74 |
| order:row | 0.56 (0.48-0.64) | 670/1631 = 0.411 | 2.1 | 35 | 6.3 | 18.5 | 8.2 | 0.67 |

Paired difference in items/min against dev_baseline (same world and seed, mean over 120 episodes, 95%):

| method | mean difference | better | equal | worse |
|---|---|---|---|---|
| order:nearest | +0.14 (+0.07 to +0.20) | 0.53 | 0.21 | 0.27 |
| order:tour | +0.15 (+0.08 to +0.21) | 0.54 | 0.18 | 0.28 |
| order:orient | +0.13 (+0.07 to +0.20) | 0.55 | 0.15 | 0.30 |
| order:row | -0.05 (-0.12 to +0.02) | 0.32 | 0.15 | 0.53 |

Items per minute by layout (mean, 95% over episodes):

| method | corridor | open_yard | walls_corners | yard_obstacles |
|---|---|---|---|---|
| dev_baseline (forgets, takes what it sees) | 0.52 (0.41-0.63) | 0.90 (0.76-1.05) | 0.45 (0.33-0.56) | 0.57 (0.44-0.70) |
| order:nearest | 0.67 (0.53-0.80) | 0.99 (0.81-1.16) | 0.64 (0.49-0.78) | 0.70 (0.56-0.85) |
| order:tour | 0.68 (0.54-0.83) | 1.00 (0.83-1.18) | 0.67 (0.49-0.85) | 0.66 (0.52-0.81) |
| order:orient | 0.65 (0.52-0.78) | 1.00 (0.82-1.18) | 0.67 (0.49-0.85) | 0.65 (0.51-0.78) |
| order:row | 0.37 (0.23-0.51) | 0.87 (0.74-1.00) | 0.48 (0.32-0.64) | 0.51 (0.37-0.64) |

Items per minute by litter set (mean, 95% over episodes):

| method | clustered | dense | sparse |
|---|---|---|---|
| dev_baseline (forgets, takes what it sees) | 0.66 (0.55-0.77) | 0.84 (0.71-0.97) | 0.33 (0.27-0.38) |
| order:nearest | 0.89 (0.79-1.00) | 1.00 (0.86-1.14) | 0.35 (0.30-0.40) |
| order:tour | 0.97 (0.83-1.10) | 0.97 (0.83-1.10) | 0.34 (0.28-0.39) |
| order:orient | 0.93 (0.81-1.06) | 0.96 (0.82-1.09) | 0.34 (0.28-0.39) |
| order:row | 0.60 (0.48-0.73) | 0.83 (0.69-0.96) | 0.24 (0.18-0.31) |
