TUNE (first 2 TUNE seeds, 24 episodes per value, lat=1): RMS pick error in m, lower is better

| law | setting | values tried: RMS error m | chosen |
|---|---|---|---|
| turn | tol | tol=0.05: 0.0733, tol=0.12: 0.1635 | tol=0.05 |
| polar | ka | ka=1.5: 0.1496, ka=3.0: 0.1332 | ka=3 |
| pursuit | ld | ld=0.3: 0.1463, ld=0.6: 0.1254 | ld=0.6 |
| pid | kd | kd=0.3: 0.0573, kd=0.8: 0.1719 | kd=0.3 |
| relook 3 | gate m | gate=0.1: 0.0879, gate=0.25: 0.0911 | gate=0.1 |

TEST (10 TEST seeds, 120 episodes per row, run once; items/min with 95% over episodes):

| row | method name | items/min | collected | picks per episode | false picks per episode |
|---|---|---|---|---|---|
| dev_baseline (lat=0) | `appr:dev,lat=0` | 0.61 (0.53-0.68) | 729/1631 | 10.1 | 3.9 |
| dev + seen_pose | `appr:dev,lat=1` | 0.62 (0.55-0.69) | 747/1631 | 10.5 | 4.2 |
| turn | `appr:turn,tol=0.05,lat=1` | 0.54 (0.48-0.61) | 650/1631 | 8.9 | 3.5 |
| polar | `appr:polar,ka=3,lat=1` | 0.54 (0.48-0.60) | 648/1631 | 9.8 | 4.3 |
| pursuit | `appr:pursuit,ld=0.6,lat=1` | 0.50 (0.44-0.56) | 601/1631 | 9.4 | 4.4 |
| pid | `appr:pid,kd=0.3,lat=1` | 0.61 (0.53-0.68) | 726/1631 | 9.9 | 3.8 |
| dev, tight stop | `appr:dev,lat=1,tolx=0.01,ltol=0.015` | 0.60 (0.52-0.67) | 714/1631 | 9.4 | 3.4 |
| dev, relook 3 (first version, no gate) | `appr:dev,lat=1,relook=3` | 0.30 (0.26-0.35) | 365/1631 | 6.7 | 3.6 |
| dev, relook 3, tight stop (first version, no gate) | `appr:dev,lat=1,relook=3,tolx=0.01,ltol=0.015` | 0.29 (0.25-0.33) | 353/1631 | 6.2 | 3.3 |
| dev, blind from 0.80 | `appr:dev,lat=1,trig=0.8` | 0.68 (0.60-0.75) | 810/1631 | 10.8 | 4.0 |
| dev, blind from first sight | `appr:dev,lat=1,full=1` | 0.37 (0.32-0.42) | 440/1631 | 12.5 | 8.8 |
| dev, blind speed 0.2 | `appr:dev,lat=1,bspeed=0.2` | 0.63 (0.56-0.70) | 753/1631 | 10.9 | 4.6 |
| dev, relook 3, gated | `appr:dev,lat=1,relook=3,gate=0.1` | 0.63 (0.56-0.71) | 761/1631 | 9.9 | 3.5 |
| dev, relook 3, gated, tight stop | `appr:dev,lat=1,relook=3,gate=0.1,tolx=0.01,ltol=0.015` | 0.60 (0.52-0.67) | 714/1631 | 9.2 | 3.2 |

Paired difference in items/min against dev_baseline (lat=0) (same world and seed):

| row | items/min | false picks per episode |
|---|---|---|
| dev + seen_pose | +0.02 (-0.03 to +0.06) | +0.31 (-0.17 to +0.79) |
| turn | -0.07 (-0.11 to -0.02) | -0.46 (-0.95 to +0.03) |
| polar | -0.07 (-0.12 to -0.01) | +0.40 (-0.04 to +0.84) |
| pursuit | -0.11 (-0.16 to -0.06) | +0.42 (-0.03 to +0.86) |
| pid | -0.00 (-0.05 to +0.05) | -0.15 (-0.56 to +0.26) |
| dev, tight stop | -0.01 (-0.07 to +0.04) | -0.53 (-0.96 to -0.11) |
| dev, relook 3 (first version, no gate) | -0.30 (-0.36 to -0.24) | -0.29 (-0.74 to +0.15) |
| dev, relook 3, tight stop (first version, no gate) | -0.31 (-0.38 to -0.25) | -0.68 (-1.17 to -0.20) |
| dev, blind from 0.80 | +0.07 (+0.01 to +0.12) | +0.08 (-0.40 to +0.57) |
| dev, blind from first sight | -0.24 (-0.30 to -0.18) | +4.87 (+4.15 to +5.59) |
| dev, blind speed 0.2 | +0.02 (-0.03 to +0.07) | +0.66 (+0.11 to +1.21) |
| dev, relook 3, gated | +0.03 (-0.02 to +0.07) | -0.41 (-0.89 to +0.07) |
| dev, relook 3, gated, tight stop | -0.01 (-0.06 to +0.04) | -0.73 (-1.22 to -0.25) |

Paired difference in items/min against dev + seen_pose (same world and seed):

| row | items/min | false picks per episode |
|---|---|---|
| dev_baseline (lat=0) | -0.02 (-0.06 to +0.03) | -0.31 (-0.79 to +0.17) |
| turn | -0.08 (-0.13 to -0.03) | -0.77 (-1.24 to -0.30) |
| polar | -0.08 (-0.14 to -0.03) | +0.09 (-0.46 to +0.64) |
| pursuit | -0.12 (-0.17 to -0.07) | +0.11 (-0.43 to +0.65) |
| pid | -0.02 (-0.06 to +0.03) | -0.46 (-0.98 to +0.06) |
| dev, tight stop | -0.03 (-0.08 to +0.02) | -0.84 (-1.34 to -0.35) |
| dev, relook 3 (first version, no gate) | -0.32 (-0.38 to -0.26) | -0.60 (-1.07 to -0.13) |
| dev, relook 3, tight stop (first version, no gate) | -0.33 (-0.39 to -0.27) | -0.99 (-1.56 to -0.43) |
| dev, blind from 0.80 | +0.05 (+0.00 to +0.10) | -0.23 (-0.70 to +0.25) |
| dev, blind from first sight | -0.26 (-0.32 to -0.20) | +4.56 (+3.81 to +5.30) |
| dev, blind speed 0.2 | +0.00 (-0.04 to +0.05) | +0.35 (-0.13 to +0.83) |
| dev, relook 3, gated | +0.01 (-0.03 to +0.06) | -0.72 (-1.22 to -0.21) |
| dev, relook 3, gated, tight stop | -0.03 (-0.07 to +0.02) | -1.04 (-1.56 to -0.52) |

PICK POSE ERROR: true item position in base_link when a pick finishes, against the stand-off point (0.48, 0), over picks with an item within 1 m (picks on a false detection are not in this table). ex = forward, ey = sideways (left +) mean in cm; radial error in cm; share within 1 / 2 / 3 cm; "R4 upper bound" = mean R4 `scripted_yaw_aligned` success at that radial error (held at the 3 cm value beyond 3 cm):

| row | picks | mean ex | mean ey | RMS | median | 90th pct | <= 1 cm | <= 2 cm | <= 3 cm | outside sim pick window | R4 upper bound |
|---|---|---|---|---|---|---|---|---|---|---|---|
| dev_baseline (lat=0) | 792 | -1.9 | -3.4 | 13.6 | 3.7 | 8.8 | 0.03 (0.02-0.04) | 0.11 (0.09-0.13) | 0.34 (0.31-0.37) | 62 | 0.102 |
| dev + seen_pose | 782 | +1.3 | -1.9 | 13.5 | 3.5 | 6.5 | 0.00 (0.00-0.01) | 0.06 (0.04-0.08) | 0.32 (0.29-0.36) | 34 | 0.092 |
| turn | 691 | +1.5 | +0.5 | 15.6 | 2.9 | 6.4 | 0.01 (0.00-0.02) | 0.15 (0.12-0.18) | 0.57 (0.53-0.60) | 41 | 0.105 |
| polar | 721 | +0.5 | -0.1 | 18.8 | 4.8 | 9.4 | 0.00 (0.00-0.01) | 0.02 (0.01-0.04) | 0.15 (0.12-0.18) | 62 | 0.086 |
| pursuit | 651 | +0.9 | -0.2 | 18.3 | 4.2 | 8.1 | 0.00 (0.00-0.01) | 0.02 (0.01-0.03) | 0.12 (0.10-0.15) | 45 | 0.084 |
| pid | 763 | +1.5 | -1.8 | 13.7 | 3.5 | 6.4 | 0.00 (0.00-0.01) | 0.06 (0.05-0.08) | 0.33 (0.30-0.37) | 37 | 0.092 |
| dev, tight stop | 751 | +0.3 | -1.9 | 11.3 | 2.7 | 6.7 | 0.04 (0.03-0.06) | 0.26 (0.23-0.29) | 0.58 (0.55-0.62) | 36 | 0.119 |
| dev, relook 3 (first version, no gate) | 418 | -2.6 | -3.3 | 22.5 | 3.7 | 23.8 | 0.00 (0.00-0.01) | 0.07 (0.05-0.10) | 0.29 (0.25-0.34) | 53 | 0.093 |
| dev, relook 3, tight stop (first version, no gate) | 396 | -2.8 | -3.4 | 21.5 | 2.8 | 23.9 | 0.05 (0.03-0.07) | 0.27 (0.23-0.31) | 0.55 (0.50-0.60) | 44 | 0.122 |
| dev, blind from 0.80 | 859 | +2.3 | -1.8 | 12.3 | 3.8 | 7.7 | 0.00 (0.00-0.01) | 0.05 (0.04-0.07) | 0.25 (0.22-0.28) | 48 | 0.090 |
| dev, blind from first sight | 813 | +0.8 | -0.5 | 22.3 | 9.2 | 23.3 | 0.00 (0.00-0.01) | 0.01 (0.01-0.02) | 0.06 (0.05-0.08) | 358 | 0.083 |
| dev, blind speed 0.2 | 802 | +1.0 | -2.7 | 16.5 | 3.5 | 7.2 | 0.00 (0.00-0.01) | 0.06 (0.04-0.08) | 0.34 (0.30-0.37) | 48 | 0.092 |
| dev, relook 3, gated | 797 | +0.6 | -2.2 | 15.1 | 3.4 | 6.6 | 0.00 (0.00-0.00) | 0.06 (0.05-0.08) | 0.35 (0.32-0.39) | 35 | 0.093 |
| dev, relook 3, gated, tight stop | 744 | +0.4 | -2.1 | 12.2 | 2.7 | 5.5 | 0.06 (0.05-0.08) | 0.31 (0.27-0.34) | 0.59 (0.56-0.63) | 30 | 0.128 |
