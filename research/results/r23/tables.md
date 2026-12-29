# R23 sensitivity tables (SIM ONLY)

Morris: 10 trajectories x 13 factors = 140 points, each the mean of 6 conditions (one seed). mu* = typical output change when the factor moves across its whole range (units of the output); sigma = spread of that change (interactions or curvature).

## Morris, items per minute

| rank | factor | range | mu* | mu | sigma |
|---|---|---|---|---|---|
| 1 | sonars | 2 to 8 count (nominal 8) | 0.295 | -0.280 | 0.362 |
| 2 | sonar_gap | 0.03 to 0.3 s (nominal 0.06) | 0.282 | -0.202 | 0.273 |
| 3 | cam_height | 0.4 to 0.9 m (nominal 0.627) | 0.188 | +0.052 | 0.272 |
| 4 | slip | 0 to 1 - (nominal 0.5) | 0.158 | -0.153 | 0.196 |
| 5 | cam_vfov | 30 to 60 deg (nominal 41) | 0.152 | +0.068 | 0.218 |
| 6 | cam_pitch | 25 to 60 deg (nominal 35) | 0.135 | +0.050 | 0.223 |
| 7 | zone_scale | 0.4 to 1.6 x (nominal 1) | 0.118 | +0.118 | 0.174 |
| 8 | speed | 0.5 to 1.5 x (nominal 1) | 0.108 | -0.098 | 0.211 |
| 9 | detect_hz | 1 to 15 Hz (nominal 5) | 0.070 | +0.040 | 0.095 |
| 10 | odom_err | 0 to 3 x (nominal 1) | 0.040 | +0.010 | 0.061 |
| 11 | detect_p | 0.6 to 0.99 - (nominal 0.9) | 0.025 | -0.015 | 0.058 |
| 12 | pick_time | 4 to 16 s (nominal 8) | 0.025 | -0.020 | 0.042 |
| 13 | grasp_p | 0.4 to 1 - (nominal 1) | 0.022 | +0.018 | 0.031 |

## Morris, fraction collected

| rank | factor | range | mu* | mu | sigma |
|---|---|---|---|---|---|
| 1 | sonar_gap | 0.03 to 0.3 s (nominal 0.06) | 0.237 | -0.169 | 0.237 |
| 2 | sonars | 2 to 8 count (nominal 8) | 0.226 | -0.215 | 0.270 |
| 3 | cam_height | 0.4 to 0.9 m (nominal 0.627) | 0.134 | +0.054 | 0.192 |
| 4 | cam_pitch | 25 to 60 deg (nominal 35) | 0.123 | +0.032 | 0.205 |
| 5 | zone_scale | 0.4 to 1.6 x (nominal 1) | 0.122 | +0.122 | 0.184 |
| 6 | cam_vfov | 30 to 60 deg (nominal 41) | 0.121 | +0.061 | 0.171 |
| 7 | slip | 0 to 1 - (nominal 0.5) | 0.109 | -0.109 | 0.134 |
| 8 | speed | 0.5 to 1.5 x (nominal 1) | 0.083 | -0.081 | 0.155 |
| 9 | odom_err | 0 to 3 x (nominal 1) | 0.043 | -0.004 | 0.061 |
| 10 | detect_hz | 1 to 15 Hz (nominal 5) | 0.039 | +0.034 | 0.051 |
| 11 | detect_p | 0.6 to 0.99 - (nominal 0.9) | 0.019 | -0.013 | 0.048 |
| 12 | grasp_p | 0.4 to 1 - (nominal 1) | 0.019 | +0.016 | 0.027 |
| 13 | pick_time | 4 to 16 s (nominal 8) | 0.018 | -0.015 | 0.025 |

## Morris, collisions per episode

| rank | factor | range | mu* | mu | sigma |
|---|---|---|---|---|---|
| 1 | sonars | 2 to 8 count (nominal 8) | 36.650 | -36.650 | 25.945 |
| 2 | sonar_gap | 0.03 to 0.3 s (nominal 0.06) | 15.925 | -7.025 | 20.451 |
| 3 | odom_err | 0 to 3 x (nominal 1) | 11.925 | +7.525 | 21.643 |
| 4 | slip | 0 to 1 - (nominal 0.5) | 10.900 | -6.650 | 14.722 |
| 5 | cam_height | 0.4 to 0.9 m (nominal 0.627) | 8.250 | +6.100 | 13.147 |
| 6 | cam_vfov | 30 to 60 deg (nominal 41) | 6.975 | -4.275 | 9.079 |
| 7 | speed | 0.5 to 1.5 x (nominal 1) | 6.175 | +6.175 | 8.248 |
| 8 | detect_hz | 1 to 15 Hz (nominal 5) | 5.875 | -4.875 | 8.018 |
| 9 | cam_pitch | 25 to 60 deg (nominal 35) | 5.325 | +2.125 | 9.508 |
| 10 | pick_time | 4 to 16 s (nominal 8) | 4.050 | -0.650 | 7.865 |
| 11 | detect_p | 0.6 to 0.99 - (nominal 0.9) | 2.075 | +0.325 | 3.460 |
| 12 | zone_scale | 0.4 to 1.6 x (nominal 1) | 1.275 | +0.775 | 3.181 |
| 13 | grasp_p | 0.4 to 1 - (nominal 1) | 1.225 | +0.475 | 2.767 |

## Sobol, items per minute (N=32, 288 points, bootstrap 95%)

| factor | S1 (first order) | ST (total) |
|---|---|---|
| sonars | 0.34 (-0.11 to 1.03) | 0.63 (0.32 to 1.27) |
| sonar_gap | 0.18 (-0.37 to 0.73) | 0.49 (0.21 to 0.87) |
| cam_pitch | -0.01 (-0.17 to 0.13) | 0.16 (0.03 to 0.39) |
| cam_height | 0.10 (-0.10 to 0.38) | 0.16 (0.04 to 0.41) |
| cam_vfov | 0.07 (-0.05 to 0.20) | 0.10 (0.03 to 0.21) |
| slip | 0.16 (0.00 to 0.35) | 0.06 (0.02 to 0.15) |
| zone_scale | 0.10 (0.02 to 0.23) | 0.06 (0.01 to 0.16) |

Variance of the output over the design: 0.07105. Sum of S1 = 0.94 (less than 1 means interactions).

## Sobol, fraction collected (N=32, 288 points, bootstrap 95%)

| factor | S1 (first order) | ST (total) |
|---|---|---|
| sonars | 0.33 (-0.13 to 0.94) | 0.64 (0.32 to 1.31) |
| sonar_gap | 0.15 (-0.41 to 0.74) | 0.53 (0.23 to 0.99) |
| cam_pitch | -0.09 (-0.29 to 0.08) | 0.19 (0.05 to 0.43) |
| cam_height | 0.08 (-0.13 to 0.39) | 0.18 (0.04 to 0.47) |
| cam_vfov | 0.02 (-0.12 to 0.14) | 0.10 (0.03 to 0.23) |
| zone_scale | 0.10 (0.02 to 0.23) | 0.06 (0.00 to 0.16) |
| slip | 0.12 (0.00 to 0.28) | 0.05 (0.01 to 0.12) |

Variance of the output over the design: 0.04423. Sum of S1 = 0.71 (less than 1 means interactions).

