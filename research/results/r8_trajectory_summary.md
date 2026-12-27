| task | method | planned | clean | duration_s | peak_acc | peak_jerk | tool_dev_m | clear_frame_m | tau_peak_frac | tau_dyn_frac |
|---|---|---|---|---|---|---|---|---|---|---|
| approach | joint_stepped | 7 of 7 | 6 | 2.6712 | 751.2362 | 18842.9222 | 0.0539 | 0.1 | 0.2404 | 0.1874 |
| approach | joint_minjerk | 7 of 7 | 6 | 5.0085 | 18.4405 | 35.6578 | 0.0539 | 0.1 | 0.1625 | 0.1096 |
| approach | cartesian_minjerk | 2 of 7 | 2 | 5.4328 | 21.0555 | 38.9805 | 0.0002 | 0.1 | 0.1667 | 0.1094 |
| approach | rrt_minjerk | 6 of 7 | 6 | 5.4009 | 17.2824 | 31.7337 | 0.0539 | 0.1 | 0.1847 | 0.1096 |
| descend | joint_stepped | 7 of 7 | 6 | 1.447 | 753.3576 | 19003.3332 | 0.0084 | 0.1 | 0.2575 | 0.1961 |
| descend | joint_minjerk | 7 of 7 | 6 | 2.7131 | 34.024 | 116.3793 | 0.0084 | 0.1 | 0.1737 | 0.11 |
| descend | cartesian_minjerk | 5 of 7 | 4 | 2.8167 | 34.696 | 110.7814 | 0.0 | 0.1 | 0.1735 | 0.1095 |
| descend | rrt_minjerk | 6 of 7 | 6 | 2.6194 | 35.285 | 124.8817 | 0.0079 | 0.1 | 0.1886 | 0.11 |
| lift | joint_stepped | 7 of 7 | 7 | 1.9774 | 751.2001 | 18840.2014 | 0.0167 | 0.1 | 0.6309 | 0.2711 |
| lift | joint_minjerk | 7 of 7 | 7 | 3.7076 | 24.9053 | 63.9272 | 0.0167 | 0.1 | 0.4935 | 0.1089 |
| lift | cartesian_minjerk | 4 of 7 | 4 | 4.0762 | 23.9618 | 52.1149 | 0.0001 | 0.1 | 0.4654 | 0.1101 |
| lift | rrt_minjerk | 7 of 7 | 7 | 3.7076 | 24.9053 | 63.9272 | 0.0167 | 0.1 | 0.4935 | 0.1089 |
| carry | joint_stepped | 36 of 36 | 31 | 0.4185 | 758.8155 | 19421.6488 | 0.0017 | 0.0411 | 0.4874 | 0.282 |
| carry | joint_minjerk | 36 of 36 | 31 | 0.7848 | 116.9554 | 1086.4824 | 0.0017 | 0.0411 | 0.3742 | 0.1197 |
| carry | cartesian_minjerk | 20 of 36 | 7 | 1.1658 | 569.1453 | 14211.7195 | 0.0002 | 0.0465 | 0.3752 | 0.1455 |
| carry | rrt_minjerk | 36 of 36 | 35 | 0.7848 | 121.9409 | 1147.5228 | 0.0017 | 0.0411 | 0.3742 | 0.1196 |
duration_s joint_stepped -> joint_minjerk (1.875, 57)
duration_s joint_minjerk -> cartesian_minjerk (1.428, 31)
peak_jerk joint_stepped -> joint_minjerk (0.046, 57)
peak_jerk joint_minjerk -> cartesian_minjerk (8.582, 31)
tau_peak_frac joint_stepped -> joint_minjerk (0.734, 57)
tau_peak_frac joint_minjerk -> cartesian_minjerk (1.041, 31)
tool_dev_m joint_stepped -> joint_minjerk (1.0, 57)
tool_dev_m joint_minjerk -> cartesian_minjerk (0.063, 24)
