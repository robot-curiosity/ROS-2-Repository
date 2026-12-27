| family | setting | optimizer | TUNE success (R4 point -> best) | TEST success of 1680 | 95% interval |
|---|---|---|---|---|---|
| yaw_aligned | R4 tuned (grid) | - | - | 361 (0.215) | 0.196-0.235 |
| top_down | R4 tuned (grid) | - | - | 207 (0.123) | 0.108-0.140 |
| yaw_aligned | per_object | random | 26 -> 30 of 84 | 347 (0.207) | 0.188-0.227 |
| yaw_aligned | per_object | cma | 26 -> 37 of 84 | 399 (0.237) | 0.218-0.258 |
| yaw_aligned | per_object | bayes | 26 -> 40 of 84 | 410 (0.244) | 0.224-0.265 |
| yaw_aligned | shared | random | 14 -> 14 of 42 | 361 (0.215) | 0.196-0.235 |
| yaw_aligned | shared | cma | 14 -> 15 of 42 | 343 (0.204) | 0.186-0.224 |
| yaw_aligned | shared | bayes | 14 -> 16 of 42 | 375 (0.223) | 0.204-0.244 |
| top_down | shared | random | 9 -> 9 of 42 | 207 (0.123) | 0.108-0.140 |
| top_down | shared | cma | 9 -> 11 of 42 | 166 (0.099) | 0.085-0.114 |
| top_down | shared | bayes | 9 -> 11 of 42 | 228 (0.136) | 0.120-0.153 |

Per object, yaw_aligned (successes of 240 TEST episodes):
| object | R4 | per_object/random | per_object/cma | per_object/bayes | shared/random | shared/cma | shared/bayes |
|---|---|---|---|---|---|---|---|
| can_upright | 0 | 3 | 31 | 17 | 0 | 0 | 0 |
| can_lying | 84 | 84 | 69 | 65 | 84 | 85 | 86 |
| can_crushed | 65 | 71 | 85 | 120 | 65 | 58 | 74 |
| bottle_lying | 102 | 102 | 102 | 98 | 102 | 92 | 101 |
| paper_cup | 63 | 63 | 63 | 63 | 63 | 62 | 65 |
| paper_ball | 47 | 24 | 49 | 47 | 47 | 46 | 49 |
| flat_wrapper | 0 | 0 | 0 | 0 | 0 | 0 | 0 |

Per object, top_down (successes of 240 TEST episodes):
| object | R4 | shared/random | shared/cma | shared/bayes |
|---|---|---|---|---|
| can_upright | 0 | 0 | 0 | 0 |
| can_lying | 41 | 41 | 44 | 42 |
| can_crushed | 18 | 18 | 16 | 23 |
| bottle_lying | 38 | 38 | 44 | 43 |
| paper_cup | 63 | 63 | 10 | 66 |
| paper_ball | 47 | 47 | 52 | 54 |
| flat_wrapper | 0 | 0 | 0 | 0 |

