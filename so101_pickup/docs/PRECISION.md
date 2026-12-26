# Precision: finding the cube to about 1 mm
Target from the arm simulation: **1 mm radial and 5° yaw together**. It is preliminary, not a validated requirement.
**Everything below is on rendered cubes. Real accuracy is unknown until the mount is fitted and measured.**

## Refinement methods
`vision/bench_refine.py 40`: share of 240 renders per setup (40 in each condition) within 1 mm and 5°. Raw: `../benchmarks/2026-12-23/refine/`.
| Method | 640x480 at 600 mm | 640x480 at 400 mm | 2304x1296 at 600 mm |
|---|---|---|---|
| **top_face_rect** (top face by colour, then oriented rectangle) | 8-93 % | 98-100 % | 98-100 % |
| edge_quad (lines fitted to edges) | 20-45 % | 50-70 % | 53-68 % |
| threshold / background subtraction / GrabCut | 0-43 % | 0-28 % | 0-45 % |
| pca_rect (centroid and PCA) | 0-18 % | 0-8 % | 3-28 % |

Ranges cover plain, noisy, uneven light, shadow and wood. **On a table close to the cube's colour every method drops to
3-33 %.** `top_face_rect` mostly gives no answer there, so use a contrasting surface.
- The simple outlines fail because they include the cube's visible sides. PCA cannot give a square's yaw.
- 640x480 from 600 mm is too coarse. Use the sharper sensor modes.
- Refinement takes about 1 ms (640x480) or 4 ms (2304x1296); beside YOLO 2 and 5 ms, p95 9 ms.

## Five-frame averaging
Averaging shrinks only error that differs between frames. In the rendered end-to-end check
(`vision/check_burst.py`, 25 cubes) it gave **no gain**: median 0.23 mm for one frame and 0.25 mm for five at 640x480,
0.12 and 0.13 mm at 2304x1296. The error left there is the same in every frame.
The simulation's 96 % result assumed independent 5 mm errors; its 5 mm bias case (88 %) is what a poor calibration gives.
So calibration matters more than averaging, and the measurement below decides whether averaging is worth its delay.

## Measuring bias, random error and correlation
`scripts/table_calibration.py structure` separates:
| Reported | Meaning | Remedy |
|---|---|---|
| `bias` | same offset everywhere | recalibrate; check the arm_base origin |
| `pattern` (scale, rotation) | error grows across the table | recalibrate; check height and lens calibration |
| `placement_sigma_mm` | differs per spot, constant in time | more calibration points, lens calibration |
| `random_sigma_mm` | changes frame to frame | averaging, more light |
| `frame_correlation` | how alike neighbouring frames err; near 1 averaging does little | spread frames out |

Check: rendered cubes offset by 2 mm came back as a 2.03 mm bias (`vision/measure_frames.py selftest`).
Put the measured correlation into `measure_burst(correlation=...)`; until then it assumes 0.5.
