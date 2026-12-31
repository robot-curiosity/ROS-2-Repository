# Benchmarks (Pi 5, 2026-12-23)
Raw data: `../benchmarks/`. The recorded input frames and invalid (contaminated) runs stay on the Pi in `~/so101-data/benchmarks/`.
**These are speed measurements. No detector accuracy has been measured: there are no labelled images yet.**

## Detector models
NCNN, 640x640 input, 4 threads, flat out, on the same 4 recorded frames. `scripts/bench_models.py`
| | trash_dataset (in use) | TACO |
|---|---|---|
| Latency mean / median / p95 | 73.6 / 70.8 / 88.4 ms | 72.7 / 70.5 / 84.5 ms |
| FPS | 13.6 | 13.7 |
| CPU / memory / size | 90 % / 446 MiB / 10.45 MB | same |

Speed gives no reason to prefer either. Three minutes flat out peaked at 80.1 °C with no throttling.

## Threads (flat out). `scripts/bench_paced.py`
| Threads | Median / p95 inference | FPS | Total CPU |
|---|---|---|---|
| 1 | 120 / 121 ms | 8.3 | 28 % |
| **2** | 82 / 83 ms | 12.2 | 52 % |
| 3 | 76 / 78 ms | 13.2 | 73 % |
| 4 | 71 / 83 ms | 12.7 | 90 % |

Two threads cost 11 ms and free about 40 % of the CPU.

## Rate limits, total CPU
| | 3 FPS | 5 FPS | 8 FPS |
|---|---|---|---|
| 1 thread | 11 % | 16 % | 27 % |
| 2 threads | 14 % | 22 % | 34 % |
| 4 threads | - | 34 % | 55 % |

- 60 s at 2 threads: about 64 °C at 5 FPS, 68 °C at 8 FPS, 75 °C flat out and still rising slowly.
- Queueing frames made results 602 ms old (median); using only the newest frame, about 73 ms.
- A simulated 50 Hz control loop missed no cycle in any valid run (worst lateness 6.6 ms). ROS 2 itself was not running.

## Adaptive scheduler in the real detector service
`vision/check_detector_service.py`, stand-in 15 FPS camera, off by default (`[scheduler] enabled`).
| | Nothing in view | Object in view | Median result age |
|---|---|---|---|
| Off (as before) | 13.5 FPS | 13.3 FPS | 107 ms |
| On | 4.2 FPS | 5.2 FPS | 77 / 83 ms |

## Can five frames meet the 100 ms limit? `burst_timing.json`
Age at middle of exposure when the newest frame reaches Python, 8 ms exposure:
| Sensor mode | Newest | 5th newest | Left for processing |
|---|---|---|---|
| 2304x1296, 56 FPS, full view | 28 ms | 100 ms | none |
| 640x480 scaled from it, 56 FPS | 25 ms | 96 ms | 4 ms |
| **1536x864, 100 FPS, centre crop** | 15 ms | 55 ms | 45 ms |

Only the 100 FPS mode works. The live 15 FPS stream cannot: five of its frames span 267 ms.
Processing five frames at the end takes 16 ms (640x480) or 28 ms (2304x1296) for the cube message, 16 or 41 ms
for masks. Refine each frame as it arrives, so only the last one adds delay.
The meaning of the sensor timestamp (start or end of exposure) is unverified; it matters by one exposure time.

## Segmentation network: feasible only on small crops
Untrained yolo11n-seg, PyTorch, 2 threads (speed only): 511 ms at 640, 144 ms at 320, 44 ms at 160.
The plain detector in the same setup: 316 / 88 / 33 ms. NCNN would be faster but was not tried.
