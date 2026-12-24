# Perception dashboard

A read-only web page with the live camera, detections, system state and simple recording. It has no arm, drive or servo functions.

## Start
On the Pi:
```bash
cd <repo>/so101_pickup
python3 scripts/dashboard.py
```
On the Windows laptop, in PowerShell (keep the window open):
```powershell
ssh -N -L 8092:127.0.0.1:8092 <user>@<pi-address>
```
Open **http://localhost:8092**. The first detections take about 5 s. Ctrl-C on the Pi stops everything.

To keep it running after you close the Pi's terminal, start it inside `tmux`.
If the laptop's port 8092 is taken, use `-L 9000:127.0.0.1:8092` and open http://localhost:9000.

## Sources
| `--source` | Shows |
|---|---|
| `auto` (default) | the camera if it is free, otherwise a running detector service |
| `camera:0` | that camera only |
| `synthetic` | a drawn scene with made-up detections; needs no camera or detector |
| `folder:PATH` | recorded pictures or a recorded experiment, in a loop, with the detector running |
| `detector` | `vision/detector_service.py`; its boxes are part of the picture and cannot be switched off |

Two cameras: `--source main=camera:0 --source close=camera:1`. A selector appears on the page. Detection and calibration apply to the
first camera only. Two pictures were tested with drawn scenes, not with a second real camera.

Other options: `--size 1280x720`, `--fps 10`, `--detect-fps 4`, `--no-detector`, `--port 8092`, `--calibration FILE`.
Size and FPS can also be changed on the page. Focus follows `LENS_POSITION`, as in the other scripts.

## Sharing the camera
- Only one program can use the camera. The dashboard never interrupts another: it says who has it and tries again every 3 s.
- **While someone is watching, the dashboard holds the camera,** and `start_camera.sh` or `observe_camera.py` will fail.
  Close or hide the page and it is free after 12 s. The detector stops after 60 s.
- It always reads the full sensor view. "Sensor area" on the page confirms this.

## Reading the page
- **Frame age:** time from exposure until the numbers were sent; the SSH connection adds to it. **Capture to result:** exposure to finished detection.
- Boxes belong to a slightly older picture than the one shown, so they trail moving objects.
- **Masks** are colour separation inside each box, not a trained segmentation network. They need a plain, contrasting background and are
  missing when the outline is unclear.
- **Table position** appears only with a valid camera calibration of exactly this picture size. It is the point on the table surface
  under the box centre, so tall objects read too far from the camera. It does not check whether the camera has moved.
- **Approx. view** uses the published standard-lens angles, not a measurement.
- At 80 °C, or if the temperature cannot be read, detection drops to 2 FPS.

### Filter, raw versus filtered, rejected reasons (added 2026-12-24)
- **Filter** panel: confidence slider, one switch per rule (confidence, box size, exclusion regions, robot self-mask,
  workspace, seen in several pictures), counts of accepted vs raw detections and of each rejection reason in the newest picture.
  Changes apply to this session; **Save filter settings** writes them to `--filter` (default `~/so101-data/config/detection_filter.json`).
- Rejected boxes are drawn grey and dashed with their reasons (toggle **Rejected boxes**); the target is chosen from accepted boxes only.
- **Regions** draws exclusion regions (grey) and the robot self-mask (orange). **Workspace** draws the filter's workspace
  rectangle through the table calibration (only when a usable calibration is loaded).
- **Perception** shows the capture time of the newest result (ms), inference time, capture-to-result latency and frame age,
  sensor area (full or cropped) and approximate view angle, and calibration status.
- **Dataset sample** buttons (false positive, missed, correct, no trash) save the newest picture UNLABELLED to `--dataset`
  (default `~/so101-data/hard_negatives`), with the detector's boxes and reasons in a separate `meta/` file. Label them blind with
  `scripts/annotate.py --root ~/so101-data/hard_negatives --port 8093`. Workflow: `docs/HARD_NEGATIVES.md`.
- The history CSV has `accepted` and `reasons` columns.

## Saved data
In `~/so101-data/dashboard/`, readable only by you, outside the repository. Pictures can show the room: do not upload them.
- **Snapshot:** picture plus details.
- **Recording:** up to 120 s, at most 10 pictures per second, with `measurements.csv` and `summary.json`. Refused below 1.5 GB of free disk space.
- **Export CSV:** the last 5000 detector results since the start.

## Safety
- Listens on 127.0.0.1 only; there is no option to change that. No password, so anyone logged in to this Pi can open it.
- Requests from other web sites are refused. The page loads nothing from the internet.
- The detector runs in a throwaway container without network or devices.
- No arm, serial or ROS code is loaded (tested). The servo lock and safety gates are not touched.

## How it relates to the other pages
`dev`'s `ros2 run trash_vision dashboard` (port 8080) shows sonar, wheels and safety state and can change parameters. This page covers
the camera and the Pi instead and shares no code with it. The detector preview (8090) and gesture page (8091) are unchanged.

Code: `so101_pickup/dashboard/`, `vision/infer_worker.py`, `scripts/dashboard.py`. Tests: `tests/test_dashboard.py`.
