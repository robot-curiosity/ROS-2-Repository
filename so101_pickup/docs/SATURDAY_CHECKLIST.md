# Camera mount and bench calibration checklist (Saturday 2026-12-26)
Camera and ruler only. **12 V stays off, the servo lock stays closed, all four gates stay false.** The arm is parked outside the view and
is not moved, by hand or by motor. Run from `so101_pickup/`:
`PY=~/robot-arm/.venv/bin/python`, `BOX=scripts/in_vision_container.sh`, `D=~/so101-data/precision/day1`

## Know which point you measure from
```
 side view (mm, from the model, not measured)      top view of the base, forward ->
        P pan axis                                  rear edge   O          P      front edge
        |                                             |<-22.4->|<--38.8-->|<-25.8->|
   O +  |      O model origin, 2.4 above B            whole base: 87.0 long, 110.9 wide
 ==B=======    B base bottom
 ----------T   T table surface (= B only if nothing is between them)
     ...
 __________F   F robot floor: not involved on Saturday
```
| Point | Use it for on Saturday | Do not |
|---|---|---|
| **P** pan axis | finding O | write distances from P into a file without adding 38.8 to x |
| **O** model origin | **all marker x and y** | use it for heights; it is inside the base |
| **B** base bottom | checking what the base stands on | assume it equals T or O |
| **T** table surface | **all heights: calibration z = 0** | use it on the robot |
| **F** robot floor | nothing | enter 0.2155 or -0.2155 anywhere |

`INTEGRATION.md` lists the offsets that are still open. Write down **raw readings**; do not correct them with an open offset.

## Before Saturday: rehearse offline (about 1 minute, no camera, no servos)
- [ ] `python3 scripts/calibration_rehearsal.py`: runs sections 3-4 below on synthetic pictures with known answers and must print
      `REHEARSAL PASSED` (2026-12-24: p95 0.14 mm, max 0.15 mm on 60 unseen points; a 6 mm camera bump is blocked).
      It shows the commands work; it says nothing about real lens, print or measuring-tape error.
- [ ] Open its result in the dashboard (command printed at the end) to see calibration points, the workspace outline and mm read-outs.

## 0. Before the mount goes on
- [ ] `$BOX calib_tools.py sheet > ~/markers.png`; print. Also print a chessboard with 9x6 inner corners. Measure the prints with a ruler.
- [ ] Choose a plain table surface that contrasts with the cube.

## 1. Find O on the real arm
The base must match the model before its numbers may be used. Measure the widest outline of the bottom
plate, just above the table: its lowest edge is rounded by up to 2 mm, and the circuit board sticks out behind.

| Reading | Model | Yours |
|---|---|---|
| base length, rear to front edge | 87.0 mm | |
| base width | 110.9 mm | |
| pan axis to front edge | 25.8 mm | |
| gap from table to base bottom (pad, clamp, screws) | none assumed | |

- [ ] **Length or width off by more than 1 mm: stop.** It is not this base, and 38.8 and 22.4 do not apply.
- [ ] Mark O twice: 22.4 mm forward of the rear edge, and 38.8 mm behind the pan axis, both on the centre line.
      **More than 1 mm apart: stop** and find out why. Do not average them.
- [ ] Draw the x line forward from O along the centre line, and y to the left. Check the right angle (3-4-5 rule).
- [ ] Base clamped; mark its outline. If it moves, everything below is void.

## 2. Mount the camera
- [ ] Power off the Pi, fit camera, housing and cable, power on. Tighten everything; mark the position.
- [ ] `python3 scripts/observe_camera.py --sensor-mode 1536:864 --size 1536x864`: open the image. Sharp? Whole workspace
      (x 140-330 mm, y ±95 mm **from O**) plus markers around it? This mode shows only the middle two thirds of the view: from 600 mm
      up, very roughly 520 x 290 mm. Adjust height now. Only this mode is fast enough for five-frame bursts.
- [ ] Look as straight down as you can: the planner's simulation had the camera at x 235, y 0, 600 mm above T. Record the real position from O and T.
- [ ] Focus: set `LENS_POSITION` (1 / distance in metres; 600 mm = 1.7) and keep it for every later step.

## 3. Lens calibration (same mode and focus)
- [ ] 20+ chessboard photos, tilted, reaching all corners: the command above with `--dir $D/chess`
- [ ] `DATA=$D/chess $BOX calib_tools.py intrinsics /data --cols 9 --rows 6 --square-mm <measured> > $D/intr.json`; must say valid.

## 4. Table calibration: x, y from O; z = 0 at T
- [ ] Tape 12+ markers flat on the table, across and around the workspace. Measure each centre **from O**: +x forward, +y left, mm.
- [ ] Check three of them again from the widest rear edge: x = distance - 22.4. More than 1 mm different: re-measure all.
- [ ] Take one photo, then `DATA=<its folder> $BOX calib_tools.py markers /data/<photo>.jpg > $D/marks.json`
- [ ] Write `$D/layout.csv` (`id,x_mm,y_mm,role`) from your measurements: at least 8 `fit` and 4 `check` markers, both spread out.
- [ ] `$PY scripts/table_calibration.py points --marks $D/marks.json --layout $D/layout.csv --out $D/points.csv`
      (joins pixel centres to measurements by marker id; refuses unknown or duplicate ids and lists markers it did not see)
- [ ] `$PY scripts/table_calibration.py fit --intrinsics $D/intr.json --points $D/points.csv --out $D/cal.json --source physical`
- [ ] Compare the printed camera position with your readings from step 2. **An x difference near 39 mm means P was used instead of O.**
- [ ] Leave 4+ markers in view. After any bump: `table_calibration.py moved --cal $D/cal.json --reference $D/marks.json --seen new.json`

A good fit does **not** prove O is right: the same mistake in every marker fits perfectly. Only step 1 and the checks above catch it.

## 5. How accurate is it?
- [ ] 10+ placements covering all nine regions (30+ if you want the `evaluate` verdict to count), measured from O without the camera. For each:
      `/usr/bin/python3 scripts/capture_burst.py --out $D --placement p01 --true-x-mm .. --true-y-mm .. --true-yaw-deg ..`
- [ ] `DATA=$D $BOX measure_frames.py cal.json > ~/so101-data/precision/day1-frames.csv`
- [ ] `$PY scripts/table_calibration.py structure --frames ~/so101-data/precision/day1-frames.csv`: bias, noise, correlation.
      **This decides which simulation result applies:** independent errors (144 of 150) or shared ones (132 of 150).
- [ ] `$PY scripts/table_calibration.py evaluate --trials ~/so101-data/precision/day1-frames.csv`: error against 1 mm / 5°.
      Frames of one placement are not independent, so its confidence interval is too narrow; judge by placements.
      Your reference must be better than 0.5 mm, or you are measuring the ruler.
- [ ] For masks of anything but the cube, measure the outline's height above T. A wrong height shifts the mask.

## 6. Detector accuracy images
- [ ] With the camera in its final place, draw the robot self-mask and exclusion regions (`docs/HARD_NEGATIVES.md`): they are
      only valid for this camera position and crop. Then save false-positive samples from the dashboard.
- [ ] `python3 scripts/capture_dataset.py --session <name> --notes "<light, background>"`: vary objects, light and background;
      include shots without trash. Aim for 100+ objects over several sessions. (640x480, like the live detector.)
- [ ] `$PY scripts/annotate.py`, open http://127.0.0.1:8092 (over SSH: `ssh -L 8092:127.0.0.1:8092 ...`). Label every image, including empty ones.
- [ ] `$PY scripts/evaluate_detector.py --model ~/cleaning-robot/models/best_ncnn_model`, then `--model ~/best_ncnn_model`

## Stop and ask if
the base does not match, the two O marks disagree, the fit is INVALID, `moved` is not OK, or bias exceeds 1 mm.

## Not on Saturday
- **Robot floor and `base_link`:** once the arm is on the robot, measure shelf to floor at four corners and the arm's position in
  `base_link`. This bench calibration cannot be reused there.
- **Fingertip and jaw offsets** (points G and K, wrist roll, jaw opening): need the arm moved.
- **Servo access:** a separate decision by the operator. It needs both keys described in `so101_pickup/hardware_lock.py`, then the four
  `[physical]` gates. The lock covers this project only: with 12 V on, other software could still open the port. The planner's final simulation
  runs had three unexpected palm contacts, so know the bias (step 5) before any pickup.
