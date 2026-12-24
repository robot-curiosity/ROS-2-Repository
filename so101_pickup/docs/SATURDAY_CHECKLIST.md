# Camera mount: physical integration checklist (Saturday 2026-12-26)
Everything here is camera only. The servo lock stays closed and the arm stays still, parked outside the view.
Run from `so101_pickup/`. `PY=~/robot-arm/.venv/bin/python`, `BOX=scripts/in_vision_container.sh`, `D=~/so101-data/precision/day1`

**Before the mount goes on**
- [ ] Read "Frame" in `INTEGRATION.md`: the x/y origin is the SO-101 base body, 38.8 mm behind the pan axis.
- [ ] `$BOX calib_tools.py sheet > ~/markers.png`; print. Also print a chessboard with 9x6 inner corners. Measure the prints with a ruler.
- [ ] Choose a plain table surface that contrasts with the cube.

**1. Mount**
- [ ] Power off the Pi, fit camera, housing and cable, power on. Tighten everything; mark the position.
- [ ] `python3 scripts/observe_camera.py --sensor-mode 1536:864 --size 1536x864`: open the image. Sharp? Whole workspace
      (x 140-330 mm, y ±95 mm) plus markers around it? This mode shows only the middle two thirds of the view: from 600 mm
      up, very roughly 520 x 290 mm. Adjust height now, not later.
- [ ] Focus: set `LENS_POSITION` (1 / distance in metres; 600 mm = 1.7) and keep it for every later step.

**2. Lens calibration** (same mode and focus)
- [ ] 20+ chessboard photos, tilted, reaching all corners: the command above with `--dir $D/chess`
- [ ] `DATA=$D/chess $BOX calib_tools.py intrinsics /data --cols 9 --rows 6 --square-mm <measured> > $D/intr.json`; must say valid.

**3. Table calibration**
- [ ] Tape down 12+ markers across and around the workspace. Measure each centre from the pan axis:
      +X forward, +Y left, mm. Then **add 38.8 to every x**.
- [ ] Take one photo, then `DATA=<its folder> $BOX calib_tools.py markers /data/<photo>.jpg > $D/marks.json`
- [ ] Write `$D/points.csv` (`role,u,v,x_mm,y_mm`): at least 8 `fit` and 4 `check` points, both spread out.
- [ ] `$PY scripts/table_calibration.py fit --intrinsics $D/intr.json --points $D/points.csv --out $D/cal.json --source physical`
- [ ] Compare the printed camera position with a tape measure. Give the `calibration_id` to the arm developer.
- [ ] Leave 4+ markers in view. After any bump: `table_calibration.py moved --cal $D/cal.json --reference $D/marks.json --seen new.json`

**4. How accurate is it?**
- [ ] 10+ placements covering all nine regions (30+ if you want the `evaluate` verdict to count), measured independently of the camera. For each:
      `/usr/bin/python3 scripts/capture_burst.py --out $D --placement p01 --true-x-mm .. --true-y-mm .. --true-yaw-deg ..`
- [ ] `DATA=$D $BOX measure_frames.py cal.json > ~/so101-data/precision/day1-frames.csv`
- [ ] `$PY scripts/table_calibration.py structure --frames ~/so101-data/precision/day1-frames.csv`: bias, noise, correlation.
- [ ] `$PY scripts/table_calibration.py evaluate --trials ~/so101-data/precision/day1-frames.csv`: error against 1 mm / 5°.
      Frames of one placement are not independent, so its confidence interval is too narrow; judge by placements.
      Your reference must be better than 0.5 mm, or you are measuring the ruler.

**5. Detector accuracy images**
- [ ] `python3 scripts/capture_dataset.py --session <name> --notes "<light, background>"`: vary objects, light and background;
      include shots without trash. Aim for 100+ objects over several sessions. (640x480, like the live detector.)
- [ ] `$PY scripts/annotate.py`, open http://127.0.0.1:8092 (over SSH: `ssh -L 8092:127.0.0.1:8092 ...`). Label every image, including empty ones.
- [ ] `$PY scripts/evaluate_detector.py --model ~/cleaning-robot/models/best_ncnn_model`, then `--model ~/best_ncnn_model`

**Stop and ask if** the fit is INVALID, `moved` is not OK, or bias exceeds 1 mm.

## Servo access: a separate, later decision by the operator
Needs both keys described in `so101_pickup/hardware_lock.py`, then the four `[physical]` gates. Old commands such as
`servo_dump.py` are refused until then. The lock covers this project only: with 12 V on, other software could still
open the port. Simulation reported three unexpected palm contacts with biased or correlated errors, so measure bias (step 4) before any
pickup, and keep the first runs clear of anything fragile.
