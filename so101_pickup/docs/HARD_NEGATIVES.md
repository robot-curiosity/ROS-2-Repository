# Reducing false positives: detections on the arm, wiring and equipment

Observed on the dashboard (2026-12-23): boxes on the yellow SO-101 arm, cables and nearby equipment.
The model (YOLO11n, one class `trash`, trained 2026-07-14) has never been shown this robot, so it has no reason to
call it "not trash". Two kinds of fix, in this order: **filter** what the camera can never usefully report, then
**teach** the model with hard negatives. Never filter by colour: yellow trash next to the yellow arm must survive.

## What exists now (`so101_pickup/detection_filter.py`, all in the dashboard)
| Method | Rule | Good for | Risk to real trash |
|---|---|---|---|
| Confidence threshold | `min_confidence`, slider | weak boxes on clutter | raises misses; pick it from `evaluate_detector.py` numbers, not by eye |
| Box size | `min_box_px`, `max_box_fraction` | tiny speckle, whole-frame boxes | very small or very close trash |
| Temporal consistency | seen in `min_hits` of `window` pictures (IoU >= `match_iou`) | flicker on cables, reflections | adds `min_hits` pictures of delay; trash appearing briefly is late |
| Exclusion regions | polygon, box >= `min_overlap` inside | fixed equipment in view | trash lying on that equipment is hidden: keep regions tight |
| Robot self-mask | polygon, `kind: "robot"` | the arm and its cable when parked | trash held by or touching the arm; a moving arm is NOT masked |
| Calibrated workspace | box's floor contact point (bottom centre) in the workspace rectangle, mm | everything off the table | needs a valid calibration; objects with height land slightly off |
| Hard negatives | retrain with labelled robot/cable pictures | the cause, not the symptom | none if labelled honestly (real trash keeps its box) |
| Evaluation | `evaluate_detector.py --filter` | proof | reports `true_objects_rejected`: real trash the filter would hide |

Not done, and why: a **pose-driven self-mask** (arm outline from joint angles through FK and the camera calibration) needs
joint readings and a calibrated camera; today has neither (no servo communication, camera unmounted). The static mask is
valid only while the arm is parked where it was drawn.

## Settings file
`~/so101-data/config/detection_filter.json` (machine-specific, not in git); start from `config/detection_filter.example.json`.
Regions are normalized (0..1) picture coordinates. They survive a change of picture size but not of camera position,
sensor crop or arm park pose: redraw after any of those. To get coordinates, point at the picture in the dashboard: the
pixel read-out divided by the picture size. Missing file = confidence, size and temporal rules only.

## Today's procedure (about 30 minutes; camera may still be unmounted)
Regions are NOT drawn yet: wait for the mount. Arm stays unpowered and still; nothing here talks to it.
1. Pi: `cd ~/robot-curiosity/pi-perception-wt/so101_pickup && python3 scripts/dashboard.py`. Windows: the SSH tunnel
   (see HANDOFF.md), then http://localhost:8092. Turn on room lights (live test: exposure 66 ms, gain 16 = too dark).
2. Point the camera at a scene for about 10 s and watch the boxes. For each scene press one button, then change the scene:
   | Scene | Button |
   |---|---|
   | arm (yellow parts, servos, cables) with NO trash | **false positive** if any green or grey box, else **no trash** |
   | Pi, breadboard, USB and power cables, chargers | same |
   | real trash (paper ball, wrapper, bottle cap) alone | **correct** if boxed, **missed** if not |
   | real trash right next to or touching the arm and cables; yellow trash too | **correct** or **missed** |
   Move or turn the camera a little between presses (several angles, not the same picture 10 times). Add a note
   naming the false object ("cable loop", "gripper jaw"). Aim today: 40+ samples, half of them with real trash.
3. Stop the dashboard (Ctrl-C). Label blind: `python3 scripts/annotate.py --root ~/so101-data/hard_negatives --port 8093`
   with a second tunnel (`-L 8093:127.0.0.1:8093`), http://localhost:8093. Box only real trash; "No trash" otherwise.
4. `python3 scripts/hard_negatives.py status`: every image labelled, both tags present.

## Collecting and labelling false positives
1. Start the dashboard with the camera in its final position and the arm parked: `python3 scripts/dashboard.py`.
2. Make scenes: arm parked in view, cables, tools, the table edge; then the same scenes WITH real trash, including yellow
   and cable-like trash right next to the arm. Vary the light. Both halves matter: a set of only arm pictures teaches the
   model "yellow = not trash".
3. When a false box appears, press **false positive** (add a note: "arm wrist", "USB cable"). Press **missed** when trash is
   not boxed, **no trash** for clean background, **correct** for good frames. Each press saves the picture unlabelled to
   `~/so101-data/hard_negatives/images/` and the detector's boxes + reasons to `meta/` (never to `labels/`).
4. Label every picture blind: `python3 scripts/annotate.py --root ~/so101-data/hard_negatives --port 8093`. Box only real
   trash; "No trash" for none. Do not look at the meta file while labelling.
5. Progress: `python3 scripts/hard_negatives.py status`. Aim for 200+ labelled pictures over several sessions/days.
6. Measure before and after: `scripts/evaluate_detector.py --model ... --root ~/so101-data/hard_negatives --filter ~/so101-data/config/detection_filter.json`
   (`fp`, `precision`, `recall`, and `filtered.true_objects_rejected`, which must stay 0).
7. Training set: `python3 scripts/hard_negatives.py export --out DIR` writes YOLO folders (empty label = background image),
   split by capture day so near-duplicate pictures do not leak into validation. Mix with the original training data;
   training happens off the Pi. Keep `~/so101-data/validation` separate and never train on it.

## Comparing detectors offline (trash_dataset vs TACO; no training)
`python3 scripts/compare_detectors.py` (system python3; needs Docker, not the camera; about 1.5 s per image per model).
Same labelled images for both models (`~/cleaning-robot/models/best_ncnn_model` = trash_dataset, `~/best_ncnn_model` = TACO;
both one class "trash", 640 px). Reports precision/recall/F1 with 95 % intervals, FP per image, FN, image-level
confusion matrix, confidence histograms, a 0.05-1.0 threshold sweep with curves, raw vs filtered (`--filter`), results by
scene (dashboard tag) and by category, and failure pictures. Output: `~/so101-data/eval/reports/<time>/REPORT.md`.
- **Held-out set:** `~/so101-data/eval/split.json` assigns each capture session once (every 4th new one held out); it never
  changes. Default is the dev set; `--set heldout --confirm-heldout` is the final check. Dashboard samples are one session
  per day, so the first held-out session appears on the 4th capture day.
- **Categories:** optional `~/so101-data/eval/tags.csv` with `stem,scene,category` (e.g. paper, bottle cap, arm, cables).
- **Sample size:** groups under 30 images or 50 objects are marked INSUFFICIENT; under 100 objects in total, a warning.
- `--preds NAME=FILE` reuses saved predictions (each report keeps `preds_<model>.json`), so re-scoring needs no Docker.
- Pipeline verified on synthetic fixtures with exact answers (`tests/test_detector_eval.py`) and once through the real
  container with both models on 8 synthetic pictures (2026-12-24, 12 s).

Privacy: these pictures can show the room. They stay on this Pi under `~/so101-data` (git-ignored).
