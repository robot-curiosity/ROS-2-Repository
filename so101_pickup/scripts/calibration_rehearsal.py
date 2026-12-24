#!/usr/bin/env python3
"""Offline rehearsal of the Saturday camera calibration, on synthetic pictures with known answers.

  python3 scripts/calibration_rehearsal.py [--out DIR]       (about 1 minute; needs Docker, no camera, no servos)

Runs the SAME commands as docs/SATURDAY_CHECKLIST.md sections 3-4, in order, then checks the answers:
  1 render     vision/calib_rehearsal.py: 25 chessboard views, a table with 16 markers, the table after a 6 mm bump
  2 intrinsics calib_tools.py intrinsics on the chessboard folder              -> intr.json (must be valid)
  3 markers    calib_tools.py markers on the table picture (and the bumped one) -> marks.json
  4 points     table_calibration.py points (marker ids joined with the measured layout) -> points.csv
  5 fit        table_calibration.py fit --source synthetic                      -> cal.json (must be valid)
  6 accuracy   60 table points NOT used anywhere above: calibrated position vs the known position
  7 moved      unchanged picture -> OK; bumped picture -> blocked
  8 dashboard  the dashboard refuses the synthetic file by default, accepts it with --allow-synthetic-calibration
Everything goes to DIR (default ~/so101-data/rehearsal/<time>); synthetic files never enter the calibration folder.
"""
import argparse
import base64
import csv
import json
import os
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from so101_pickup import table_calib as tc  # noqa: E402
from so101_pickup.dashboard.core import CalibrationView  # noqa: E402

BOX = [str(ROOT / "scripts" / "in_vision_container.sh")]
PY = [sys.executable, str(ROOT / "scripts" / "table_calibration.py")]
P95_LIMIT_MM, MAX_LIMIT_MM = 1.0, 2.0


def run(cmd, data=None, out=None, ok=(0,)):
    env = {**os.environ, **({"DATA": str(data)} if data else {})}
    r = subprocess.run(cmd, capture_output=True, text=True, env=env)
    if r.returncode not in ok:
        sys.exit(f"FAILED: {' '.join(map(str, cmd))}\n{r.stdout[-2000:]}\n{r.stderr[-2000:]}")
    if out:
        Path(out).write_text(r.stdout)
    return r


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", type=Path, default=Path.home() / "so101-data" / "rehearsal" / time.strftime("%Y%m%d-%H%M%S"))
    d = ap.parse_args().out
    d.mkdir(parents=True, exist_ok=False)
    (d / "chess").mkdir()
    checks = {}

    g = json.loads(run(BOX + ["calib_rehearsal.py"]).stdout)                                         # 1
    for i, b in enumerate(g["chess"]):
        (d / "chess" / f"view{i:02d}.jpg").write_bytes(base64.b64decode(b))
    (d / "table.jpg").write_bytes(base64.b64decode(g["table"]))
    (d / "frames").mkdir()
    (d / "frames" / "table.jpg").write_bytes(base64.b64decode(g["table"]))     # for viewing it in the dashboard
    (d / "table_bumped.jpg").write_bytes(base64.b64decode(g["table_bumped"]))
    with (d / "layout.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, ["id", "x_mm", "y_mm", "role"])
        w.writeheader()
        w.writerows(g["layout"])

    run(BOX + ["calib_tools.py", "intrinsics", "/data", "--cols", "9", "--rows", "6", "--square-mm", "20"],
        d / "chess", d / "intr.json", ok=(0, 1))                                                     # 2
    intr = json.loads((d / "intr.json").read_text())
    checks["2 lens calibration valid"] = (intr["valid"], f"held-out {intr.get('heldout_rms_px', 0):.2f} px")
    run(BOX + ["calib_tools.py", "markers", "/data/table.jpg"], d, d / "marks.json")                # 3
    run(BOX + ["calib_tools.py", "markers", "/data/table_bumped.jpg"], d, d / "marks_bumped.json")
    marks = json.loads((d / "marks.json").read_text())
    checks["3 all 16 markers found"] = (len(marks) == 16, f"{len(marks)} found")
    run(PY + ["points", "--marks", d / "marks.json", "--layout", d / "layout.csv", "--out", d / "points.csv"])  # 4
    checks["4 points.csv written"] = ((d / "points.csv").exists(), "")
    r = run(PY + ["fit", "--intrinsics", d / "intr.json", "--points", d / "points.csv", "--out", d / "cal.json",
                  "--source", "synthetic"], ok=(0, 1))                                               # 5
    (d / "fit.txt").write_text(r.stdout + r.stderr)
    checks["5 table calibration valid"] = (r.returncode == 0, r.stdout.strip().splitlines()[-1] if r.stdout.strip() else r.stderr.strip())
    if r.returncode == 0:
        cal = tc.load(d / "cal.json", allow_synthetic=True)                                          # 6
        errs = []
        for p in g["truth_points"]:
            try:
                e = cal.pixel_to_mm(p["u"], p["v"])
                errs.append(((e.xy_mm[0] - p["x_mm"]) ** 2 + (e.xy_mm[1] - p["y_mm"]) ** 2) ** 0.5)
            except tc.CalibrationError:
                pass
        errs.sort()
        p95, mx = errs[int(0.95 * (len(errs) - 1))], errs[-1]
        checks["6 accuracy on 60 unseen points"] = (len(errs) >= 50 and p95 <= P95_LIMIT_MM and mx <= MAX_LIMIT_MM,
                                                     f"{len(errs)} mapped, p95 {p95:.2f} mm, max {mx:.2f} mm "
                                                     f"(limits {P95_LIMIT_MM}, {MAX_LIMIT_MM})")
        cam = cal.camera_position_mm
        dc = sum((a - b) ** 2 for a, b in zip(cam, g["camera_true_mm"])) ** 0.5
        checks["6 camera position"] = (dc < 15, f"{[round(v) for v in cam]} vs true {[round(v) for v in g['camera_true_mm']]} ({dc:.1f} mm)")
        same = run(PY + ["moved", "--cal", d / "cal.json", "--reference", d / "marks.json", "--seen", d / "marks.json"], ok=(0, 1))
        bump = run(PY + ["moved", "--cal", d / "cal.json", "--reference", d / "marks.json", "--seen", d / "marks_bumped.json"],
                   ok=(0, 1))                                                                        # 7
        checks["7 unmoved camera OK"] = (same.returncode == 0, same.stdout.strip())
        checks["7 bumped camera blocked"] = (bump.returncode == 1, bump.stdout.strip())
        strict, lenient = CalibrationView(d, d / "cal.json"), CalibrationView(d, d / "cal.json", allow_synthetic=True)  # 8
        st = lenient.status(640, 480)
        checks["8 dashboard refuses synthetic by default"] = (bool(strict.problem_for(640, 480)), strict.problem_for(640, 480))
        checks["8 dashboard accepts it when allowed"] = (st["ok"] and len(st["points"]) >= 3, f"{len(st['points'])} hull points shown")
    ok = all(v[0] for v in checks.values())
    for k, (passed, why) in checks.items():
        print(f"{'PASS' if passed else 'FAIL'}  {k}  {why}")
    (d / "report.json").write_text(json.dumps({"passed": ok, "checks": {k: {"passed": bool(v[0]), "detail": v[1]}
                                                                         for k, v in checks.items()}}, indent=1))
    print(f"\n{'REHEARSAL PASSED' if ok else 'REHEARSAL FAILED'}; files in {d}\n"
          f"View it: python3 scripts/dashboard.py --source folder:{d} --calibration {d / 'cal.json'} "
          f"--allow-synthetic-calibration --no-detector")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
