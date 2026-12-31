"""Measured-vs-reference localization error, and the calibration command line."""
import csv
import json
import subprocess
import sys
import threading
import urllib.error
import urllib.request
from pathlib import Path

import numpy as np
import pytest

from so101_pickup import localization_eval as le
from tests.synth_cam import K, SynthCam
from tests.test_table_calib import CAM, GRID, HOLD

ROOT = Path(__file__).resolve().parents[1]


def trial(x=200.0, y=0.0, yaw=10.0, dx=0.0, dy=0.0, dyaw=0.0, missing=False):
    return le.Trial((x, y), yaw, None if missing else (x + dx, y + dy), None if missing else yaw + dyaw)


def many(n=60, **kw):
    rng = np.random.default_rng(0)
    return [trial(x=float(rng.uniform(145, 325)), y=float(rng.uniform(-90, 90)), **kw) for _ in range(n)]


def test_radial_error_and_bias():
    r = le.evaluate(many(dx=0.3, dy=0.4))
    assert r["radial_mm"]["median"] == pytest.approx(0.5) and r["bias_mm"] == pytest.approx([0.3, 0.4])
    assert r["scatter_mm"] == pytest.approx(0.0, abs=1e-9)


def test_yaw_error_uses_the_squares_90_degree_symmetry():
    r = le.evaluate([trial(yaw=89.0, dyaw=-87.0) for _ in range(40)])      # 2 vs 89 degrees: 3 apart
    assert r["yaw_deg"]["max"] == pytest.approx(3.0)


def test_joint_target_needs_both_and_misses_count_as_failures():
    r = le.evaluate([trial(), trial(dx=1.5), trial(dyaw=7), trial(missing=True)])
    assert r["within_target"]["count"] == 1 and r["within_target"]["of"] == 4 and r["missed"] == 1


def test_good_but_few_trials_do_not_show_the_target_is_met():
    assert le.evaluate([trial() for _ in range(8)])["verdict"].startswith("NOT SHOWN")
    assert le.evaluate(many())["verdict"].startswith("MEETS")
    assert le.evaluate(many(dx=1.2))["verdict"].startswith("DOES NOT MEET")


def test_all_trials_in_one_corner_do_not_cover_the_workspace():
    v = le.evaluate([trial(x=150, y=-80) for _ in range(60)])["verdict"]
    assert v.startswith("NOT SHOWN") and "region" in v


def test_missing_yaw_is_a_failure_not_a_pass():
    t = [le.Trial(t.true_xy, t.true_yaw, t.meas_xy, None) for t in many()]
    assert le.evaluate(t)["within_target"]["count"] == 0


# ------------------------------------------------------------ command line
def cli(*a, ok=True):
    r = subprocess.run([sys.executable, "scripts/table_calibration.py", *map(str, a)], cwd=ROOT, capture_output=True, text=True)
    assert (r.returncode == 0) is ok, r.stdout + r.stderr
    return r.stdout + r.stderr


@pytest.fixture
def files(tmp_path):
    (tmp_path / "intr.json").write_text(json.dumps({"valid": True, "intrinsics": K.__dict__}))
    with open(tmp_path / "pts.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["role", "u", "v", "x_mm", "y_mm"])
        for role, pts in (("fit", GRID), ("check", HOLD)):
            for (u, v), (x, y) in zip(CAM.project(pts), pts):
                w.writerow([role, u, v, x, y])
    return tmp_path


def test_cli_fit_then_displacement_check(files):
    out = files / "cal.json"
    text = cli("fit", "--intrinsics", files / "intr.json", "--points", files / "pts.csv", "--out", out, "--source", "synthetic")
    assert "VALID" in text and out.exists()
    marks = np.array([[70, -150], [70, 170], [330, -150], [330, 170]], float)
    for name, cam in (("ref", CAM), ("same", CAM), ("moved", SynthCam(centre=(208.0, 10.0, 600.0)))):
        (files / f"{name}.json").write_text(json.dumps({str(i): list(p) for i, p in enumerate(cam.project(marks))}))
    assert "OK" in cli("moved", "--cal", out, "--reference", files / "ref.json", "--seen", files / "same.json")
    assert "CAMERA_MOVED" in cli("moved", "--cal", out, "--reference", files / "ref.json", "--seen", files / "moved.json", ok=False)


def test_cli_does_not_save_an_invalid_calibration(files):
    t = (files / "pts.csv").read_text().splitlines()
    (files / "pts.csv").write_text("\n".join(t[:9]) + "\n")
    out = files / "cal.json"
    cli("fit", "--intrinsics", files / "intr.json", "--points", files / "pts.csv", "--out", out, "--source", "synthetic", ok=False)
    assert not out.exists()


def test_cli_refuses_invalid_intrinsics(files):
    (files / "intr.json").write_text(json.dumps({"valid": False, "problems": ["x"], "intrinsics": K.__dict__}))
    cli("fit", "--intrinsics", files / "intr.json", "--points", files / "pts.csv", "--out", files / "c.json", "--source", "synthetic", ok=False)


def test_cli_evaluate_reports_blank_measurements_as_missed(files):
    p = files / "trials.csv"
    p.write_text("true_x_mm,true_y_mm,true_yaw_deg,meas_x_mm,meas_y_mm,meas_yaw_deg\n200,0,10,200.5,0,11\n210,5,20,,,\n")
    r = json.loads(cli("evaluate", "--trials", p))
    assert r["missed"] == 1 and r["within_target"]["of"] == 2


# ------------------------------------------------------------ capture + annotate tools
def test_annotator_lists_serves_and_saves(tmp_path):
    sys.path.insert(0, str(ROOT / "scripts"))
    import annotate
    (tmp_path / "images").mkdir()
    (tmp_path / "images" / "s__1.jpg").write_bytes(b"x")
    srv = annotate.make_server(tmp_path, 0)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    url = f"http://127.0.0.1:{srv.server_address[1]}"
    try:
        assert json.loads(urllib.request.urlopen(url + "/list").read()) == [{"stem": "s__1", "boxes": None}]
        assert urllib.request.urlopen(url + "/image/s__1").read() == b"x"
        urllib.request.urlopen(url + "/label/s__1", data=b"[[0.1,0.1,0.2,0.3]]")
        assert json.loads(urllib.request.urlopen(url + "/list").read())[0]["boxes"][0] == pytest.approx([0.1, 0.1, 0.2, 0.3])
        for path, body in (("/label/..%2Fevil", b"[]"), ("/label/s__1", b"[[0,0,9,9]]"), ("/label/s__1", b"{")):
            with pytest.raises(urllib.error.HTTPError):
                urllib.request.urlopen(url + path, data=body)
        with pytest.raises(urllib.error.HTTPError):
            urllib.request.urlopen(url + "/image/..%2F..%2Fetc")
    finally:
        srv.shutdown()
        srv.server_close()


def test_capture_tool_records_metadata_using_a_stand_in_camera(tmp_path):
    b = tmp_path / "bin"
    b.mkdir()
    (b / "rpicam-still").write_text('#!/bin/bash\nwhile [ "$1" != --output ]; do shift; done; echo fake > "$2"\n')
    (b / "pgrep").write_text("#!/bin/bash\nexit 1\n")
    for f in b.iterdir():
        f.chmod(0o755)
    r = subprocess.run([sys.executable, "scripts/capture_dataset.py", "--session", "t1", "--notes", "n", "--root", str(tmp_path / "d")],
                       cwd=ROOT, input="\n\nq\n", text=True, capture_output=True, env={"PATH": f"{b}:/usr/bin:/bin", "HOME": str(tmp_path)})
    assert r.returncode == 0, r.stderr
    rows = [json.loads(x) for x in (tmp_path / "d" / "captures.jsonl").read_text().splitlines()]
    assert len(rows) == 2 and all((tmp_path / "d" / "images" / x["image"]).exists() for x in rows)


def test_cli_structure_separates_bias_from_noise(files):
    from tests.test_temporal import simulate
    p = files / "frames.csv"
    with open(p, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["placement", "captured_s", "true_x_mm", "true_y_mm", "meas_x_mm", "meas_y_mm"])
        for s in simulate(bias=(2.0, 0.0), sigma=0.3):
            w.writerow([s.placement, s.captured_s, *s.true_xy, *s.meas_xy])
    r = json.loads(cli("structure", "--frames", p))
    assert r["bias"]["mm"][0] == pytest.approx(2.0, abs=0.1) and "systematic" in r["dominant"]
