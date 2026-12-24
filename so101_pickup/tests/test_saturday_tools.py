"""Calibration point join (Saturday), hard-negative export; no camera, no Docker."""
import importlib.util
import json
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]


def load(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / "scripts" / f"{name}.py")
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


tcal, hn = load("table_calibration"), load("hard_negatives")
LAYOUT = [{"id": "0", "x_mm": "150", "y_mm": "-50", "role": "fit"}, {"id": "1", "x_mm": "200", "y_mm": "50", "role": "check"},
          {"id": "2", "x_mm": "250", "y_mm": "0", "role": "fit"}]


def test_points_join_by_marker_id_and_report_unseen():
    rows, missing = tcal.join_points({"1": [10.0, 20.0], "0": [1.0, 2.0]}, LAYOUT)
    assert [(r["id"], r["role"], r["u"], r["x_mm"]) for r in rows] == [(0, "fit", 1.0, 150.0), (1, "check", 10.0, 200.0)]
    assert missing == [2]


@pytest.mark.parametrize("marks,layout,why", [
    ({"7": [1, 1]}, LAYOUT, "not in the layout"),
    ({}, LAYOUT + [LAYOUT[0]], "twice"),
    ({}, [{**LAYOUT[0], "role": "test"}], "role")])
def test_points_join_refuses_ambiguous_input(marks, layout, why):
    with pytest.raises(ValueError, match=why):
        tcal.join_points(marks, layout)


def test_hard_negative_status_and_export_keep_real_trash_boxes(tmp_path):
    root = tmp_path / "hn"
    for sub in ("images", "labels", "meta"):
        (root / sub).mkdir(parents=True)
    for i, (session, tag, label) in enumerate([("d1", "false_positive", ""), ("d1", "false_positive", "0 0.5 0.5 0.1 0.1\n"),
                                               ("d2", "missed", "0 0.2 0.2 0.1 0.1\n"), ("d2", "no_trash", None)]):
        stem = f"{session}__{tag}-{i}"
        (root / "images" / f"{stem}.jpg").write_bytes(b"\xff\xd8" + bytes([i]))
        (root / "meta" / f"{stem}.json").write_text(json.dumps({"tag": tag}))
        if label is not None:
            (root / "labels" / f"{stem}.txt").write_text(label)
    s = hn.status(root)
    assert s["images"] == 4 and s["unlabelled"] == 1 and s["background_images"] == 1 and s["by_tag"]["false_positive"] == 2
    out = hn.export(root, tmp_path / "out", val_every=2)
    assert out["train"] == 2 and out["val"] == 1 and out["val_sessions"] == ["d2"] and out["skipped_unlabelled"] == 1
    labels = {p.stem: p.read_text() for p in (tmp_path / "out" / "labels").rglob("*.txt")}
    assert labels["d1__false_positive-0"] == "" and labels["d1__false_positive-1"].startswith("0 0.5")
    with pytest.raises(SystemExit):
        hn.export(root, tmp_path / "out", 2)                       # never into a non-empty folder
