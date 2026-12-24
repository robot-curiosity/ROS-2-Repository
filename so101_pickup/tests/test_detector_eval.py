"""Detector comparison on synthetic fixtures with known answers: metrics, split, groups, failures, report, refusals."""
import json
import subprocess
from pathlib import Path

import pytest

from so101_pickup import detector_eval as ev

ROOT = Path(__file__).resolve().parents[1]
OBJ = (0.40, 0.40, 0.50, 0.55)
FP_BOX = (0.05, 0.05, 0.15, 0.15)


def fixture_set(n_sessions=8, per=4):
    """Per session: 2 images with one object each ('correct'), 2 clean images ('false_positive')."""
    truth, tags = {}, {}
    for s in range(n_sessions):
        for i in range(per):
            stem = f"2026120{s % 10}-s{s}__img{i}"
            truth[stem] = [OBJ] if i < 2 else []
            tags[stem] = "correct" if i < 2 else "false_positive"
    return truth, tags


def model_a(truth):      # finds every object at 0.9; one false alarm at 0.62 on every clean image
    return {s: ([[*OBJ, 0.9]] if t else [[*FP_BOX, 0.62]]) for s, t in truth.items()}


def model_b(truth):      # finds objects only on img0 at 0.5; a weak 0.3 false alarm everywhere
    return {s: ([[*OBJ, 0.5]] if s.endswith("img0") else []) + [[*FP_BOX, 0.3]] for s, t in truth.items()}


def test_counts_are_exact():
    truth, _ = fixture_set()
    a = ev.counts(truth, model_a(truth), 0.45)
    assert (a["tp"], a["fp"], a["fn"]) == (16, 16, 0) and a["precision"] == 0.5 and a["recall"] == 1.0
    assert a["fp_per_image"] == 0.5 and a["image_confusion"] == {"trash_detected": 16, "trash_missed": 0,
                                                                 "clean_false_alarm": 16, "clean_quiet": 0}
    b = ev.counts(truth, model_b(truth), 0.45)
    assert (b["tp"], b["fp"], b["fn"]) == (8, 0, 8) and b["precision"] == 1.0 and b["recall"] == 0.5
    assert abs(b["f1"] - 2 / 3) < 1e-9 and b["image_confusion"]["trash_missed"] == 8
    b2 = ev.counts(truth, model_b(truth), 0.25)
    assert b2["fp"] == 32 and b2["fp_per_image"] == 1.0                       # threshold matters


def test_sweep_and_best_threshold():
    truth, _ = fixture_set()
    rows = ev.sweep(truth, model_a(truth))
    assert [r["conf"] for r in rows] == ev.THRESHOLDS
    assert all(r["recall"] == 1.0 for r in rows if r["conf"] <= 0.9) and rows[-1]["recall"] == 0.0
    best = ev.best_f1(rows)
    assert best["f1"] == 1.0 and 0.6 < best["conf"] <= 0.9                    # above the false alarms, below the hits


def test_confidence_distribution_separates_hits_and_false_alarms():
    truth, _ = fixture_set()
    d = ev.confidence_distribution(truth, model_a(truth))
    assert sum(d["true_positive"]) == 16 and sum(d["false_positive"]) == 16
    assert d["true_positive"][18] == 16 and d["false_positive"][12] == 16     # 0.90-0.95 and 0.60-0.65 bins


def test_wilson_interval():
    assert ev.wilson(0, 0) is None
    lo, hi = ev.wilson(8, 10)
    assert lo < 0.8 < hi and 0.4 < lo < 0.5 and 0.9 < hi < 0.98


def test_groups_flag_small_samples_and_report_clean_false_alarms():
    truth, tags = fixture_set()
    g = ev.by_group(truth, model_a(truth), tags, 0.45)
    assert g["correct"]["recall"] == 1.0 and g["correct"]["sample"].startswith("INSUFFICIENT")
    assert g["false_positive"]["fp_per_clean_image"] == 1.0 and "only false alarms" in g["false_positive"]["sample"]
    big = {f"x{i}__{j}": [OBJ, OBJ] for i in range(30) for j in range(1)}
    assert ev.by_group(big, {}, {s: "g" for s in big}, 0.45)["g"]["sample"] == "ok"


def test_failures_rank_worst_first():
    truth, _ = fixture_set(2)
    f = ev.failures(truth, model_b(truth), 0.25)
    assert f["fp_total"] == 8 and f["fn_total"] == 2 and all(x["conf"] == 0.3 for x in f["false_positives"])
    assert all(x["best_overlap_conf"] is None for x in f["false_negatives"])
    f = ev.failures(truth, model_b(truth), 0.6)              # the 0.5 hits now count as misses with a near-score
    assert f["fn_total"] == 4 and f["false_negatives"][0]["best_overlap_conf"] == 0.5


def test_split_is_by_session_frozen_and_never_reassigned(tmp_path):
    p = tmp_path / "split.json"
    s = ev.update_split(p, [f"s{i}" for i in range(8)])
    assert s["heldout"] == ["s3", "s7"] and len(s["dev"]) == 6
    s2 = ev.update_split(p, ["s0", "a-new", "s9", "s10", "s11"])                # new names sort before/after old ones
    assert set(s2["heldout"]) >= {"s3", "s7"} and set(s2["dev"]) >= set(s["dev"])
    assert len(s2["history"]) == 2 and set(s2["dev"]).isdisjoint(s2["heldout"])
    truth = {"s3__a": [], "s0__b": []}
    assert list(ev.select(truth, s2, "heldout")) == ["s3__a"] and list(ev.select(truth, s2, "dev")) == ["s0__b"]


SYSPY = "/usr/bin/python3"      # the dashboard's interpreter: has Pillow for failure images and curves


@pytest.fixture
def dataset_dir(tmp_path):
    truth, tags = fixture_set()
    root = tmp_path / "hn"
    for d in ("images", "labels", "meta"):
        (root / d).mkdir(parents=True)
    stems = [*truth, "20261209-s9__unlabelled"]
    subprocess.run([SYSPY, "-c", "import sys; from PIL import Image\nfor i, s in enumerate(sys.argv[2:]): "
                    "Image.new('RGB', (64, 36), (i * 7 % 255, 90, 120)).save(f'{sys.argv[1]}/{s}.jpg')", root / "images", *stems],
                   check=True)
    for stem, boxes in truth.items():
        (root / "labels" / f"{stem}.txt").write_text("".join(f"0 {(a + c) / 2} {(b + d) / 2} {c - a} {d - b}\n" for a, b, c, d in boxes))
        (root / "meta" / f"{stem}.json").write_text(json.dumps({"tag": tags[stem]}))
    pa, pb = tmp_path / "a.json", tmp_path / "b.json"
    pa.write_text(json.dumps(model_a(truth)))
    pb.write_text(json.dumps(model_b(truth)))
    (tmp_path / "tags.csv").write_text("stem,scene,category\n20261200-s0__img0,,paper\n20261200-s0__img2,,cables\n")
    return root, pa, pb, tmp_path


def run(*args):
    return subprocess.run([SYSPY, str(ROOT / "scripts/compare_detectors.py"), *map(str, args)], capture_output=True, text=True)


def test_end_to_end_report_from_saved_predictions(dataset_dir):
    root, pa, pb, tmp = dataset_dir
    out = tmp / "report"
    filt = tmp / "f.json"
    filt.write_text(json.dumps({"regions": [{"name": "corner", "kind": "robot", "polygon": [[0, 0], [0.2, 0], [0.2, 0.2], [0, 0.2]]}]}))
    r = run("--root", root, "--preds", f"trash_dataset={pa}", "--preds", f"taco={pb}", "--split", tmp / "split.json",
            "--tags", tmp / "tags.csv", "--filter", filt, "--out", out)
    assert r.returncode == 0, r.stderr
    res = json.loads((out / "report.json").read_text())
    split = json.loads((tmp / "split.json").read_text())
    assert res["set"] == "dev" and not set(res["sessions"]) & set(split["heldout"]) and res["unlabelled_skipped"] == 1
    a, b = res["models"]["trash_dataset"], res["models"]["taco"]
    assert a["raw"]["recall"] == 1.0 and a["raw"]["precision"] == 0.5 and b["raw"]["recall"] == 0.5
    assert a["filtered"]["precision"] == 1.0 and a["filtered"]["true_objects_rejected"] == 0      # corner mask removes FPs only
    assert a["by_category"]["paper"]["objects"] == 1 and "cables" in a["by_category"]
    assert any("labelled objects" in w for w in res["warnings"])
    md = (out / "REPORT.md").read_text()
    for part in ("Image-level confusion", "Across thresholds", "Confidence distributions", "By scene", "By object category",
                 "INSUFFICIENT", "Raw versus filtered"):
        assert part in md
    assert (out / "curves.png").exists() and len(list((out / "failures").glob("*.jpg"))) == len(a["failure_images"]) + len(b["failure_images"])
    assert run("--root", root, "--preds", f"x={pa}", "--split", tmp / "split.json", "--set", "heldout", "--out", tmp / "r2").returncode == 2
    r = run("--root", root, "--preds", f"x={pa}", "--split", tmp / "split.json", "--set", "heldout", "--confirm-heldout", "--out", tmp / "r3")
    assert r.returncode == 0 and set(json.loads((tmp / "r3/report.json").read_text())["sessions"]) <= set(split["heldout"])
    assert run("--root", root, "--preds", f"x={pa}", "--split", tmp / "split.json", "--out", out).returncode != 0   # never overwrites
