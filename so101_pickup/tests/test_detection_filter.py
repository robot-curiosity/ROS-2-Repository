"""Detection filter: every rule, rejected boxes keep their reason, nothing depends on colour, labelled-set effect."""
import json

import pytest

from so101_pickup import detection_filter as dfl

W, H = 640, 480


def box(x1, y1, x2, y2, conf=0.9):
    return {"x1": x1, "y1": y1, "x2": x2, "y2": y2, "conf": conf}


def run(cfg, dets, locate=None):
    return dfl.DetectionFilter(cfg).apply(dets, W, H, locate)


def only(**kw):
    """Config with every rule off except the ones named."""
    rules = kw.pop("rules")
    on = {k: k in rules for k in dfl.REASONS}
    return dfl.FilterConfig(enabled=on, **kw)


def test_confidence_threshold_keeps_rejected_boxes_with_a_reason():
    out, n = run(only(rules={"confidence"}, min_confidence=0.5), [box(10, 10, 60, 60, 0.4), box(100, 100, 150, 150, 0.6)])
    assert [d["accepted"] for d in out] == [False, True] and out[0]["reasons"] == ["confidence"]
    assert n["raw"] == 2 and n["accepted"] == 1 and n["confidence"] == 1


def test_box_size_limits():
    out, _ = run(only(rules={"size"}), [box(10, 10, 14, 60), box(0, 0, 600, 100), box(100, 100, 150, 150)])
    assert [d["accepted"] for d in out] == [False, False, True]


ARM = {"name": "arm", "kind": "robot", "polygon": [[0.0, 0.5], [0.3, 0.5], [0.3, 1.0], [0.0, 1.0]]}


def test_robot_self_mask_rejects_boxes_mostly_on_the_arm_only():
    cfg = only(rules={"robot"}, regions=[ARM])
    on_arm = box(20, 260, 150, 460)              # entirely inside
    beside = box(160, 300, 260, 400)             # 30 % inside (x 160-192 of 160-260)
    away = box(400, 100, 460, 160)
    out, n = run(cfg, [on_arm, beside, away])
    assert [d["accepted"] for d in out] == [False, True, True] and out[0]["reasons"] == ["robot"] and n["robot"] == 1


def test_no_rule_looks_at_colour():
    # The filter never receives pixels, so yellow trash and the yellow arm can only differ by WHERE they are.
    import inspect
    assert set(inspect.signature(dfl.DetectionFilter.apply).parameters) == {"self", "dets", "w", "h", "locate"}
    out, _ = run(dfl.FilterConfig(regions=[ARM], temporal=False), [box(400, 100, 460, 160, 0.9)])
    assert out[0]["accepted"]


def test_exclusion_region_overlap_threshold_is_per_region():
    strict = {"name": "bench", "polygon": [[0.5, 0], [1, 0], [1, 0.5], [0.5, 0.5]], "min_overlap": 0.25}
    out, _ = run(only(rules={"region"}, regions=[strict]), [box(280, 50, 360, 130)])   # 50 % inside
    assert out[0]["reasons"] == ["region"]
    out, _ = run(only(rules={"region"}, regions=[{**strict, "enabled": False}]), [box(280, 50, 360, 130)])
    assert out[0]["accepted"]


def test_workspace_uses_the_floor_contact_point_and_calibration_policy():
    seen = []

    def locate(u, v):
        seen.append((u, v))
        return {"x_mm": 500.0 if u > 320 else 200.0, "y_mm": 0.0}
    out, _ = run(only(rules={"workspace"}), [box(100, 100, 140, 200), box(400, 100, 440, 200)], locate)
    assert [d["accepted"] for d in out] == [True, False] and seen[0] == (120, 200)       # bottom centre, not centre
    no_cal = lambda u, v: {"problem": "not calibrated"}  # noqa: E731
    assert run(only(rules={"workspace"}), [box(1, 1, 50, 50)], no_cal)[0][0]["accepted"]
    strict = only(rules={"workspace"}, workspace={"require_calibration": True})
    assert run(strict, [box(1, 1, 50, 50)], no_cal)[0][0]["reasons"] == ["workspace"]


def test_temporal_rule_needs_repeated_sightings_and_drops_flicker():
    f = dfl.DetectionFilter(only(rules={"temporal"}, min_hits=3, window=5))
    steady = box(100, 100, 150, 150)
    verdicts = [f.apply([steady], W, H)[0][0]["accepted"] for _ in range(4)]
    assert verdicts == [False, False, True, True]
    f = dfl.DetectionFilter(only(rules={"temporal"}, min_hits=3, window=5))
    flicker = [f.apply([box(100 + 200 * (i % 2), 100, 150 + 200 * (i % 2), 150)], W, H)[0][0]["accepted"] for i in range(6)]
    assert flicker == [False] * 4 + [True, True]          # each spot seen every other picture: 3 of 5 only from the 5th
    f = dfl.DetectionFilter(only(rules={"temporal"}, min_hits=3, window=3))
    jumping = [f.apply([box(60 * i, 100, 60 * i + 40, 140)], W, H)[0][0]["accepted"] for i in range(5)]
    assert not any(jumping)


def test_rejected_by_static_rule_does_not_build_temporal_history():
    f = dfl.DetectionFilter(only(rules={"temporal", "confidence"}, min_hits=2, window=3, min_confidence=0.5))
    for _ in range(3):
        f.apply([box(100, 100, 150, 150, 0.3)], W, H)
    assert not f.apply([box(100, 100, 150, 150, 0.9)], W, H)[0][0]["accepted"]


@pytest.mark.parametrize("bad", [
    {"regions": [{"name": "x", "polygon": [[0, 0], [1, 1]]}]},
    {"regions": [{"name": "x", "polygon": [[0, 0], [2, 0], [0, 2]]}]},
    {"regions": [{"name": "x", "polygon": [[0, 0], [1, 0], [0, 1]], "kind": "yellow"}]},
    {"min_confidence": 1.5}, {"min_hits": 6, "window": 5}, {"enabled": {"colour": True}}])
def test_bad_settings_are_refused(bad):
    with pytest.raises((ValueError, TypeError)):
        dfl.FilterConfig(**bad)


def test_save_load_roundtrip_and_missing_file(tmp_path):
    assert dfl.load(tmp_path / "none.json").min_confidence == 0.45
    c = dfl.FilterConfig(min_confidence=0.6, regions=[ARM])
    dfl.save(c, tmp_path / "f.json")
    back = dfl.load(tmp_path / "f.json")
    assert back.to_dict() == c.to_dict() and isinstance(back.regions[0], dfl.Region)
    assert json.loads((tmp_path / "f.json").read_text())["regions"][0]["kind"] == "robot"


def test_example_config_in_the_repo_is_valid():
    from pathlib import Path
    p = Path(__file__).resolve().parents[1] / "config" / "detection_filter.example.json"
    assert dfl.load(p).regions


def test_filter_effect_counts_real_trash_the_filter_would_hide():
    truth = {"a": [(0.05, 0.6, 0.15, 0.7)], "b": []}                    # real trash lying on the arm's region
    preds = {"a": [(0.05, 0.6, 0.15, 0.7, 0.9)], "b": [(0.05, 0.6, 0.2, 0.9, 0.8), (0.6, 0.1, 0.7, 0.2, 0.3)]}
    e = dfl.filter_effect(truth, preds, dfl.FilterConfig(regions=[ARM], min_confidence=0.45))
    assert e["true_objects_rejected"] == 1 and e["false_positives_removed"] == 2
    assert e["kept"] == {"a": [], "b": []} and e["by_reason"]["robot"] == 2 and e["by_reason"]["confidence"] == 1
