"""Labelled-data handling and detector scoring (used only once real labels exist)."""
import pytest

from so101_pickup import dataset as ds


def item(root, name, label="0 0.5 0.5 0.2 0.2\n", session="s1"):
    (root / "images").mkdir(exist_ok=True)
    (root / "labels").mkdir(exist_ok=True)
    (root / "images" / f"{session}__{name}.jpg").write_bytes(b"jpg" + name.encode())
    if label is not None:
        (root / "labels" / f"{session}__{name}.txt").write_text(label)


def test_unlabelled_image_is_different_from_labelled_empty(tmp_path):
    item(tmp_path, "a", label="")
    item(tmp_path, "b", label=None)
    s = ds.scan(tmp_path)
    assert s.labelled["s1__a"] == [] and s.unlabelled == ["s1__b"]


@pytest.mark.parametrize("label", ["0 0.5 0.5 0.2", "0 1.5 0.5 0.2 0.2", "1 0.5 0.5 0.2 0.2", "0 0.5 0.5 0 0.2",
                                   "0 nan 0.5 0.2 0.2", "0 0.95 0.5 0.2 0.2", "x"])
def test_bad_label_lines_are_errors(tmp_path, label):
    item(tmp_path, "a", label=label)
    assert ds.scan(tmp_path).errors


def test_duplicate_images_are_reported(tmp_path):
    item(tmp_path, "a")
    item(tmp_path, "b")
    (tmp_path / "images" / "s1__b.jpg").write_bytes((tmp_path / "images" / "s1__a.jpg").read_bytes())
    assert any("duplicate" in e for e in ds.scan(tmp_path).errors)


BOX, FAR = (0.4, 0.4, 0.6, 0.6), (0.1, 0.1, 0.2, 0.2)


def test_perfect_detector_scores_one():
    r = ds.score({"a": [BOX], "b": []}, {"a": [(*BOX, 0.9)], "b": []})
    assert r["precision"] == r["recall"] == r["ap50"] == 1.0


def test_misses_false_alarms_and_double_detections_are_counted():
    r = ds.score({"a": [BOX, FAR], "b": []}, {"a": [(*BOX, 0.9), (*BOX, 0.8)], "b": [(*FAR, 0.7)]})
    assert (r["tp"], r["fp"], r["fn"]) == (1, 2, 1)
    assert r["ap50"] == pytest.approx(0.5)


def test_scoring_refuses_missing_predictions_and_empty_ground_truth():
    with pytest.raises(ValueError):
        ds.score({"a": [BOX]}, {})
    with pytest.raises(ValueError):
        ds.score({}, {})
    with pytest.raises(ValueError):
        ds.score({"a": []}, {"a": []})


def shifted(b, dx, conf=0.9):
    return (b[0] + dx, b[1], b[2] + dx, b[3], conf)


def test_map50_95_penalises_loose_boxes_that_map50_accepts():
    # 0.2 wide box shifted by 0.04: IoU = 0.16/0.24 = 0.667 -> matches at 0.50..0.65 = 4 of 10 thresholds
    r = ds.score({"a": [BOX]}, {"a": [shifted(BOX, 0.04)]})
    assert r["ap50"] == 1.0 and r["ap50_95"] == pytest.approx(0.4)


def test_localization_and_centre_errors_are_in_pixels_of_matched_boxes_only():
    r = ds.score({"a": [BOX, FAR]}, {"a": [shifted(BOX, 0.01)]}, image_size=(640, 480))
    assert r["centre_error_px"]["mean"] == pytest.approx(6.4)
    assert r["box_edge_error_px"]["mean"] == pytest.approx(3.2)     # x edges 6.4, y edges 0
    assert r["matched_iou"]["mean"] == pytest.approx(0.19 / 0.21)
    assert r["centre_error_px"]["n"] == 1 and r["fn"] == 1


def test_no_matches_gives_no_localization_error_rather_than_zero():
    r = ds.score({"a": [BOX]}, {"a": []})
    assert r["centre_error_px"] is None and r["recall"] == 0.0 and r["precision"] is None


def test_operating_threshold_affects_counts_but_not_ap():
    r = ds.score({"a": [BOX]}, {"a": [(*BOX, 0.9), (*FAR, 0.3)]}, conf=0.45)
    assert r["fp"] == 0 and r["ap50"] == 1.0
    assert ds.score({"a": [BOX]}, {"a": [(*BOX, 0.9), (*FAR, 0.3)]}, conf=0.25)["fp"] == 1


@pytest.mark.parametrize("stem", ["../evil", "s1__missing", "", "a/b"])
def test_labels_are_only_written_for_existing_images(tmp_path, stem):
    item(tmp_path, "a", label=None)
    with pytest.raises(ValueError):
        ds.write_label(tmp_path, stem, [])


def test_written_label_roundtrips_and_previous_version_is_kept(tmp_path):
    item(tmp_path, "a", label=None)
    ds.write_label(tmp_path, "s1__a", [BOX])
    assert ds.scan(tmp_path).labelled["s1__a"][0] == pytest.approx(BOX)
    ds.write_label(tmp_path, "s1__a", [])
    assert ds.scan(tmp_path).labelled["s1__a"] == []
    assert len(list((tmp_path / "labels_history").iterdir())) == 1
