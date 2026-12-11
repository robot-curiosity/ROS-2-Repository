"""Tests for dataset capture metadata and detector evaluation (synthetic)."""
import json
import os
import random

import pytest

from trash_vision import dataset_logic as dl
from trash_vision import capture_dataset as cd
from trash_vision import eval_detector as ed

BG = dl.BACKGROUND


def box(cx, cy, w=0.1, h=0.1):
    return dl.cxcywh_to_xyxy(cx, cy, w, h)


# ---------------------------------------------------------------- capture

def test_default_metadata_has_every_field():
    meta = dl.default_metadata(surface='grass', distance_m='0.4')
    assert set(meta) == set(dl.METADATA_FIELDS)
    assert meta['surface'] == 'grass'
    assert meta['distance_m'] == 0.4
    assert meta['litter_type'] == ''


def test_update_metadata_aliases_and_errors():
    meta = dl.default_metadata()
    meta = dl.update_metadata(meta, {'litter': 'can', 'dist': '0.5',
                                     'light': 'shade'})
    assert meta['litter_type'] == 'can'
    assert meta['distance_m'] == 0.5
    assert meta['lighting'] == 'shade'
    assert dl.update_metadata(meta, {'distance': ''})['distance_m'] is None
    with pytest.raises(ValueError):
        dl.update_metadata(meta, {'colour': 'red'})
    with pytest.raises(ValueError):
        dl.update_metadata(meta, {'distance': '-1'})
    with pytest.raises(ValueError):
        dl.update_metadata(meta, {'distance': 'near'})


def test_parse_command():
    assert dl.parse_command('\n') == ('save', {})
    assert dl.parse_command(' q ') == ('quit', {})
    assert dl.parse_command('litter=bottle distance=0.5') == (
        'set', {'litter': 'bottle', 'distance': '0.5'})
    assert dl.parse_command('surface=sand note=half buried, wet') == (
        'set', {'surface': 'sand', 'note': 'half buried, wet'})
    with pytest.raises(ValueError):
        dl.parse_command('hello')


def test_interval_due_and_names():
    assert not dl.interval_due(None, 5.0, 0)
    assert dl.interval_due(None, 5.0, 2.0)
    assert not dl.interval_due(4.0, 5.0, 2.0)
    assert dl.interval_due(3.0, 5.0, 2.0)
    assert dl.frame_name('20261211_101500', 7) == '20261211_101500_00007'


class FakeFrame:
    shape = (480, 640, 3)


def test_session_writes_image_and_metadata(tmp_path):
    written = []

    def writer(path, frame, quality):
        written.append((path, quality))
        with open(path, 'wb') as f:
            f.write(b'jpg')
        return True

    session = cd.Session(str(tmp_path), 'tcp://cam', 90, writer)
    meta = dl.default_metadata(surface='grass', litter_type='can',
                               distance_m=0.4, note='test')
    image = session.save(FakeFrame(), meta)
    assert os.path.exists(image)
    assert written[0][1] == 90
    name = os.path.splitext(os.path.basename(image))[0]
    with open(os.path.join(session.meta, name + '.json')) as f:
        record = json.load(f)
    assert record['surface'] == 'grass'
    assert record['litter_type'] == 'can'
    assert record['distance_m'] == 0.4
    assert record['width'] == 640 and record['height'] == 480
    assert record['image'] == os.path.join('images', name + '.jpg')
    assert record['source'] == 'tcp://cam'


def test_session_failed_write_raises(tmp_path):
    session = cd.Session(str(tmp_path), 'x', 90, lambda *a: False)
    with pytest.raises(OSError):
        session.save(FakeFrame(), dl.default_metadata())
    assert session.saved == 0


def test_capture_never_touches_mapping_or_network():
    here = os.path.dirname(dl.__file__)
    with open(os.path.join(here, 'capture_dataset.py')) as f:
        source = f.read()
    code = source.split('"""', 2)[2]  # skip the module docstring
    for word in ('mapping', 'requests', 'urllib', 'http', 'socket'):
        assert word not in code


def test_capture_source_from_yaml(tmp_path):
    cfg = tmp_path / 'robot.yaml'
    cfg.write_text('detector:\n  ros__parameters:\n'
                   '    camera_source: "tcp://1.2.3.4:8888"\n')
    assert cd.configured_source(str(cfg)) == 'tcp://1.2.3.4:8888'
    assert cd.configured_source(str(tmp_path / 'missing.yaml')) == ''


# ------------------------------------------------------------- evaluation

def test_parse_yolo_labels():
    text = '0 0.5 0.5 0.2 0.4\n\n1 0.1 0.1 0.1 0.1\n'
    out = dl.parse_yolo_labels(text)
    assert out[0][0] == 0
    assert out[0][1] == pytest.approx((0.4, 0.3, 0.6, 0.7))
    assert len(out) == 2
    pred = dl.parse_yolo_labels('2 0.5 0.5 0.2 0.2 0.83', with_conf=True)
    assert pred[0][0] == 2 and pred[0][1] == pytest.approx(0.83)
    poly = dl.parse_yolo_labels('0 0.1 0.2 0.3 0.2 0.3 0.4')
    assert poly[0][1] == pytest.approx((0.1, 0.2, 0.3, 0.4))
    with pytest.raises(ValueError, match='line 2'):
        dl.parse_yolo_labels('0 0.5 0.5 0.1 0.1\n0 0.5 x 0.1 0.1')
    with pytest.raises(ValueError):
        dl.parse_yolo_labels('0 0.5 0.5 0.1')


def test_iou():
    a = (0.0, 0.0, 1.0, 1.0)
    assert dl.iou(a, a) == pytest.approx(1.0)
    assert dl.iou(a, (2.0, 2.0, 3.0, 3.0)) == 0.0
    assert dl.iou(a, (0.5, 0.0, 1.5, 1.0)) == pytest.approx(1 / 3)
    assert dl.iou((0, 0, 0, 0), (0, 0, 0, 0)) == 0.0


def test_match_tp_confusion_fp_fn():
    truths = [(0, box(0.2, 0.2)), (1, box(0.5, 0.5)), (0, box(0.8, 0.8))]
    preds = [(0, 0.9, box(0.2, 0.2)),        # TP class 0
             (0, 0.7, box(0.5, 0.5)),        # class 1 seen as class 0
             (1, 0.6, box(0.1, 0.9)),        # nothing there
             (1, 0.2, box(0.8, 0.8))]        # below threshold
    pairs = dl.match_image(truths, preds, conf_threshold=0.5)
    assert sorted(pairs, key=str) == sorted(
        [(0, 0), (1, 0), (BG, 1), (0, BG)], key=str)


def test_each_truth_matched_once():
    truths = [(0, box(0.5, 0.5))]
    preds = [(0, 0.9, box(0.5, 0.5)), (0, 0.8, box(0.505, 0.5))]
    assert sorted(dl.match_image(truths, preds, 0.1), key=str) == sorted([
        (0, 0), (BG, 0)], key=str)


def test_metrics_and_report():
    counts = {(0, 0): 8, (0, BG): 2, (BG, 0): 2, (1, 1): 3, (1, 0): 1}
    m = dl.class_metrics(counts)
    assert m[0]['tp'] == 8 and m[0]['fp'] == 3 and m[0]['fn'] == 2
    assert m[0]['precision'] == pytest.approx(8 / 11)
    assert m[0]['recall'] == pytest.approx(0.8)
    assert m[1]['recall'] == pytest.approx(0.75)
    assert m[1]['precision'] == pytest.approx(1.0)
    assert m['all']['tp'] == 11
    report = dl.format_report(counts, names=['can', 'bottle'],
                              conf_threshold=0.4)
    assert 'can' in report and 'bottle' in report and 'ALL' in report
    assert 'confusion' in report
    rows = [r for r in report.splitlines() if r.startswith('can ')]
    assert rows[-1].split() == ['can', '8', '0', '2']


def _synthetic(seed=1, n=60):
    """Truths of 2 classes; good detections ~0.6-0.95, clutter ~0.05-0.5."""
    rng = random.Random(seed)
    images = []
    for _ in range(n):
        truths, preds = [], []
        for _k in range(rng.randint(0, 3)):
            cls = rng.randint(0, 1)
            cx, cy = rng.uniform(0.1, 0.9), rng.uniform(0.1, 0.9)
            truths.append((cls, box(cx, cy)))
            if rng.random() < 0.9:
                preds.append((cls, rng.uniform(0.6, 0.95),
                              box(cx + rng.uniform(-0.01, 0.01), cy)))
        for _k in range(rng.randint(0, 2)):
            preds.append((rng.randint(0, 1), rng.uniform(0.05, 0.5),
                          box(rng.uniform(0, 1), rng.uniform(0, 1), 0.02)))
        images.append((truths, preds))
    return images


def test_best_threshold_separates_clutter():
    best, f1, sweep = dl.best_threshold(_synthetic())
    assert 0.5 <= best <= 0.6
    assert f1 > 0.9
    assert len(sweep) == len(dl.DEFAULT_THRESHOLDS)
    low = [s for s in sweep if s[0] == 0.05][0]
    assert low[1] < sweep[-1][1] or low[3] < f1  # clutter hurts at 0.05


def test_best_threshold_tie_goes_high():
    images = [([(0, box(0.5, 0.5))], [(0, 0.9, box(0.5, 0.5))])]
    best, f1, _ = dl.best_threshold(images, thresholds=(0.1, 0.5, 0.8))
    assert best == 0.8 and f1 == pytest.approx(1.0)


def test_eval_cli_with_prediction_files(tmp_path, capsys):
    images = tmp_path / 'set' / 'images'
    labels = tmp_path / 'set' / 'labels'
    preds = tmp_path / 'preds'
    for d in (images, labels, preds):
        d.mkdir(parents=True)
    (images / 'a.jpg').write_bytes(b'x')
    (images / 'b.jpg').write_bytes(b'x')
    (labels / 'a.txt').write_text('0 0.5 0.5 0.2 0.2\n')
    (preds / 'a.txt').write_text('0 0.5 0.5 0.2 0.2 0.8\n'
                                 '1 0.1 0.1 0.05 0.05 0.3\n')
    names = tmp_path / 'data.yaml'
    names.write_text('names:\n  0: can\n  1: bottle\n')
    code = ed.main(['--images', str(images), '--predictions', str(preds),
                    '--names', str(names), '--conf', '0.2'])
    out = capsys.readouterr().out
    assert code == 0
    assert '2 images (1 with litter)' in out
    assert 'bottle' in out
    assert 'best F1 1.000 at confidence 0.80' in out
    assert 'detector.confidence: 0.80' in out


def test_eval_cli_bad_label(tmp_path, capsys):
    (tmp_path / 'a.png').write_bytes(b'x')
    (tmp_path / 'a.txt').write_text('0 nope\n')
    code = ed.main(['--images', str(tmp_path), '--predictions',
                    str(tmp_path)])
    assert code == 2
    assert 'a.txt' in capsys.readouterr().out
