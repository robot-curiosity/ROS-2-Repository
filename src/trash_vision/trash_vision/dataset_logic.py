"""Dataset capture metadata and detector evaluation (pure Python, no ROS).

Capture side: per-frame metadata (surface, lighting, litter type, distance,
note) and the ``key=value`` commands typed at the ``capture_dataset`` prompt.

Evaluation side: YOLO label parsing, IoU matching of predictions to ground
truth, per-class precision/recall/F1, a confusion table, and the confidence
threshold that maximizes F1. Matching follows the usual detection rule: each
prediction (highest confidence first) takes the unmatched ground-truth box it
overlaps most with IoU >= ``iou_threshold``, whatever its class; same class is
a true positive, a different class is a class confusion, an unmatched
prediction is a false positive on ``background`` and an unmatched ground-truth
box is a miss.
"""
import math

METADATA_FIELDS = ('surface', 'lighting', 'litter_type', 'distance_m', 'note')
FIELD_ALIASES = {
    'litter': 'litter_type',
    'type': 'litter_type',
    'distance': 'distance_m',
    'dist': 'distance_m',
    'light': 'lighting',
}
BACKGROUND = 'background'
DEFAULT_IOU = 0.5
DEFAULT_THRESHOLDS = tuple(round(0.05 * i, 2) for i in range(1, 20))


# ---------------------------------------------------------------- capture

def default_metadata(**values):
    """Metadata dict with every field; unknown values are empty strings."""
    meta = {name: '' for name in METADATA_FIELDS}
    meta['distance_m'] = None
    for key, value in values.items():
        if value is not None:
            meta = update_metadata(meta, {key: value})
    return meta


def _parse_distance(value):
    if value in (None, ''):
        return None
    distance = float(value)
    if not math.isfinite(distance) or distance < 0:
        raise ValueError('distance must be a number >= 0 (metres)')
    return distance


def update_metadata(meta, changes):
    """Return a copy of ``meta`` with ``changes`` (aliases allowed) applied."""
    out = dict(meta)
    for key, value in changes.items():
        name = FIELD_ALIASES.get(key, key)
        if name not in METADATA_FIELDS:
            raise ValueError('unknown field %r (use %s)'
                             % (key, ', '.join(METADATA_FIELDS)))
        if name == 'distance_m':
            out[name] = _parse_distance(value)
        else:
            out[name] = str(value).strip()
    return out


def parse_command(line):
    """Parse one prompt line.

    Returns ``('save', {})`` for an empty line, ``('quit', {})`` for ``q``,
    ``('set', changes)`` for ``key=value`` words (``note=`` takes the rest
    of the line, spaces included). Raises ValueError otherwise.
    """
    text = line.strip()
    if not text:
        return 'save', {}
    if text.lower() in ('q', 'quit', 'exit'):
        return 'quit', {}
    changes = {}
    rest = text
    while rest:
        if '=' not in rest.split(' ', 1)[0]:
            raise ValueError('expected key=value, got %r' % rest.split()[0])
        key, value = rest.split('=', 1)
        key = key.strip().lower()
        if FIELD_ALIASES.get(key, key) == 'note':
            changes[key] = value.strip()
            break
        if ' ' in value:
            value, rest = value.split(' ', 1)
            rest = rest.strip()
        else:
            rest = ''
        changes[key] = value
    return 'set', changes


def frame_name(session, index):
    """Base file name of frame ``index`` in ``session`` (no extension)."""
    return '%s_%05d' % (session, int(index))


def frame_record(meta, image_file, width, height, stamp, source):
    """The JSON object saved next to one captured frame."""
    record = {name: meta.get(name) for name in METADATA_FIELDS}
    record.update({
        'image': image_file,
        'width': int(width),
        'height': int(height),
        'time': stamp,
        'source': source,
    })
    return record


def interval_due(last_save, now, interval_s):
    """True if an interval capture is due (interval_s <= 0 disables)."""
    if interval_s <= 0:
        return False
    return last_save is None or now - last_save >= interval_s


# ------------------------------------------------------------- evaluation

def parse_yolo_labels(text, with_conf=False):
    """Parse YOLO txt lines ``cls cx cy w h [conf]`` (normalized).

    Returns a list of ``(cls, (x1, y1, x2, y2))`` or, with ``with_conf``,
    ``(cls, conf, box)``. Blank lines are skipped; a malformed line raises
    ValueError naming its line number. Segmentation polygons (more than six
    values) are reduced to their bounding box.
    """
    out = []
    for number, line in enumerate(text.splitlines(), 1):
        parts = line.split()
        if not parts:
            continue
        try:
            cls = int(float(parts[0]))
            values = [float(p) for p in parts[1:]]
        except ValueError:
            raise ValueError('line %d: not numbers: %r' % (number, line))
        conf = 1.0
        if with_conf and len(values) == 5:
            conf = values.pop()
        if len(values) == 4:
            box = cxcywh_to_xyxy(*values)
        elif len(values) >= 6 and len(values) % 2 == 0:
            xs, ys = values[0::2], values[1::2]
            box = (min(xs), min(ys), max(xs), max(ys))
        else:
            raise ValueError('line %d: expected cls cx cy w h%s: %r'
                             % (number, ' [conf]' if with_conf else '', line))
        if cls < 0:
            raise ValueError('line %d: negative class id' % number)
        out.append((cls, conf, box) if with_conf else (cls, box))
    return out


def cxcywh_to_xyxy(cx, cy, w, h):
    """Centre/size box to corner box."""
    return (cx - w / 2.0, cy - h / 2.0, cx + w / 2.0, cy + h / 2.0)


def iou(a, b):
    """Intersection over union of two (x1, y1, x2, y2) boxes."""
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    area_a = max(0.0, a[2] - a[0]) * max(0.0, a[3] - a[1])
    area_b = max(0.0, b[2] - b[0]) * max(0.0, b[3] - b[1])
    union = area_a + area_b - inter
    return inter / union if union > 0 else 0.0


def match_image(truths, predictions, conf_threshold,
                iou_threshold=DEFAULT_IOU):
    """Pair predictions with ground truth for one image.

    ``truths``: list of (cls, box); ``predictions``: list of (cls, conf,
    box). Returns a list of ``(true_cls, pred_cls)`` where either side may
    be BACKGROUND (missed box or false detection).
    """
    preds = sorted((p for p in predictions if p[1] >= conf_threshold),
                   key=lambda p: -p[1])
    used = [False] * len(truths)
    pairs = []
    for pred_cls, _conf, pbox in preds:
        best, best_iou = -1, iou_threshold
        for i, (_tcls, tbox) in enumerate(truths):
            if used[i]:
                continue
            overlap = iou(pbox, tbox)
            if overlap >= best_iou:
                best, best_iou = i, overlap
        if best < 0:
            pairs.append((BACKGROUND, pred_cls))
        else:
            used[best] = True
            pairs.append((truths[best][0], pred_cls))
    for i, (tcls, _tbox) in enumerate(truths):
        if not used[i]:
            pairs.append((tcls, BACKGROUND))
    return pairs


def confusion(images, conf_threshold, iou_threshold=DEFAULT_IOU):
    """Confusion counts ``{(true, pred): n}`` over ``images``.

    ``images`` is an iterable of (truths, predictions) per image.
    """
    counts = {}
    for truths, predictions in images:
        for pair in match_image(truths, predictions, conf_threshold,
                                iou_threshold):
            counts[pair] = counts.get(pair, 0) + 1
    return counts


def _ratio(num, den):
    return num / den if den else 0.0


def _f1(precision, recall):
    s = precision + recall
    return 2 * precision * recall / s if s else 0.0


def class_metrics(counts):
    """Per-class tp/fp/fn/precision/recall/f1 from confusion counts.

    Adds an ``all`` entry with the totals (micro average).
    """
    classes = sorted({c for pair in counts for c in pair if c != BACKGROUND},
                     key=str)
    result = {}
    totals = {'tp': 0, 'fp': 0, 'fn': 0}
    for cls in classes:
        tp = counts.get((cls, cls), 0)
        fp = sum(n for (t, p), n in counts.items() if p == cls and t != cls)
        fn = sum(n for (t, p), n in counts.items() if t == cls and p != cls)
        result[cls] = _with_rates(tp, fp, fn)
        totals['tp'] += tp
        totals['fp'] += fp
        totals['fn'] += fn
    result['all'] = _with_rates(totals['tp'], totals['fp'], totals['fn'])
    return result


def _with_rates(tp, fp, fn):
    precision = _ratio(tp, tp + fp)
    recall = _ratio(tp, tp + fn)
    return {'tp': tp, 'fp': fp, 'fn': fn, 'precision': precision,
            'recall': recall, 'f1': _f1(precision, recall)}


def best_threshold(images, thresholds=DEFAULT_THRESHOLDS,
                   iou_threshold=DEFAULT_IOU):
    """Return ``(threshold, f1, sweep)`` maximizing overall (micro) F1.

    ``sweep`` lists ``(threshold, precision, recall, f1)``. Ties go to the
    higher threshold (fewer false detections for the same F1).
    """
    images = list(images)
    sweep = []
    best = (None, -1.0)
    for thr in sorted(thresholds):
        m = class_metrics(confusion(images, thr, iou_threshold))['all']
        sweep.append((thr, m['precision'], m['recall'], m['f1']))
        if m['f1'] >= best[1]:
            best = (thr, m['f1'])
    return best[0], max(best[1], 0.0), sweep


def class_name(names, cls):
    """Readable name of class id ``cls`` (BACKGROUND stays as is)."""
    if cls == BACKGROUND:
        return BACKGROUND
    if isinstance(names, dict):
        return str(names.get(cls, cls))
    if names and 0 <= cls < len(names):
        return str(names[cls])
    return str(cls)


def format_report(counts, names=None, conf_threshold=None):
    """Plain-text precision/recall table plus confusion table."""
    metrics = class_metrics(counts)
    lines = []
    if conf_threshold is not None:
        lines.append('confidence threshold %.2f' % conf_threshold)
    lines.append('%-16s %5s %5s %5s %9s %7s %6s'
                 % ('class', 'TP', 'FP', 'FN', 'precision', 'recall', 'F1'))
    for cls, m in metrics.items():
        label = 'ALL' if cls == 'all' else class_name(names, cls)
        lines.append('%-16s %5d %5d %5d %9.3f %7.3f %6.3f'
                     % (label[:16], m['tp'], m['fp'], m['fn'],
                        m['precision'], m['recall'], m['f1']))
    labels = [c for c in metrics if c != 'all'] + [BACKGROUND]
    width = max([10] + [len(class_name(names, c)) for c in labels]) + 1
    lines.append('')
    lines.append('confusion (rows = true, columns = predicted)')
    lines.append(''.ljust(width) + ''.join(
        class_name(names, c)[:width - 1].rjust(width) for c in labels))
    for t in labels:
        lines.append(class_name(names, t)[:width - 1].ljust(width) + ''.join(
            str(counts.get((t, p), 0) if (t, p) != (BACKGROUND, BACKGROUND)
                else '-').rjust(width) for p in labels))
    return '\n'.join(lines)
