"""Console script: score a detector on a folder of YOLO-labelled images.

  ros2 run trash_vision eval_detector --model ~/best_ncnn_model \\
      --images ~/curiosity_dataset/test/images [--labels DIR] [--iou 0.5]

Labels are YOLO txt files with the image's base name (``cls cx cy w h``,
normalized). The default label folder is the image folder with ``images``
replaced by ``labels`` (the YOLO layout), else the image folder itself. An
image without a label file counts as having no litter. Instead of
``--model`` you can pass ``--predictions DIR`` with YOLO txt files that
have a confidence column (``yolo predict save_txt=True save_conf=True``).
Prints precision, recall and F1 per class and a confusion table at
``--conf`` (default: detector.confidence in robot.yaml), then the
confidence threshold that maximizes F1 and the table at that threshold.
"""
import argparse
import glob
import os
import sys

import yaml

from trash_vision import dataset_logic as dl
from trash_vision.hardware_check import default_config_path

IMAGE_EXTENSIONS = ('.jpg', '.jpeg', '.png', '.bmp')


def list_images(folder):
    """Sorted image paths in ``folder``."""
    return sorted(p for p in glob.glob(os.path.join(folder, '*'))
                  if p.lower().endswith(IMAGE_EXTENSIONS))


def default_label_dir(image_dir):
    """YOLO layout: .../images -> .../labels if it exists, else image_dir."""
    head, tail = os.path.split(os.path.normpath(image_dir))
    if tail == 'images':
        candidate = os.path.join(head, 'labels')
        if os.path.isdir(candidate):
            return candidate
    return image_dir


def read_txt(folder, image_path, with_conf=False):
    """Parsed YOLO txt for ``image_path`` in ``folder`` ([] if missing)."""
    base = os.path.splitext(os.path.basename(image_path))[0]
    path = os.path.join(folder, base + '.txt')
    if not os.path.exists(path):
        return []
    with open(path, encoding='utf-8') as f:
        try:
            return dl.parse_yolo_labels(f.read(), with_conf=with_conf)
        except ValueError as exc:
            raise ValueError('%s: %s' % (path, exc))


def load_names(path):
    """Class names from a YOLO data.yaml (``names:`` list or dict)."""
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    names = data.get('names', data)
    if isinstance(names, dict):
        return {int(k): str(v) for k, v in names.items()}
    return [str(n) for n in names]


def configured_confidence(config_path):
    """``detector.confidence`` from robot.yaml, default 0.40."""
    try:
        with open(config_path, encoding='utf-8') as f:
            config = yaml.safe_load(f) or {}
        return float(config['detector']['ros__parameters']['confidence'])
    except (OSError, yaml.YAMLError, KeyError, TypeError, ValueError):
        return 0.40


class ModelPredictor:
    """Runs an ultralytics model; returns (cls, conf, xyxy normalized)."""

    def __init__(self, model_path, imgsz):
        """Load the model (ultralytics imported here, not at module load)."""
        from ultralytics import YOLO
        self.model = YOLO(model_path, task='detect')
        self.imgsz = imgsz
        self.names = getattr(self.model, 'names', None)

    def __call__(self, image_path):
        """Predictions for one image at a very low confidence."""
        result = self.model.predict(image_path, conf=0.01, imgsz=self.imgsz,
                                    verbose=False)[0]
        boxes = result.boxes
        out = []
        for cls, conf, box in zip(boxes.cls.tolist(), boxes.conf.tolist(),
                                  boxes.xyxyn.tolist()):
            out.append((int(cls), float(conf), tuple(box)))
        if result.names:
            self.names = result.names
        return out


def build_parser():
    """Command-line options."""
    p = argparse.ArgumentParser(
        description='Precision, recall, confusion table and best confidence '
        'threshold for a detector on YOLO-labelled images.')
    p.add_argument('--images', required=True, help='folder of images')
    p.add_argument('--labels', default=None, help='folder of YOLO txt labels')
    source = p.add_mutually_exclusive_group(required=True)
    source.add_argument('--model', help='YOLO model (.pt, .onnx or NCNN dir)')
    source.add_argument('--predictions',
                        help='folder of YOLO txt predictions with confidence')
    p.add_argument('--names', default=None,
                   help='data.yaml with class names (default: from the model)')
    p.add_argument('--conf', type=float, default=None,
                   help='threshold for the first table (default: '
                   'detector.confidence in robot.yaml)')
    p.add_argument('--iou', type=float, default=dl.DEFAULT_IOU,
                   help='IoU for a match')
    p.add_argument('--imgsz', type=int, default=640, help='model input size')
    p.add_argument('--config', default=None, help='path to robot.yaml')
    return p


def main(argv=None):
    """Evaluate; return an exit code."""
    args = build_parser().parse_args(argv)
    images = list_images(args.images)
    if not images:
        print('error: no images in %s' % args.images)
        return 2
    label_dir = args.labels or default_label_dir(args.images)
    conf = args.conf if args.conf is not None else configured_confidence(
        args.config or default_config_path())
    names = load_names(args.names) if args.names else None
    predictor = None
    if args.model:
        predictor = ModelPredictor(os.path.expanduser(args.model), args.imgsz)
    data = []
    labelled = 0
    try:
        for path in images:
            truths = read_txt(label_dir, path)
            labelled += bool(truths)
            if predictor is not None:
                preds = predictor(path)
            else:
                preds = read_txt(args.predictions, path, with_conf=True)
            data.append((truths, preds))
    except ValueError as exc:
        print('error: %s' % exc)
        return 2
    if names is None and predictor is not None:
        names = predictor.names
    print('%d images (%d with litter), labels from %s, IoU %.2f'
          % (len(images), labelled, label_dir, args.iou))
    print()
    print(dl.format_report(dl.confusion(data, conf, args.iou), names, conf))
    best, f1, sweep = dl.best_threshold(data, iou_threshold=args.iou)
    print()
    print('threshold  precision  recall     F1')
    for thr, prec, rec, f in sweep:
        print('%9.2f  %9.3f  %6.3f  %5.3f%s'
              % (thr, prec, rec, f, '  <- best' if thr == best else ''))
    print()
    print('best F1 %.3f at confidence %.2f' % (f1, best))
    if best != conf:
        print(dl.format_report(dl.confusion(data, best, args.iou), names,
                               best))
        print('to use it: detector.confidence: %.2f in robot.yaml' % best)
    return 0


def run():
    """Console script entry point."""
    sys.exit(main())


if __name__ == '__main__':
    run()
