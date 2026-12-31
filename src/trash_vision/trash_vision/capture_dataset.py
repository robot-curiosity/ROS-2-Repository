"""Console script: save camera frames with metadata for a training dataset.

  ros2 run trash_vision capture_dataset --surface grass --lighting sun \\
      --litter can --distance 0.4 [--interval 2] [--out ~/curiosity_dataset]

Stop the detector first (the camera stream takes one client). Frames go to
``<out>/<session>/images/<name>.jpg`` with ``<out>/<session>/meta/<name>.json``
(surface, lighting, litter_type, distance_m, note, size, time, source).
Nothing is uploaded anywhere and ``detector.mapping_enabled`` is not read or
changed. At the prompt: Enter saves a frame, ``key=value`` changes metadata
(e.g. ``litter=bottle distance=0.5`` or ``note=half buried``), ``q`` quits.
With ``--interval`` a frame is also saved every N seconds.
"""
import argparse
import datetime
import json
import os
import select
import sys
import time

import yaml

from trash_vision import dataset_logic as dl
from trash_vision.frame_grabber import FrameGrabber
from trash_vision.hardware_check import default_config_path


def configured_source(config_path):
    """``detector.camera_source`` from robot.yaml, or '' if unreadable."""
    try:
        with open(config_path, encoding='utf-8') as f:
            config = yaml.safe_load(f) or {}
        return str(config['detector']['ros__parameters']['camera_source'])
    except (OSError, yaml.YAMLError, KeyError, TypeError):
        return ''


def build_parser():
    """Command-line options."""
    p = argparse.ArgumentParser(
        description='Save camera frames plus metadata JSON for a dataset. '
        'Stop the detector first. No upload.')
    p.add_argument('--source', default=None,
                   help='camera URL or device (default: detector.camera_source'
                   ' in robot.yaml)')
    p.add_argument('--config', default=None, help='path to robot.yaml')
    p.add_argument('--out', default='~/curiosity_dataset',
                   help='output folder (a session subfolder is created)')
    p.add_argument('--interval', type=float, default=0.0,
                   help='also save a frame every N seconds (0 = Enter only)')
    p.add_argument('--count', type=int, default=0,
                   help='stop after this many frames (0 = until q/Ctrl-C)')
    p.add_argument('--surface', default='', help='e.g. grass, concrete, sand')
    p.add_argument('--lighting', default='', help='e.g. sun, shade, overcast')
    p.add_argument('--litter', default='', help='litter type in view')
    p.add_argument('--distance', default=None,
                   help='distance to the litter in metres')
    p.add_argument('--note', default='', help='free text')
    p.add_argument('--quality', type=int, default=95, help='JPEG quality')
    return p


class Session:
    """Writes frames and metadata into one session folder."""

    def __init__(self, root, source, quality, writer, now=None):
        """Create ``root/<YYYYmmdd_HHMMSS>/images`` and ``meta``."""
        now = now or datetime.datetime.now()
        self.name = now.strftime('%Y%m%d_%H%M%S')
        self.path = os.path.join(os.path.expanduser(root), self.name)
        self.images = os.path.join(self.path, 'images')
        self.meta = os.path.join(self.path, 'meta')
        os.makedirs(self.images, exist_ok=True)
        os.makedirs(self.meta, exist_ok=True)
        self.source = source
        self.quality = quality
        self.writer = writer
        self.saved = 0

    def save(self, frame, meta):
        """Write one frame and its JSON; return the image path."""
        self.saved += 1
        name = dl.frame_name(self.name, self.saved)
        image_path = os.path.join(self.images, name + '.jpg')
        if not self.writer(image_path, frame, self.quality):
            self.saved -= 1
            raise OSError('could not write %s' % image_path)
        height, width = frame.shape[:2]
        record = dl.frame_record(
            meta, os.path.relpath(image_path, self.path), width, height,
            datetime.datetime.now().isoformat(timespec='seconds'),
            self.source)
        with open(os.path.join(self.meta, name + '.json'), 'w',
                  encoding='utf-8') as f:
            json.dump(record, f, indent=1)
        return image_path


def _jpeg_writer(cv2):
    def write(path, frame, quality):
        return cv2.imwrite(path, frame, [cv2.IMWRITE_JPEG_QUALITY, quality])
    return write


def _newest_frame(grabber, timeout_s=3.0):
    end = time.monotonic() + timeout_s
    while time.monotonic() < end:
        item = grabber.latest.take()
        if item is not None:
            return item[0]
        time.sleep(0.02)
    return None


def main(argv=None):
    """Run the capture loop; return an exit code."""
    args = build_parser().parse_args(argv)
    try:
        meta = dl.default_metadata(
            surface=args.surface, lighting=args.lighting,
            litter_type=args.litter, distance_m=args.distance,
            note=args.note)
    except ValueError as exc:
        print('error: %s' % exc)
        return 2
    source = args.source or configured_source(
        args.config or default_config_path())
    if not source:
        print('error: no camera source; pass --source or set '
              'detector.camera_source in robot.yaml')
        return 2
    import cv2
    capture = cv2.VideoCapture(int(source) if source.isdigit() else source)
    if not capture.isOpened():
        print('error: cannot open camera %s (is the detector still '
              'running?)' % source)
        return 1
    grabber = FrameGrabber(capture.read)
    grabber.start()
    session = Session(args.out, source, args.quality, _jpeg_writer(cv2))
    print('saving to %s' % session.path)
    print('metadata: %s' % json.dumps(meta))
    print('Enter = save, key=value = change metadata, q = quit')
    last_save = None
    try:
        while not args.count or session.saved < args.count:
            save = False
            if select.select([sys.stdin], [], [], 0.1)[0]:
                line = sys.stdin.readline()
                if line == '':
                    break
                try:
                    action, changes = dl.parse_command(line)
                    if action == 'set':
                        meta = dl.update_metadata(meta, changes)
                        print('metadata: %s' % json.dumps(meta))
                except ValueError as exc:
                    print('error: %s' % exc)
                    continue
                if action == 'quit':
                    break
                save = action == 'save'
            now = time.monotonic()
            if dl.interval_due(last_save, now, args.interval):
                save = True
            if not save:
                continue
            frame = _newest_frame(grabber)
            if frame is None:
                print('warning: no frame from the camera')
                continue
            last_save = now
            print('saved %s' % session.save(frame, meta))
    except KeyboardInterrupt:
        pass
    finally:
        grabber.stop()
        capture.release()
    print('%d frames in %s' % (session.saved, session.path))
    return 0


def run():
    """Console script entry point."""
    sys.exit(main())


if __name__ == '__main__':
    run()
