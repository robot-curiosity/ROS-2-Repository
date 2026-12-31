#!/usr/bin/env python3
"""How well does item_outline.py find the direction of a bottle? Real photos with hand-drawn outlines (COCO val2017), turned to random angles.

  bench_angle.py ANNOTATIONS_ZIP MODEL.tflite [IMAGE_DIR]

ANNOTATIONS_ZIP: https://s3.amazonaws.com/images.cocodataset.org/annotations/annotations_trainval2017.zip (250 MB). Pictures are
fetched into IMAGE_DIR as needed. These are mostly whole bottles in kitchens, NOT our camera and NOT crushed ones: it ranks methods.
"""
import json
import sys
import time
import urllib.request
import zipfile
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import item_outline as io  # noqa: E402
from so101_pickup.item_angle import MIN_RATIO, angle_between, axis_of_outline, axis_of_segments  # noqa: E402

TURNS, SIDE = 3, 700


def bottles(path):
    d = json.loads(zipfile.ZipFile(path).read("annotations/instances_val2017.json"))
    size = {i["id"]: i for i in d["images"]}
    bottle = next(c["id"] for c in d["categories"] if c["name"] == "bottle")
    for a in d["annotations"]:
        if a["category_id"] != bottle or a["iscrowd"] or len(a["segmentation"]) != 1:
            continue
        (x, y, w, h), im = a["bbox"], size[a["image_id"]]
        p = np.array(a["segmentation"][0]).reshape(-1, 2)
        _, length, width = axis_of_outline(p)
        if max(w, h) >= 110 and min(x, y) >= 3 and x + w <= im["width"] - 3 and y + h <= im["height"] - 3 and length >= 1.6 * width:
            yield im["file_name"], p


def main():
    net, folder = io.load_model(sys.argv[2]), Path(sys.argv[3] if len(sys.argv) > 3 else "coco_bottles")
    folder.mkdir(exist_ok=True)
    rng, off, ms = np.random.default_rng(1), {"box": [], "edges": [], "outline": [], "both agree": []}, {"edges": [], "outline": []}
    for name, p in bottles(sys.argv[1]):
        if not (folder / name).exists():
            urllib.request.urlretrieve(f"https://s3.amazonaws.com/images.cocodataset.org/val2017/{name}", folder / name)
        photo = cv2.imread(str(folder / name))
        for _ in range(TURNS):
            c = p.mean(0)
            m = cv2.getRotationMatrix2D(tuple(map(float, c)), rng.uniform(0, 360), 1.0)
            m[:, 2] += SIDE / 2 - c
            img, q = cv2.warpAffine(photo, m, (SIDE, SIDE), borderMode=cv2.BORDER_REPLICATE), p @ m[:, :2].T + m[:, 2]
            truth, size = axis_of_outline(q)[0], np.ptp(q, axis=0)
            box = np.r_[q.min(0), q.max(0)] + rng.normal(0, 0.03 * size.max(), 4)
            t0 = time.perf_counter()
            e = axis_of_segments(io.edges(img, box))
            t1 = time.perf_counter()
            o = io.outline(img, box, net)
            t2 = time.perf_counter()
            ms["edges"].append(t1 - t0)
            ms["outline"].append(t2 - t1)
            if o is not None:
                axis, length, width = axis_of_outline(o)
                o = axis if length >= MIN_RATIO * width else None
            off["box"].append(angle_between(0.0 if size[0] > size[1] else 90.0, truth))
            off["edges"].append(np.nan if e is None else angle_between(e, truth))
            off["outline"].append(np.nan if o is None else angle_between(o, truth))
            if e is not None and o is not None and angle_between(e, o) < 20:
                off["both agree"].append(off["outline"][-1])
    n = len(off["box"])
    print(f"{n} pictures of {n // TURNS} bottles")
    for k, v in off.items():
        v = np.array(v)
        got = v[~np.isnan(v)]
        print(f"{k:11s} answered {len(got) / n:4.0%}  of those: median {np.median(got):4.1f} deg, within 10: {np.mean(got <= 10):4.0%}, "
              f"within 20: {np.mean(got <= 20):4.0%}, over 45: {np.mean(got > 45):4.1%}"
              + (f"  ({1000 * np.median(ms[k]):.0f} ms)" if k in ms else ""))


if __name__ == "__main__":
    main()
