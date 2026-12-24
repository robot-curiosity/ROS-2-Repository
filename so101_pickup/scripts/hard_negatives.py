#!/usr/bin/env python3
"""False-positive (hard-negative) samples saved from the dashboard: progress, and export for training.

  python3 scripts/hard_negatives.py status   [--root ~/so101-data/hard_negatives]
  python3 scripts/hard_negatives.py export   --out DIR [--root ...] [--val-every 5]

Workflow (docs/HARD_NEGATIVES.md): dashboard "Save sample" -> label every image blind in
`scripts/annotate.py --root ROOT --port 8093` (box the real trash; "No trash" for none) -> export.
Export writes a YOLO folder (images/{train,val}, labels/{train,val}) of LABELLED images only:
a false-positive picture whose label is empty becomes a background image that teaches the model
"nothing here"; real trash in the same picture keeps its box, so it is not taught away.
Validation is split by capture session, never by random picture, so near-duplicates do not leak.
"""
import argparse
import json
import shutil
import sys
from collections import Counter
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from so101_pickup import dataset  # noqa: E402

DEFAULT = Path.home() / "so101-data" / "hard_negatives"


def tag_of(root: Path, stem: str) -> str:
    p = root / "meta" / f"{stem}.json"
    try:
        return json.loads(p.read_text()).get("tag", "unknown")
    except (OSError, ValueError):
        return "no meta"


def status(root: Path) -> dict:
    s = dataset.scan(root)
    tags = Counter(tag_of(root, st) for st in [*s.labelled, *s.unlabelled])
    lab = Counter(tag_of(root, st) for st in s.labelled)
    return {"root": str(root), "images": len(s.labelled) + len(s.unlabelled), "labelled": len(s.labelled),
            "unlabelled": len(s.unlabelled), "by_tag": dict(tags), "labelled_by_tag": dict(lab),
            "background_images": sum(1 for v in s.labelled.values() if not v),
            "objects": sum(map(len, s.labelled.values())), "errors": s.errors}


def export(root: Path, out: Path, val_every: int) -> dict:
    s = dataset.scan(root)
    if s.errors:
        sys.exit("fix the dataset first:\n  " + "\n  ".join(s.errors))
    if out.exists() and any(out.iterdir()):
        sys.exit(f"{out} is not empty")
    sessions = sorted({st.split("__", 1)[0] for st in s.labelled})
    val = {x for i, x in enumerate(sessions) if val_every and i % val_every == val_every - 1}
    n = Counter()
    for stem, boxes in s.labelled.items():
        part = "val" if stem.split("__", 1)[0] in val else "train"
        for sub in ("images", "labels"):
            (out / sub / part).mkdir(parents=True, exist_ok=True)
        shutil.copy2(root / "images" / f"{stem}.jpg", out / "images" / part / f"{stem}.jpg")
        (out / "labels" / part / f"{stem}.txt").write_text(
            "".join(f"0 {(a + c) / 2:.6f} {(b + d) / 2:.6f} {c - a:.6f} {d - b:.6f}\n" for a, b, c, d in boxes))
        n[part] += 1
    (out / "data.yaml").write_text(f"path: {out}\ntrain: images/train\nval: images/val\nnames:\n  0: trash\n")
    return {"out": str(out), "train": n["train"], "val": n["val"], "val_sessions": sorted(val),
            "skipped_unlabelled": len(s.unlabelled)}


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["status", "export"])
    ap.add_argument("--root", type=Path, default=DEFAULT)
    ap.add_argument("--out", type=Path)
    ap.add_argument("--val-every", type=int, default=5, help="every Nth capture session goes to validation (0 = none)")
    a = ap.parse_args()
    if a.cmd == "status":
        print(json.dumps(status(a.root), indent=1))
    else:
        if not a.out:
            ap.error("export needs --out")
        print(json.dumps(export(a.root, a.out, a.val_every), indent=1))
