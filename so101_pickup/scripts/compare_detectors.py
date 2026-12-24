#!/usr/bin/env python3
"""Compare detectors on the same hand-labelled images. Offline: no camera, no servos, no training.

  python3 scripts/compare_detectors.py                       # dev set, both models, ~/so101-data/hard_negatives
  python3 scripts/compare_detectors.py --set heldout --confirm-heldout     # final check only; see below
  options: --root DIR  --model NAME=PATH (repeat)  --preds NAME=FILE (reuse saved predictions, no Docker)
           --conf 0.45  --filter FILE  --tags CSV  --split FILE  --out DIR

Writes REPORT.md, report.json, preds_<model>.json, curves.png and failures/*.jpg to --out
(default ~/so101-data/eval/reports/<time>). Labelled images only; unlabelled ones are counted and skipped.

Held-out set: capture sessions (the part of the image name before "__") are assigned once, in first-seen
order, every 4th to held-out, in ~/so101-data/eval/split.json; an assignment never changes. Tune thresholds and
filters on dev; look at held-out once, at the end. Dashboard samples form one session per day, so a held-out
session needs another capture day (or capture_dataset.py --session NAME).

Scenes and categories: scene = the dashboard tag in meta/ (false_positive, missed, correct, no_trash) unless the
tags CSV (stem,scene,category) says otherwise; category comes from that CSV only (per image, e.g. "paper",
"bottle cap", "arm", "cables"); labels themselves have one class, trash.
"""
import argparse
import csv
import json
import os
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from so101_pickup import dataset  # noqa: E402
from so101_pickup import detection_filter as dfl  # noqa: E402
from so101_pickup import detector_eval as ev  # noqa: E402

DATA = Path.home() / "so101-data"
MODELS = {"trash_dataset": Path.home() / "cleaning-robot/models/best_ncnn_model", "taco": Path.home() / "best_ncnn_model"}


def predict(model: Path, stems: list[str], root: Path) -> dict:
    """Run vision/predict_dataset.py in the throwaway container on a copy of exactly these images."""
    with tempfile.TemporaryDirectory(dir=DATA / "eval") as tmp:
        (Path(tmp) / "images").mkdir()
        for s in stems:
            shutil.copy2(root / "images" / f"{s}.jpg", Path(tmp) / "images" / f"{s}.jpg")
        r = subprocess.run([ROOT / "scripts" / "in_vision_container.sh", "predict_dataset.py"], capture_output=True, text=True,
                           env={**os.environ, "DATA": tmp, "MODEL": str(model.expanduser())})
    line = next((x for x in r.stdout.splitlines() if x.startswith("RESULT ")), None)
    if r.returncode or line is None:
        sys.exit(f"prediction failed for {model}:\n{r.stderr[-1500:]}")
    return json.loads(line[7:])


def groups_for(stems, root: Path, tags: Path | None):
    extra = {}
    if tags and tags.exists():
        extra = {r["stem"]: r for r in csv.DictReader(tags.open())}
    scene, cat = {}, {}
    for s in stems:
        m = root / "meta" / f"{s}.json"
        tag = json.loads(m.read_text()).get("tag", "untagged") if m.exists() else "untagged"
        scene[s] = (extra.get(s) or {}).get("scene") or tag
        cat[s] = (extra.get(s) or {}).get("category") or "unspecified"
    return scene, cat


def draw_failures(root: Path, out: Path, name: str, truth: dict, preds: dict, f: dict, conf: float):
    from PIL import Image, ImageDraw
    out.mkdir(parents=True, exist_ok=True)
    files = []
    for kind, items in (("fp", f["false_positives"]), ("fn", f["false_negatives"])):
        for i, x in enumerate(items):
            im = Image.open(root / "images" / f"{x['stem']}.jpg").convert("RGB")
            W, H = im.size
            g = ImageDraw.Draw(im)
            sc = lambda b: [b[0] * W, b[1] * H, b[2] * W, b[3] * H]  # noqa: E731
            for t in truth[x["stem"]]:
                g.rectangle(sc(t), outline=(60, 220, 90), width=3)                      # green: labelled trash
            for p in preds.get(x["stem"], []):
                if p[4] >= conf:
                    g.rectangle(sc(p), outline=(80, 150, 255), width=2)                 # blue: prediction kept
            g.rectangle(sc(x["box"]), outline=(255, 60, 60) if kind == "fp" else (255, 200, 0), width=4)
            c = x.get("conf", x.get("best_overlap_conf"))
            g.text((6, 6), f"{name} {kind.upper()} {'-' if c is None else f'{c:.2f}'} {x['stem']}", fill=(255, 255, 0))
            p = out / f"{name}_{kind}{i:02d}.jpg"
            im.save(p, quality=85)
            files.append(p.name)
    return files


def draw_curves(path: Path, sweeps: dict):
    from PIL import Image, ImageDraw
    W, H, m = 760, 380, 50
    im = Image.new("RGB", (W, H), "white")
    g = ImageDraw.Draw(im)
    g.rectangle([m, 20, W - 20, H - m], outline="black")
    xy = lambda c, v: (m + c * (W - 20 - m), H - m - v * (H - m - 20))  # noqa: E731
    for k in range(0, 11, 2):
        g.text((xy(k / 10, 0)[0] - 8, H - m + 6), f"{k / 10:.1f}", fill="black")
        g.text((14, xy(0, k / 10)[1] - 6), f"{k / 10:.1f}", fill="black")
    g.text((W // 2 - 60, H - 22), "confidence threshold", fill="black")
    colours = [(31, 119, 180), (214, 39, 40), (44, 160, 44), (148, 103, 189)]
    y = 26
    for (name, rows), col in zip(sweeps.items(), colours):
        for metric, width in (("precision", 1), ("recall", 2), ("f1", 4)):
            pts = [xy(r["conf"], r[metric]) for r in rows if r[metric] is not None]
            if len(pts) > 1:
                g.line(pts, fill=col, width=width)
        g.text((W - 250, y), f"{name}: thin P, medium R, thick F1", fill=col)
        y += 16
    im.save(path)


def fmt(v, d=2):
    return "-" if v is None else f"{v:.{d}f}" if isinstance(v, float) else str(v)


def report_md(res: dict) -> str:
    L = [f"# Detector comparison ({res['set']} set)", "",
         f"{res['created']}. Dataset `{res['root']}`. Operating threshold {res['conf']}. Labelled images {res['images']}, "
         f"labelled objects {res['objects']}, unlabelled skipped {res['unlabelled_skipped']}. Split `{res['split_file']}`.", ""]
    if res["warnings"]:
        L += ["**Sample size:** " + "; ".join(res["warnings"]), ""]
    L += ["## Summary at the operating threshold", "",
          "| Model | Precision (95 % CI) | Recall (95 % CI) | F1 | TP | FP | FN | FP / image | Best F1 (threshold) |", "|---|---|---|---|---|---|---|---|---|"]
    for n, m in res["models"].items():
        c, b = m["raw"], m["best_f1"]
        L.append(f"| {n} | {fmt(c['precision'])} {c['precision_ci95'] or ''} | {fmt(c['recall'])} {c['recall_ci95'] or ''} | {fmt(c['f1'])} | "
                 f"{c['tp']} | {c['fp']} | {c['fn']} | {fmt(c['fp_per_image'])} | {fmt(b and b['f1'])} ({fmt(b and b['conf'])}) |")
    L += ["", "Best-F1 thresholds are chosen on this set: on the dev set they are a suggestion, not a result.", "",
          "## Image-level confusion matrix (does the picture contain trash / did the model fire)", ""]
    for n, m in res["models"].items():
        cm = m["raw"]["image_confusion"]
        L += [f"**{n}**", "", "| | model fired | model quiet |", "|---|---|---|",
              f"| trash in picture | {cm['trash_detected']} | {cm['trash_missed']} |",
              f"| no trash | {cm['clean_false_alarm']} | {cm['clean_quiet']} |", ""]
    L += ["Box level (single class, no true negatives): TP / FP / FN are in the summary table.", "",
          "## Raw versus filtered (single-picture filter rules: confidence, size, regions)", ""]
    for n, m in res["models"].items():
        f = m.get("filtered")
        if f:
            L.append(f"- {n}: precision {fmt(m['raw']['precision'])} -> {fmt(f['precision'])}, recall {fmt(m['raw']['recall'])} -> "
                     f"{fmt(f['recall'])}, FP/image {fmt(m['raw']['fp_per_image'])} -> {fmt(f['fp_per_image'])}; "
                     f"real objects hidden by the filter: **{f['true_objects_rejected']}**; by reason {f['by_reason']}")
    if not any(m.get("filtered") for m in res["models"].values()):
        L.append("- no --filter given")
    L += ["", "## Across thresholds", "", "![curves](curves.png)", "",
          "| Threshold | " + " | ".join(f"{n} P / R / F1 / FP per image" for n in res["models"]) + " |",
          "|---|" + "---|" * len(res["models"])]
    for i, c in enumerate(ev.THRESHOLDS):
        L.append(f"| {c} | " + " | ".join(f"{fmt(m['sweep'][i]['precision'])} / {fmt(m['sweep'][i]['recall'])} / "
                                         f"{fmt(m['sweep'][i]['f1'])} / {fmt(m['sweep'][i]['fp_per_image'])}"
                                         for m in res["models"].values()) + " |")
    L += ["", "## Confidence distributions (predictions >= 0.05)", ""]
    for n, m in res["models"].items():
        d = m["confidence"]
        L.append(f"**{n}**: hits {d['tp_summary']}, false alarms {d['fp_summary']}")
        L += ["", "| bin | hits | false alarms |", "|---|---|---|"]
        L += [f"| {d['edges'][i]:.2f}-{d['edges'][i + 1]:.2f} | {a} | {b} |"
              for i, (a, b) in enumerate(zip(d["true_positive"], d["false_positive"])) if a or b]
        L.append("")
    for key, title in (("by_scene", "By scene"), ("by_category", "By object category")):
        L += [f"## {title} (at the operating threshold)", "",
              "| Group | Model | Images | Objects | P | R | F1 | FP / clean image | Sample |", "|---|---|---|---|---|---|---|---|---|"]
        for n, m in res["models"].items():
            for g, x in m[key].items():
                L.append(f"| {g} | {n} | {x['images']} | {x['objects']} | {fmt(x['precision'])} | {fmt(x['recall'])} | "
                         f"{fmt(x['f1'])} | {fmt(x['fp_per_clean_image'])} | {x['sample']} |")
        L.append("")
    L += ["## Example failures", "", "Green = labelled trash, blue = predictions kept, red = false positive, yellow = missed object.", ""]
    for n, m in res["models"].items():
        L.append(f"- {n}: {m['failures']['fp_total']} false positives, {m['failures']['fn_total']} missed; "
                 + ", ".join(f"[{x}](failures/{x})" for x in m["failure_images"]))
    return "\n".join(L) + "\n"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", type=Path, default=DATA / "hard_negatives")
    ap.add_argument("--model", action="append", default=[], help="NAME=PATH")
    ap.add_argument("--preds", action="append", default=[], help="NAME=FILE with saved predictions (skips Docker)")
    ap.add_argument("--set", choices=["dev", "heldout", "all"], default="dev")
    ap.add_argument("--confirm-heldout", action="store_true")
    ap.add_argument("--conf", type=float, default=0.45)
    ap.add_argument("--filter", type=Path)
    ap.add_argument("--tags", type=Path, default=DATA / "eval" / "tags.csv")
    ap.add_argument("--split", type=Path, default=DATA / "eval" / "split.json")
    ap.add_argument("--image-size", default="1280x720")
    ap.add_argument("--out", type=Path, default=DATA / "eval" / "reports" / time.strftime("%Y%m%d-%H%M%S"))
    a = ap.parse_args()
    if a.set == "heldout" and not a.confirm_heldout:
        ap.error("the held-out set is for the final check; add --confirm-heldout if that is what this is")
    if a.set == "all" and not a.confirm_heldout:
        ap.error("--set all includes the held-out set; add --confirm-heldout")
    s = dataset.scan(a.root)
    if s.errors:
        sys.exit("fix the dataset first:\n  " + "\n  ".join(s.errors))
    split = ev.update_split(a.split, {ev.session_of(x) for x in [*s.labelled, *s.unlabelled]})
    truth = s.labelled if a.set == "all" else ev.select(s.labelled, split, a.set)
    if not truth:
        sys.exit(f"no labelled images in the {a.set} set (sessions: dev {split['dev']}, held-out {split['heldout']})")
    a.out.mkdir(parents=True, exist_ok=False)
    size = tuple(int(v) for v in a.image_size.split("x"))
    cached = dict(x.split("=", 1) for x in a.preds)
    models = dict(x.split("=", 1) for x in a.model) or ({} if cached else {k: str(v) for k, v in MODELS.items()})
    preds = {n: {k: v for k, v in json.loads(Path(p).read_text()).items() if k in truth} for n, p in cached.items()}
    for n, path in models.items():
        (DATA / "eval").mkdir(parents=True, exist_ok=True)
        preds[n] = predict(Path(path), sorted(truth), a.root)
    for n, p in preds.items():
        missing = set(truth) - set(p)
        if missing:
            sys.exit(f"{n}: no predictions for {len(missing)} images, e.g. {sorted(missing)[:3]}")
        (a.out / f"preds_{n}.json").write_text(json.dumps(p))
    scene, cat = groups_for(truth, a.root, a.tags)
    n_obj = sum(map(len, truth.values()))
    warn = []
    if n_obj < ev.MIN_TOTAL_OBJECTS:
        warn.append(f"only {n_obj} labelled objects (aim for {ev.MIN_TOTAL_OBJECTS}+): treat every number as rough")
    if len(truth) < ev.MIN_IMAGES:
        warn.append(f"only {len(truth)} images (aim for {ev.MIN_IMAGES}+)")
    if not split["heldout"]:
        warn.append("no held-out session exists yet")
    res = {"created": time.strftime("%Y-%m-%d %H:%M"), "root": str(a.root), "set": a.set, "conf": a.conf, "images": len(truth),
           "objects": n_obj, "unlabelled_skipped": len(s.unlabelled), "split_file": str(a.split), "warnings": warn,
           "sessions": sorted({ev.session_of(x) for x in truth}), "models": {}}
    fcfg = dfl.load(a.filter) if a.filter else None
    sweeps = {}
    for n, p in preds.items():
        m = {"raw": ev.counts(truth, p, a.conf), "sweep": ev.sweep(truth, p), "confidence": ev.confidence_distribution(truth, p),
             "by_scene": ev.by_group(truth, p, scene, a.conf), "by_category": ev.by_group(truth, p, cat, a.conf),
             "failures": ev.failures(truth, p, a.conf)}
        m["best_f1"] = ev.best_f1(m["sweep"])
        if fcfg:
            eff = dfl.filter_effect(truth, p, fcfg, size)
            kept = {k: eff["kept"].get(k, []) for k in truth}
            m["filtered"] = {**ev.counts(truth, kept, a.conf), "true_objects_rejected": eff["true_objects_rejected"],
                             "false_positives_removed": eff["false_positives_removed"], "by_reason": eff["by_reason"]}
        m["failure_images"] = draw_failures(a.root, a.out / "failures", n, truth, p, m["failures"], a.conf)
        sweeps[n] = m["sweep"]
        res["models"][n] = m
    draw_curves(a.out / "curves.png", sweeps)
    (a.out / "report.json").write_text(json.dumps(res, indent=1))
    (a.out / "REPORT.md").write_text(report_md(res))
    print(f"{a.out / 'REPORT.md'}")
    for n, m in res["models"].items():
        c = m["raw"]
        print(f"  {n}: P {fmt(c['precision'])} R {fmt(c['recall'])} F1 {fmt(c['f1'])} FP/image {fmt(c['fp_per_image'])}")
    for w in warn:
        print("  WARNING:", w)


if __name__ == "__main__":
    main()
