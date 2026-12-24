"""Final study chart and local checksum archive."""

import csv
import hashlib
import json
from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def chart(folder):
    with (folder / "integrated.csv").open() as f:
        data = {r["group"]: r for r in csv.DictReader(f)}
    fig, ax = plt.subplots(figsize=(10, 4.3), layout="constrained")
    for i, (k, title) in enumerate(
        zip(
            ("offset5", "offset10", "shared5", "bias"),
            ("5 mm independent", "10 mm independent", "5 mm shared", "5 mm fixed bias"),
        )
    ):
        for b, color, delta in [(1, "#2657a6", -0.12), (3, "#007565", 0.12)]:
            r = data[f"{k}_{b}"]
            x, lo, hi = [float(r[key]) * 100 for key in ("rate", "lower", "upper")]
            ax.errorbar(
                x,
                i + delta,
                xerr=[[x - lo], [hi - x]],
                fmt="o",
                capsize=4,
                color=color,
                label=("One attempt" if b == 1 else "Up to three") if i == 0 else None,
            )
            ax.text(
                101,
                i + delta,
                r["pickups"] + "/150",
                va="center",
                fontsize=9,
                color=color,
            )
    ax.set(
        yticks=range(4),
        yticklabels=[
            "5 mm independent",
            "10 mm independent",
            "5 mm shared",
            "5 mm fixed bias",
        ],
        xlim=(74, 105),
        xticks=range(75, 101, 5),
        ylim=(3.5, -0.9),
        xlabel="Pickup success (%)",
    )
    ax.axvline(90, color="#b74022", ls="--", lw=1)
    ax.legend(loc="upper left", ncol=2, frameon=False)
    ax.set_title(
        "When does averaging five masks help?", loc="left", fontsize=16, weight="bold"
    )
    ax.spines[["top", "right", "left"]].set_visible(False)
    ax.grid(axis="x", alpha=0.15)
    fig.supxlabel(
        "150 matched scenes per condition. Bars show 95% Wilson intervals. Dashed line marks 90%.",
        fontsize=10,
    )
    with (folder / "integrated.png").open("xb") as f:
        fig.savefig(f, format="png", dpi=160)
    plt.close(fig)


def package(folder):
    files = []
    points = []
    for study in ("mask-02", "recovery-01", "fusion-01", "integrated-01"):
        run = Path("runs") / ("p3-" + study)
        files.extend(
            p for p in run.iterdir() if p.suffix in (".json", ".jsonl", ".npz", ".py")
        )
        for p in [run / "protocol.json", *run.glob("*-cases.json")]:
            points.extend(
                tuple(c["center"]) for c in json.loads(p.read_text()).get("cases", [])
            )
    assert len(points) == len(set(points)) == 630
    files.extend(Path("phase3").glob("*.py"))
    files.extend(
        [
            Path("tests/test_phase3.py"),
            Path("PHASE3_REPORT.md"),
            Path("MASK_INTERFACE.md"),
        ]
    )
    files.extend(p for p in folder.iterdir() if p.suffix in (".csv", ".json", ".png"))
    dest = folder / "evidence.zip"
    with ZipFile(dest, "x", compression=ZIP_DEFLATED) as z:
        for p in files:
            z.write(p, p.as_posix())
        z.writestr(
            "SHA256.json",
            json.dumps(
                {
                    p.as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
                    for p in files
                },
                indent=2,
            ),
        )
    with ZipFile(dest) as z:
        assert z.testzip() is None
        for name, digest in json.loads(z.read("SHA256.json")).items():
            assert hashlib.sha256(z.read(name)).hexdigest() == digest
    print(len(files), "verified files", len(points), "unique scenes")
