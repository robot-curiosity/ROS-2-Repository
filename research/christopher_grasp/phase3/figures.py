"""Rebuild the three Phase 3 figures and the multi-frame comparison table."""

from pathlib import Path
import sys
import json

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from .analysis import lines, summarize, compare, write, screen, recovery
from .planner import propose, unit
from .world import KINDS
from .fusion import LEVELS

BLUE, GREEN, ORANGE, GRAY = "#2657a6", "#007565", "#bd4b1c", "#536374"
plt.rcParams.update(
    {
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.titleweight": "bold",
        "font.size": 10,
    }
)


def save(fig, out):
    with out.open("xb") as f:
        fig.savefig(f, format="png", dpi=160)
    plt.close(fig)


def fusion(folder, out):
    rows = lines(folder / "rows.jsonl")
    groups = {}
    paired = {}
    for level in LEVELS:
        methods = (
            ["short", "hybrid"] if level == "clean" else ["short", "hybrid", "fused"]
        )
        for policy in methods:
            key = level + "_" + policy
            g = [r for r in rows if r["condition"] == level and r["method"] == policy]
            groups[key] = g
            assert [r["id"] for r in g] == list(range(120))
            assert [r["hashes"] for r in g] == [
                r["hashes"] for r in groups[level + "_short"]
            ]
            if policy != "short":
                paired[key] = compare(g, groups[level + "_short"])
        if "fused" in methods:
            paired[level + "_vs_hybrid"] = compare(g, groups[level + "_hybrid"])
    assert sum(map(len, groups.values())) == len(rows)
    write(out / "fusion.csv", {key: summarize(g) for key, g in groups.items()})
    (out / "fusion-paired.json").write_text(json.dumps(paired, indent=2))
    return groups


def masks(folder, out):
    fig, axes = plt.subplots(2, 3, figsize=(10, 6.5), layout="constrained")
    fig.suptitle("What the planner sees from above", fontsize=17, weight="bold")
    for i, (ax, title) in enumerate(
        zip(
            axes.flat,
            [
                "Box",
                "Clipped prism",
                "Bottle proxy",
                "Taper",
                "Concave elbow",
                "Crumpled proxy",
            ],
        )
    ):
        mask = np.load(folder / f"masks-{i}.npz")["clean"]
        plans = propose(mask)
        ax.contourf(mask, levels=[0.5, 1.5], colors=["#cfdfec"])
        ax.contour(mask, levels=[0.5], colors=["#45627e"], linewidths=0.8)
        for key, color in [("short", BLUE), ("geometry", ORANGE)]:
            g = plans[key][0]
            a, b = np.array(g.xy) + np.array([[-1], [1]]) * (g.width / 2) * unit(g.yaw)
            ax.plot(
                *np.stack([a, b]).T,
                color=color,
                lw=1.5,
                ls="--" if key == "short" else "-",
            )
            for pt in (a, b):
                ends = pt + np.array([[-1], [1]]) * 5 * unit(g.yaw + 90)
                ax.plot(*ends.T, lw=3, color=color)
        x, y = plans["pca"][0].xy
        ax.scatter(x, y, c="#202a38", s=18, zorder=5)
        ax.set(
            xlim=(x - 32, x + 32), ylim=(y - 32, y + 32), aspect="equal", title=title
        )
        ax.axis("off")
    fig.supxlabel(
        "Blue dashed = short axis     Orange = scored contact pair     Black dot = centroid     Each panel spans 64 mm",
        fontsize=10,
    )
    save(fig, out / "masks.png")


def results(mask, rec, fused, out):
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.8), layout="constrained")
    fig.suptitle("Mask quality and localization error", weight="bold", fontsize=16)
    labels = [
        "clean",
        "ragged",
        "incomplete",
        "occluded",
        "perspective",
        "floor",
        "mount",
        "bias",
    ]
    ax = axes[0]
    for a, dy, color, title in [
        ("short", -0.15, BLUE, "Short axis"),
        ("geometry", 0.15, ORANGE, "Contact score"),
    ]:
        vals = [summarize(mask[k + "_" + a]) for k in labels]
        x, lo, hi = (
            np.array([[v[k] for v in vals] for k in ("rate", "lower", "upper")]) * 100
        )
        ax.errorbar(
            x,
            np.arange(len(x)) + dy,
            xerr=[x - lo, hi - x],
            color=color,
            fmt="o",
            capsize=2,
            label=title,
        )
    ax.set(
        yticks=range(len(labels)),
        yticklabels=[
            "Clean",
            "Ragged",
            "Eroded",
            "Occluded",
            "Perspective",
            "Wrong plane",
            "Mount shift",
            "Bias",
        ],
        ylim=(7.6, -1.9),
        xlim=(50, 100),
        xlabel="Pickup success (%)",
        title="Single frame, 60 matched scenes",
    )
    ax.legend(loc="upper left", frameon=False, fontsize=8)
    ax.grid(axis="x", alpha=0.2)
    ax = axes[1]
    for method, dx, color, title in [
        ("short", -0.19, BLUE, "Short axis"),
        ("hybrid", 0, ORANGE, "Hybrid"),
        ("fused", 0.19, GREEN, "Five frames"),
    ]:
        vals = [summarize(fused[k + "_" + method]) for k in LEVELS[1:]]
        y, lo, hi = (
            np.array([[v[k] for v in vals] for k in ("rate", "lower", "upper")]) * 100
        )
        ax.errorbar(
            np.arange(3) + dx,
            y,
            yerr=[y - lo, hi - y],
            fmt="o",
            color=color,
            label=title,
            capsize=4,
        )
    ax.set(
        xticks=range(3),
        xticklabels=["5 mm random", "10 mm random", "5 mm bias"],
        xlim=(-0.5, 2.5),
        ylim=(29, 101),
        ylabel="Pickup success (%)",
        title="Independent comparison, 120 scenes",
    )
    ax.legend(loc="lower left", frameon=False, ncol=3, fontsize=8)
    ax.grid(axis="y", alpha=0.2)
    fig.supxlabel(
        "Intervals show pointwise 95% Wilson limits. Admission failures count as misses.",
        fontsize=10,
    )
    save(fig, out / "perception.png")

    fig, ax = plt.subplots(figsize=(9, 4.5), layout="constrained")
    for i, (a, title, color) in enumerate(
        [
            ("single", "Single", GRAY),
            ("repeat", "Replan", BLUE),
            ("diverse", "Adaptive", GREEN),
            ("learned", "Learned", ORANGE),
        ]
    ):
        vals = [summarize(rec[a + str(b)]) for b in (1, 2, 3)]
        y, lo, hi = (
            np.array([[v[k] for v in vals] for k in ("rate", "lower", "upper")]) * 100
        )
        ax.errorbar(
            np.arange(1, 4) + (i - 1.5) * 0.065,
            y,
            yerr=[y - lo, hi - y],
            fmt="o-",
            color=color,
            capsize=4,
            label=title,
        )
    ax.set(
        xticks=[1, 2, 3],
        xlim=(0.7, 3.3),
        ylim=(55, 94),
        xlabel="Maximum attempts",
        ylabel="Pickup success (%)",
        title="Recovery on 120 held-out targets",
    )
    ax.legend(loc="upper left", frameon=False, ncol=4)
    ax.grid(axis="y", alpha=0.25)
    fig.supxlabel(
        "Same first grasp in every arm. Bars show 95% Wilson intervals.", fontsize=10
    )
    save(fig, out / "recovery.png")


if __name__ == "__main__":
    a, b, c, out = map(Path, sys.argv[1:])
    masks(a, out)
    results(screen(a), recovery(b, "test"), fusion(c, out), out)
