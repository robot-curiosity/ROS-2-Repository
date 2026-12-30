"""Draw the paired coordinate and drift results for the project poster."""
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def draw(folder, output):
    rows = [json.loads(line) for line in (folder/"episodes.jsonl").read_text().splitlines()]
    base, face = rows[::2], rows[1::2]
    assert len(base) == len(face) == 50
    assert all(a["center_m"] == b["center_m"] and b["success"] for a,b in zip(base, face))
    xy = np.array([r["center_m"][:2] for r in base])*1000
    ok = np.array([r["success"] for r in base])
    teal, orange = "#007773", "#bf4614"
    fig, (a, b) = plt.subplots(1, 2, figsize=(10, 5), layout="constrained")
    fig.suptitle("Curiosity   /   50 matched simulated pickups", fontsize=17, weight="bold")
    a.scatter(*xy[ok].T, color=teal, s=32, label="Both succeeded")
    a.scatter(*xy[~ok].T, color=orange, marker="X", s=88, label="Only aligned jaws succeeded")
    a.set(xlabel="Target X (mm)", ylabel="Target Y (mm)", title="Where did the baseline miss?",
          xlim=(140, 330), ylim=(-105, 135), aspect="equal")
    a.legend(loc="upper right", fontsize=8)
    for group, color in [(ok, teal), (~ok, orange)]:
        x, y = [[r["max_xy_drift_mm"] for r in arm] for arm in (base, face)]
        b.scatter(np.array(x)[group], np.array(y)[group], color=color,
                  s=32 if group is ok else 88, marker="o" if group is ok else "X")
    b.plot([0,55],[0,55], "--", color="#7a8894", lw=1)
    b.text(26, 30, "Equal drift", rotation=45, color="#546475")
    b.set(xlabel="Baseline drift (mm)", ylabel="Aligned drift (mm)",
          title="Peak sideways movement of the cube", xlim=(0,55), ylim=(0,55), aspect="equal")
    for ax in (a,b):
        ax.set_axisbelow(True)
        ax.grid(color="#e1e7eb")
        ax.spines[["right", "top"]].set_visible(False)
    with output.open("xb") as stream:
        fig.savefig(stream, dpi=160, format="png")


if __name__ == "__main__":
    draw(Path(sys.argv[1]), Path(sys.argv[2]))
