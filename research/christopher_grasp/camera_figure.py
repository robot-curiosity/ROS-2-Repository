"""Verify the independent camera checks and chart the split-to-split variation."""
from pathlib import Path
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from phase2_stats import read, save, stats


def draw(folders, out):
    sets = [read(folder) for folder in folders]
    latest = sets[-1]
    seen = set()
    for group in sets:
        points = [tuple(r["center_m"]) for r in next(iter(group.values()))]
        if len(set(points)) != len(points) or seen.intersection(points):
            raise ValueError("Repeated scene")
        seen.update(points)
    for rows in latest.values():
        assert [r["center_m"] for r in rows] == [r["center_m"] for r in latest["xy1"]]
    save(out/"camera.csv", latest)
    fig, axes = plt.subplots(1,2,figsize=(11,4),layout="constrained")
    fig.suptitle("Can the camera estimate support 90% pickup?",fontsize=16,weight="bold")
    for ax, labels, groups, title in [
        (axes[0],["Screen  /  64","Confirm  /  96","Boundary  /  128","Final  /  160"],
         [group["joint2_10"] for group in sets],"Same 2 mm and 10\u00b0 errors across splits"),
        (axes[1],["1 mm and 5\u00b0","2 mm and 5\u00b0","2 mm and 10\u00b0"],
         [latest[k] for k in ("joint1_5","joint2_5","joint2_10")],"Matched final comparison  /  n = 160")]:
        ax.set_title(title,loc="left",weight="bold",fontsize=11)
        ax.axvline(90,ls="--",color="#A63824")
        for i,g in enumerate(groups):
            d = stats(g)
            x,lo,hi = [100*d[k] for k in ("rate","lower","upper")]
            ax.plot([lo,hi],[i,i],color="#2455A1",lw=2)
            ax.plot(x,i,"o",color="#2455A1")
            ax.text(x,i-.18,f"{x:.1f}%",ha="center",va="bottom",fontsize=9)
        ax.set(xlim=(80,101),ylim=(len(groups)-.45,-.72),yticks=range(len(groups)),
               yticklabels=labels,xlabel="Successful requests (%)")
        ax.spines[["right","top","left"]].set_visible(False)
        ax.tick_params(axis="y",length=0)
        ax.grid(axis="x",alpha=.2)
    fig.supxlabel("Horizontal lines show 95% Wilson intervals. The dashed line marks 90%.",fontsize=10)
    with (out/"camera.png").open("xb") as stream:
        fig.savefig(stream,format="png",dpi=160)


if __name__ == "__main__":
    draw([Path(arg) for arg in sys.argv[1:-1]],Path(sys.argv[-1]))
