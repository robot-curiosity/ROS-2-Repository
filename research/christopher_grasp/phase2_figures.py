"""Check matched cases, export compact results and draw reproducible figures."""
import csv
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from phase2_stats import read, stats

BLUE, GREEN, RED = "#2455A1", "#00766D", "#A63824"
plt.rcParams.update({"axes.spines.top": False, "axes.spines.right": False,
                     "font.size": 10, "axes.titleweight": "bold", "axes.titlelocation": "left"})


def load_results(folders):
    tables = {}
    used = set()
    for split,folder in zip(("screen", "confirm", "boundary"), folders[:3]):
        groups = read(folder)
        cases = json.loads((folder/"protocol.json").read_text())["cases"]
        for case in cases:
            assert tuple(case["center"]) not in used
            used.add(tuple(case["center"]))
        for rows in groups.values():
            assert all(r["center_m"] == c["center"] and r["truth_yaw_deg"] == c["yaw"]
                       for r,c in zip(rows,cases))
        tables[split] = {label: stats(rows) for label,rows in groups.items()}
    for split,count in (("train",60),("validation",40),("test",100)):
        folder = folders[3]
        rows = [json.loads(s) for s in (folder/f"{split}.jsonl").read_text().splitlines()]
        cases = json.loads((folder/f"{split}-cases.json").read_text())["cases"]
        assert len(rows) == count*3 and len(cases) == count
        for i,c in enumerate(cases):
            assert tuple(c["center"]) not in used
            used.add(tuple(c["center"]))
            group = rows[i*3:i*3+3]
            for j,row in enumerate(group):
                assert row["arm"] == j and row["id"] == i
                assert row["center_m"] == c["center"] and row["kind"] == c["kind"]
                assert row["estimate_m"] == group[0]["estimate_m"]
                assert row["observed_yaw"] == group[0]["observed_yaw"]
        labels = ("short","fixed","cross" if split == "train" else "learned")
        groups = {label:rows[i::3] for i,label in enumerate(labels)}
        if split == "test":
            for label,group in list(groups.items()):
                for kind in ("box","cylinder","clipped"):
                    groups[label+"_"+kind] = [r for r in group if r["kind"] == kind]
        tables[split] = {label:stats(group) for label,group in groups.items()}
    print(len(used), "unique targets")
    return tables


def draw(tables, out):
    out.mkdir(exist_ok=False)
    records = [dict(split=s,condition=k,**v) for s,t in tables.items() for k,v in t.items()]
    with (out/"results.csv").open("x", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=records[0])
        writer.writeheader()
        writer.writerows(records)
    fig, axes = plt.subplots(1,2,figsize=(11,4.8),layout="constrained")
    fig.suptitle("Cube pickup under isolated perception errors", weight="bold", fontsize=16)
    for ax, prefix, title, units in zip(axes, ("xy","yaw"), ("Position error","Orientation error"),
                                       ("Radial offset (mm)", "Absolute yaw error (degrees)")):
        for split,color,marker in zip(("screen","confirm","boundary"), (BLUE,"#BB5900",GREEN), ("o","s","^")):
            data = tables[split]
            points = sorted([(int(k[len(prefix):]),v) for k,v in data.items() if k.startswith(prefix)])
            if prefix == "yaw":
                points.insert(0,(0,data["xy0"]))
            x = [p[0] for p in points]
            y,lo,hi = np.array([[p[1][k] for p in points] for k in ("rate","lower","upper")])*100
            ax.errorbar(x,y,yerr=np.maximum(0,[y-lo,hi-y]),fmt=marker+"-",color=color,
                        label=f"{split.capitalize()} (n={data['xy0']['n']})",capsize=2,ms=5,lw=1.4)
        ax.axhline(90,color=RED,ls="--",lw=1.3,label="90% target")
        ax.set(title=title, xlabel=units, ylabel="Pickups per 100 requests (%)",
               ylim=(12 if prefix=="xy" else 60,103))
        ax.grid(axis="y",alpha=.2)
        ax.legend(frameon=False,fontsize=9,loc="lower left")
    fig.supxlabel("Bars show pointwise 95% Wilson intervals. Rejected requests count as misses.",fontsize=10)
    fig.savefig(out/"tolerance.png",dpi=160)
    plt.close(fig)

    fig,axes = plt.subplots(1,2,figsize=(11,4.6),layout="constrained")
    fig.suptitle("Orientation planning on 100 held-out objects",weight="bold",fontsize=16)
    for ax,field,title,units in zip(axes,("rate","drift_mm"),("Pickup success","Mean peak sideways movement"),
                                    ("Success (%)","Drift per attempt (mm)")):
        for arm,dy,color,desc in (("fixed",-.15,BLUE,"World aligned"),("short",.15,GREEN,"Short axis")):
            rows = [tables["test"][arm+k] for k in ("_box","_cylinder","_clipped","")]
            y = np.arange(4)+dy
            x = np.array([r[field] for r in rows])
            err = None
            if field == "rate":
                err = np.array([[r["rate"]-r["lower"],r["upper"]-r["rate"]] for r in rows]).T*100
                x *= 100
            ax.errorbar(x,y,xerr=err,color=color,marker="o",ls="none",capsize=3,label=desc)
        ax.set(title=title,xlabel=units,yticks=range(4),yticklabels=["Boxes","Cylinders","Clipped","All"],
               ylim=(3.65,-.65), xlim=(20,102) if field=="rate" else (0,None))
        ax.grid(axis="x",alpha=.2)
    axes[0].legend(loc="lower left",frameon=False,fontsize=9)
    fig.supxlabel("34 boxes, 33 cylinders, 33 clipped prisms. Success bars show 95% Wilson intervals.",fontsize=10)
    fig.savefig(out/"objects.png",dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    screen,confirm,boundary,objects,out = map(Path,sys.argv[1:])
    draw(load_results([screen,confirm,boundary,objects]),out)
