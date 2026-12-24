"""Figures for CAMERA_FEASIBILITY.md. Called by study.py --plots."""
from dataclasses import replace

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.colors import LinearSegmentedColormap  # noqa: E402

BLUE, ORANGE, AQUA, INK, SOFT, GRID = "#257de0", "#f47230", "#00b894", "#191919", "#666666", "#e6e6e6"
SEQ = LinearSegmentedColormap.from_list("b", ["#ffffff", "#cfe2f8", "#257de0", "#0d3f7a"])
plt.rcParams.update({"font.size": 10, "text.color": INK, "axes.labelcolor": SOFT, "xtick.color": SOFT, "ytick.color": SOFT,
                     "axes.edgecolor": "#bbbbbb", "axes.spines.top": False, "axes.spines.right": False,
                     "axes.titlelocation": "left", "axes.titlesize": 10.5, "figure.facecolor": "white"})
NOTE = "Simulation from CAD geometry and published lens angles. Nothing measured."


def save(fig, name, out):
    fig.text(0.01, 0.005, NOTE, fontsize=8, color=SOFT)
    fig.savefig(out / name, dpi=130)
    plt.close(fig)


def draw(R, W, now, crop, wide, cases, kin):
    import study as S
    out = S.HERE
    # 1. floor maps
    gx, gy = np.meshgrid(np.arange(0.2, 2.8, .01), np.arange(-1.3, 1.3, .01))
    P = np.c_[gx.ravel(), gy.ravel()]
    fig, ax = plt.subplots(2, 2, figsize=(9, 9), sharex=True, sharey=True, layout="constrained")
    fig.get_layout_engine().set(rect=(0, .035, 1, .965))
    items = [("Current mount, full sensor (66° H x 41° V)", now), ("Current mount, cropped stream (36° H x 28° V)", crop),
             ("Wide lens at 55° (102° H x 67° V)", replace(wide, pitch=55)),
             ("Standard lens at 68° (66° H x 41° V)", replace(now, pitch=68))]
    for a, (t, c) in zip(ax.flat, items):
        v = S.visible(P, c).reshape(gx.shape)
        a.contourf(gy, gx, v, levels=[.5, 1.5], colors=[BLUE], alpha=.28)
        a.scatter(W[:, 1], W[:, 0], s=1.2, color=ORANGE, lw=0)
        a.plot(c.y, c.x, marker="^", color=INK, ms=8)
        a.plot(0, S.PAN_X, marker="o", color=INK, ms=5)
        a.set_title(f"{t}\nreach visible: {S.visible(W, c).mean():.0%}")
        a.set_xlim(1.3, -1.3), a.set_ylim(.1, 2.8), a.set_aspect("equal"), a.grid(color=GRID, lw=.6), a.set_axisbelow(True)
    a = ax[0, 0]
    a.text(0, 1.6, "floor the camera sees", ha="center")
    a.text(-.32, .45, "arm's reach", va="center"), a.text(-.24, .2, "camera", fontsize=8, va="center", color=SOFT)
    [a.set_xlabel("left  <  metres from centre line  >  right") for a in ax[1]]
    fig.supylabel("metres ahead of base_link", color=SOFT, fontsize=10)
    save(fig, "floor_view.png", out)

    # 2. pitch and height sweep
    fig, ax = plt.subplots(1, 2, figsize=(10.5, 4.6), sharey=True, layout="constrained")
    fig.get_layout_engine().set(rect=(0, .04, 1, .96))
    p, h = np.array(R["sweep"]["pitch"]), np.array(R["sweep"]["height"])
    for a, lens, fovt in zip(ax, ("standard", "wide"), ("66° H x 41° V", "102° H x 67° V")):
        g = R["sweep"][lens]
        far = np.array([[np.nan if b is None else b for b in r] for r in g["far"]], float)
        m = a.pcolormesh(p, h, 100 * np.array(g["seen"]), cmap=SEQ, vmin=0, vmax=100, shading="nearest")
        k = a.contour(p, h, far, levels=[1.0, 1.5, 2.0], colors=INK, linewidths=1.2)
        a.clabel(k, fmt=lambda v: f"sees to {v:g} m", fontsize=8)
        a.plot(35, .627, "^", color=ORANGE, ms=9, mec="white")
        a.set_title(f"{lens.capitalize()} lens ({fovt})"), a.set_xlabel("downward tilt (degrees)")
    ax[0].annotate("current", (35, .627), (28, .69), fontsize=9)
    ax[0].set_ylabel("camera height above floor (m)")
    fig.colorbar(m, ax=ax, label="share of the arm's reach that is visible (%)")
    save(fig, "tilt_height_sweep.png", out)

    # 3. sources by case
    names = list(R["budget"])
    M = np.array([[R["budget"][n]["sources"][g] for g in S.GROUPS] + [R["budget"][n]["total"]["rms"]] for n in names])
    fig, a = plt.subplots(figsize=(11, 4.6), layout="constrained")
    fig.get_layout_engine().set(rect=(0, .04, 1, .96))
    a.pcolormesh(np.minimum(M, 12), cmap=SEQ, vmin=0, vmax=14, edgecolors="white", lw=2)
    for i, r in enumerate(M):
        for j, v in enumerate(r):
            a.text(j + .5, i + .5, "-" if v == 0 else f"{v:.0f}" if v >= 10 else f"{v:.1f}", ha="center", va="center",
                   color="white" if v > 7 else INK, weight="bold" if j == M.shape[1] - 1 else "normal")
    a.set_xticks(np.arange(M.shape[1]) + .5, [g.replace("/", "/\n").replace(" ", "\n") for g in S.GROUPS] + ["TOTAL"])
    a.set_yticks(np.arange(len(names)) + .5, names, color=INK), a.invert_yaxis(), a.tick_params(length=0)
    a.xaxis.tick_top(), a.spines[:].set_visible(False)
    a.set_title("Horizontal error by source (RMS, mm), simulated from assumed input errors", pad=10)
    save(fig, "error_sources.png", out)

    # 4. cumulative error, one panel per comparison
    fig, ax = plt.subplots(1, 2, figsize=(10.5, 4.4), sharey=True, layout="constrained")
    fig.get_layout_engine().set(rect=(0, .04, 1, .96))
    for a, idx, t in ((ax[0], (0, 1, 2), "Drive the last stretch blind"), (ax[1], (3, 5, 6), "Look and grasp without moving")):
        for i, col in zip(idx, (BLUE, ORANGE, AQUA)):
            r = np.sort(np.hypot(*S.simulate(cases[i], kin))) * 1000
            a.plot(r, np.linspace(0, 100, len(r)), color=col, lw=2, label=cases[i].name)
        a.axvline(5, color=INK, lw=1, ls=(0, (4, 3))), a.text(5.3, 3, "5 mm", fontsize=9)
        a.set_xlim(0, 30), a.set_ylim(0, 100), a.grid(color=GRID, lw=.6), a.set_title(t)
        a.set_xlabel("horizontal error (mm)"), a.legend(frameon=False, fontsize=8, loc="center right", bbox_to_anchor=(1, .42))
    ax[0].set_ylabel("simulated grasps at or below this error (%)")
    save(fig, "error_distribution.png", out)
