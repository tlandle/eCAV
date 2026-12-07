#!/usr/bin/env python
"""Observation models at the open junction, no edge: unrestricted ground truth, ground truth in sensor view, and
camera and LiDAR perception at two image sizes.

    python scripts/ispass/plot_speed.py            # writes paper_ispass/fig_speed.pdf

(a) one vehicle: runs with a collision out of the ten runs of each configuration against the measured approach
speed. (b) columns of 2, 4 and 8 vehicles at one speed: share of the runs in which a following vehicle collides,
with the count over the runs of the configuration written at each point (one label where the two ground-truth
sources coincide) (60 runs at 640 by 480, 10 with each
ground-truth source). The brake start of (a)'s runs is printed and not drawn.
Input: paper_ispass/three_level_open_runs.csv (per-run table of the open junction sets: LiDAR at 2.4 m, rear camera
at x=-2.5 m, cameras of 100 degrees, 200 runs), paper_ispass/column_ext60_runs.csv (columns at 640 by 480) and
paper_ispass/column_gap1p0_runs.csv (columns with ground truth). Drawn at column width with 7 pt text, included at
scale 1."""
import csv, os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
R = [r for r in csv.DictReader(open(os.path.join(ROOT, "paper_ispass", "three_level_open_runs.csv"))) if r["bad"] == "0"]
SPEEDS = [40, 50, 60, 70, 80]
ARMS = [("gt_all", "ground truth, unrestricted", "#8a8a8a", "x", ":"), ("gt_vis", "ground truth in sensor view", "#003057", "o", "-"),
        ("onboard_1280", "camera and LiDAR, 1280$\\times$960", "#2a9d8f", "^", "-."), ("onboard_640", "camera and LiDAR, 640$\\times$480", "#eb6834", "s", "--")]
plt.rcParams.update({"font.size": 7, "axes.labelsize": 7, "xtick.labelsize": 7, "ytick.labelsize": 7, "legend.fontsize": 7,
                     "axes.titlesize": 7, "axes.spines.top": False, "axes.spines.right": False, "axes.linewidth": 0.5,
                     "grid.color": "#e3e3e3", "grid.linewidth": 0.4, "lines.linewidth": 1.0, "lines.markersize": 3,
                     "xtick.major.width": 0.5, "ytick.major.width": 0.5, "pdf.fonttype": 42})
fig, (a, b) = plt.subplots(1, 2, figsize=(3.45, 1.5))
for arm, lab, colr, mk, ls in ARMS:
    xs, col, md, lo, hi = [], [], [], [], []
    for s in SPEEDS:
        c = [r for r in R if r["arm"] == arm and int(r["speed"]) == s]
        if not c:
            continue
        xs.append(3.6 * np.mean([float(r["v_approach"]) for r in c])); col.append(sum(int(r["collided"]) for r in c))
        on = np.array([float(r["onset_s"]) for r in c if r["onset_s"] not in ("", "nan")])
        md.append(np.median(on)); lo.append(np.median(on) - on.min()); hi.append(on.max() - np.median(on))
        print(arm, s, "km/h measured %.0f" % xs[-1], "runs", len(c), "collided", col[-1], "brake start median %.2f min %.2f max %.2f" % (md[-1], on.min(), on.max()))
    a.plot(xs, col, color=colr, marker=mk, ls=ls, label=lab)
a.set_xlabel("approach speed (km/h)", labelpad=1); a.set_xlim(33, 81); a.set_xticks([40, 50, 60, 70, 80])
a.set_ylabel("runs with a collision", labelpad=1); a.set_ylim(-0.5, 10.8); a.set_yticks([0, 2, 4, 6, 8, 10]); a.set_title("(a) one vehicle", pad=2)

# (b) columns: runs in which a following vehicle collides, by column length
NS = [2, 4, 8]
STYLE = {arm: (colr, mk, ls) for arm, _, colr, mk, ls in ARMS}
COLS = [("gt_all", "column_gap1p0_runs.csv", "gt_all"), ("gt_vis", "column_gap1p0_runs.csv", "gt_vis"), ("onboard", "column_ext60_runs.csv", "onboard_640")]
marks, kmh = {}, []
for arm, fname, key in COLS:
    C = [r for r in csv.DictReader(open(os.path.join(ROOT, "paper_ispass", fname))) if r["arm"] == arm and r["valid"] == "1"]
    k = [sum(int(r["followers"]) > 0 for r in C if int(r["n"]) == n) for n in NS]
    tot = [sum(1 for r in C if int(r["n"]) == n) for n in NS]
    kmh += [3.6 * float(r["lead_speed"]) for r in C if int(r["n"]) in NS]
    colr, mk, ls = STYLE[key]
    b.plot(range(len(NS)), [100.0 * x / t for x, t in zip(k, tot)], color=colr, marker=mk, ls=ls, zorder=4 if arm == "gt_all" else 3,
           markeredgewidth=0.9 if arm == "gt_all" else None)   # the two ground-truth sources coincide, so the cross is drawn on the disc
    for i, (x, t) in enumerate(zip(k, tot)):
        marks.setdefault((i, x, t), []).append(arm)
        print("column", arm, "vehicles", NS[i], "runs", t, "with a following-vehicle collision", x)
for (i, x, t), arms in sorted(marks.items()):          # one count label per distinct point
    b.annotate("%d/%d" % (x, t), (i, 100.0 * x / t), xytext=(0, 3.5 if x else -3.5), textcoords="offset points", ha="center",
               va="bottom" if x else "top", fontsize=6.5, color="#333333")
b.set_xlabel("vehicles in the column", labelpad=1); b.set_xlim(-0.4, len(NS) - 0.6); b.set_xticks(range(len(NS))); b.set_xticklabels([str(n) for n in NS])
b.set_ylabel("collisions (% of runs)", labelpad=1); b.set_ylim(-4.6, 16.5); b.set_yticks([0, 5, 10, 15])
b.set_title("(b) following vehicles", pad=2); print("columns: mean speed of the first vehicle %.1f km/h" % np.mean(kmh))
for ax in (a, b):
    ax.grid(True); ax.set_axisbelow(True)
h, l = a.get_legend_handles_labels()
fig.legend(h, l, loc="upper center", ncol=2, frameon=False, bbox_to_anchor=(0.5, 1.03), columnspacing=0.6, handlelength=1.8, handletextpad=0.3,
           labelspacing=0.2)
fig.subplots_adjust(left=0.105, right=0.99, bottom=0.235, top=0.68, wspace=0.38)
out = os.path.join(ROOT, "paper_ispass", "fig_speed.pdf")
fig.savefig(out); print("wrote", out)
