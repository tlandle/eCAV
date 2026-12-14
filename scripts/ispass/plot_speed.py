#!/usr/bin/env python
"""Observation models at the open junction, no edge: unrestricted ground truth, ground truth in sensor view, and
camera and LiDAR perception at two image sizes.

    python scripts/ispass/plot_speed.py            # writes paper_ispass/fig_speed.pdf

(a) one vehicle: runs with a collision out of the ten runs of each configuration against the measured approach
speed. (b) columns of 2, 4 and 8 vehicles at one speed: share of the runs in which a following vehicle collides,
one point per configuration with its Wilson 95% interval and the count over the runs of the configuration (one
point and label where the two ground-truth sources coincide) (60 runs at 640 by 480, 10 with each ground-truth
source). The points are not connected: the intervals of the three column lengths overlap. The brake start of (a)'s
runs is printed and not drawn.
Input: paper_ispass/three_level_open_runs.csv (per-run table of the open junction sets: LiDAR at 2.4 m, rear camera
at x=-2.5 m, cameras of 100 degrees, 200 runs), paper_ispass/column_ext60_runs.csv (columns at 640 by 480) and
paper_ispass/column_gap1p0_runs.csv (columns with ground truth). Drawn at column width with 7 pt text, included at
scale 1."""
import csv, os, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
# panel (b): "mixed" (default) compares which AVs of a column execute perception, "columns" draws the column lengths
PANEL_B = sys.argv[1] if len(sys.argv) > 1 else "mixed"
R = [r for r in csv.DictReader(open(os.path.join(ROOT, "paper_ispass", "three_level_open_runs.csv"))) if r["bad"] == "0"]
SPEEDS = [40, 50, 60, 70, 80]
ARMS = [("gt_all", "unrestricted ground truth", "#8a8a8a", "x", ":"), ("gt_vis", "ground truth in sensor view", "#003057", "o", "-"),
        ("onboard_1280", "perception, 1280$\\times$960 images", "#2a9d8f", "^", "-."), ("onboard_640", "perception, 640$\\times$480 images", "#eb6834", "s", "--")]
plt.rcParams.update({"font.size": 7, "axes.labelsize": 7, "xtick.labelsize": 7, "ytick.labelsize": 7, "legend.fontsize": 7,
                     "axes.titlesize": 7, "axes.spines.top": False, "axes.spines.right": False, "axes.linewidth": 0.5,
                     "grid.color": "#e3e3e3", "grid.linewidth": 0.4, "lines.linewidth": 1.0, "lines.markersize": 3,
                     "xtick.major.width": 0.5, "ytick.major.width": 0.5, "pdf.fonttype": 42})
fig, (a, b) = plt.subplots(1, 2, figsize=(3.45, 1.42))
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
a.set_ylabel("runs with a collision", labelpad=1); a.set_ylim(-0.5, 10.8); a.set_yticks([0, 2, 4, 6, 8, 10]); a.set_title("(a) individual AV", pad=2)

# (b) columns: runs in which a following vehicle collides, by column length
NS = [2, 4, 8]
STYLE = {arm: (colr, mk, ls) for arm, _, colr, mk, ls in ARMS}
COLS = [("gt_all", "column_gap1p0_runs.csv", "gt_all"), ("gt_vis", "column_gap1p0_runs.csv", "gt_vis"), ("onboard", "column_ext60_runs.csv", "onboard_640")]
OFF = {"gt_all": -0.18, "gt_vis": -0.18, "onboard": 0.18}


def wilson(x, n, z=1.959964):
    """Wilson score interval of x successes in n runs, in percent."""
    ph = x / n; d = 1 + z * z / n
    c = (ph + z * z / (2 * n)) / d; h = z * np.sqrt(ph * (1 - ph) / n + z * z / (4 * n * n)) / d
    return 100.0 * max(0.0, c - h), 100.0 * min(1.0, c + h)


def panel_columns():
    marks, kmh = {}, []
    for arm, fname, key in COLS:
        C = [r for r in csv.DictReader(open(os.path.join(ROOT, "paper_ispass", fname))) if r["arm"] == arm and r["valid"] == "1"]
        k = [sum(int(r["followers"]) > 0 for r in C if int(r["n"]) == n) for n in NS]
        tot = [sum(1 for r in C if int(r["n"]) == n) for n in NS]
        kmh += [3.6 * float(r["lead_speed"]) for r in C if int(r["n"]) in NS]
        colr, mk, ls = STYLE[key]
        off = OFF[arm]                                      # the two ground-truth sources coincide, so the cross is drawn on the disc
        pct = [100.0 * x / t for x, t in zip(k, tot)]
        ci = [wilson(x, t) for x, t in zip(k, tot)]
        b.errorbar([i + off for i in range(len(NS))], pct, yerr=[[p - lo for p, (lo, hi) in zip(pct, ci)], [hi - p for p, (lo, hi) in zip(pct, ci)]],
                   color=colr, marker=mk, ls="none", elinewidth=0.8, capsize=1.6, capthick=0.6, zorder=4 if arm == "gt_all" else 3,
                   markeredgewidth=0.9 if arm == "gt_all" else None)
        for i, (x, t) in enumerate(zip(k, tot)):
            marks.setdefault((i, x, t), []).append(arm)
            print("column", arm, "vehicles", NS[i], "runs", t, "with a following-vehicle collision", x, "Wilson 95%% interval %.1f to %.1f %%" % ci[i])
    for (i, x, t), arms in sorted(marks.items()):          # one count label per distinct point, above the upper end of its interval
        b.annotate("%d/%d" % (x, t), (i + OFF[arms[0]], wilson(x, t)[1]), xytext=(0, 1.5), textcoords="offset points",
                   ha="center", va="bottom", fontsize=6.5, color="#333333")
    b.set_xlabel("AVs in the column", labelpad=1); b.set_xlim(-0.5, len(NS) - 0.5); b.set_xticks(range(len(NS))); b.set_xticklabels([str(n) for n in NS])
    b.set_ylabel("runs with a follower\ncollision (%)", labelpad=1, linespacing=0.95); b.set_ylim(-2.5, 35.5); b.set_yticks([0, 10, 20, 30])
    b.set_title("(b) interacting AVs", pad=2); print("columns: mean speed of the first vehicle %.1f km/h" % np.mean(kmh))


def panel_mixed():
    """Columns of four and eight AVs, 60 runs per length: runs with a follower collision by which AVs execute
    perception at 640 by 480 (column_mixed_ext60_runs.csv and the 640 by 480 columns of column_ext60_runs.csv)."""
    def cell(fname, arm):
        C = [r for r in csv.DictReader(open(os.path.join(ROOT, "paper_ispass", fname)))
             if r["arm"] == arm and r["valid"] == "1" and int(r["n"]) in (4, 8)]
        return sum(int(r["followers"]) > 0 for r in C), len(C)
    cells = [("followers", cell("column_mixed_ext60_runs.csv", "lead_gt")), ("lead", cell("column_mixed_ext60_runs.csv", "lead_onboard")),
             ("all", cell("column_ext60_runs.csv", "onboard"))]
    colr = STYLE["onboard_640"][0]
    for i, (lab, (x, t)) in enumerate(cells):
        lo, hi = wilson(x, t); pct = 100.0 * x / t
        b.bar(i, pct, width=0.55, color=colr, zorder=3)
        b.errorbar(i, pct, yerr=[[pct - lo], [hi - pct]], color="#333333", ls="none", elinewidth=0.8, capsize=1.8, capthick=0.6, zorder=4)
        b.annotate("%d/%d" % (x, t), (i, hi), xytext=(0, 1.5), textcoords="offset points", ha="center", va="bottom", fontsize=6.5, color="#333333")
        print("mixed", lab.replace("\n", " "), "runs", t, "with a follower collision", x, "Wilson 95%% interval %.1f to %.1f %%" % (lo, hi))
    b.set_xlim(-0.5, 2.5); b.set_xticks(range(3)); b.set_xticklabels([c[0] for c in cells])
    b.set_xlabel("AVs executing perception", labelpad=1)
    b.set_ylabel("runs with a follower\ncollision (%)", labelpad=1, linespacing=0.95); b.set_ylim(0, 19); b.set_yticks([0, 5, 10, 15])
    b.set_title("(b) interacting AVs", pad=2)


(panel_columns if PANEL_B == "columns" else panel_mixed)()
for ax in (a, b):
    ax.grid(True); ax.set_axisbelow(True)
h, l = a.get_legend_handles_labels()
fig.legend(h, l, loc="upper center", ncol=2, frameon=False, bbox_to_anchor=(0.5, 1.03), columnspacing=0.6, handlelength=1.8, handletextpad=0.3,
           labelspacing=0.2)
fig.subplots_adjust(left=0.105, right=0.99, bottom=0.235, top=0.68, wspace=0.38)
out = os.path.join(ROOT, "paper_ispass", "fig_speed.pdf")
fig.savefig(out); print("wrote", out)
