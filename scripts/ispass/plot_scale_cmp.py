#!/usr/bin/env python
"""Wall-clock time per tick against vehicle count, without and with camera and LiDAR perception:
OpenCDA 0.1.3 on one host, eCAV on one host, eCAV on several hosts (vehicle clients on two more
hosts and, with perception, the inference service on a fourth; 1,024 vehicles: clients on four hosts,
mh3_mh4dense_n1024).

    python scripts/ispass/plot_scale_cmp.py            # writes paper_ispass/fig_scale_cmp.pdf
    python scripts/ispass/plot_scale_cmp.py --one-gpu  # without the series with eight rendering GPUs (fig_scale_cmp_1gpu.pdf)

Values are mean tick times. eCAV: campaign mh3 (edge processes of at most 32 vehicles, sensor frame wait,
experiment_results/ispass_scale/mh3_*, reduced with scale_breakdown.py). With perception on several hosts: the row
with four inference replicas, mh3_mhpr4_n8 to n128. OpenCDA without perception:
paper_ispass/scale_competitor.md. OpenCDA with perception: mh3_opencda_matched (cameras at 640 by 480
pixels and 70 degrees, as in eCAV). Drawn at column width with 7 pt text, included at scale 1."""
import os
import sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import MultipleLocator

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
N = [8, 16, 32, 64, 128, 256, 512, 1024]
OFF = {"OpenCDA": (N[:6], [162, 378, 918, 2155, 4913, 14038]),
       "one host": (N[:6], [63, 101, 201, 395, 834, 1704]),
       "distributed hosts": (N[3:], [307, 502, 817, 1516, 4512])}
# OpenCDA at 64 vehicles: results/matched_n64_300_20261214 on the A10 host (Dec 14), 300 ticks, 11,694.5 ms per tick
# (paper_ispass/opencda_dec14; 12,192 ms over 45 ticks on Nov 29, results/matched_20261129). At 128 vehicles:
# results/matched_full600_20261130 (Nov 30), 600 ticks, vehicles held at their destinations (26,890 ms over 35 ticks on Nov 29)
# eCAV with perception on one host and on several hosts: runs of Dec 1 in one session of the A10 host, 300 ticks each
# (paper_ispass/ecav_dec1_runs). The step of the simulator on that host differs by about 10% between sessions, so the
# two series are taken from one session. Earlier runs: one host 435, 812, 1559 (mh3_pdense, Nov 23) and 3028 ms
# (onehost_pr_n64, Nov 30); several hosts 354, 657, 1190, 2131 (mh3_mhpr4, Nov 23) and 4760 ms (f600_mhpr4_n128, Nov 30).
ON = {"OpenCDA": (N[:5], [1290, 2726, 5695, 11695, 26645]),
      # one host: oh2_pr_n8 to n96 and oh2w_pr_n128 (the inference service allocates its GPU memory before the cameras spawn)
      "one host": ([8, 16, 32, 64, 96, 128], [485, 933, 1687, 3407, 5393, 8057]),
      # several hosts: d1_mhpr4_n8 to n128
      "distributed hosts": (N[:5], [415, 721, 1288, 2377, 5619])}
FOUR_GPU = "--one-gpu" not in sys.argv
if FOUR_GPU:
    # four hosts with the simulator on the eight-GPU host and the sensors rendered by eight CARLA secondaries, one per
    # GPU, four of which share their GPU with a detection replica: c6_sensor_n8, n32, n128, n256 and n512 of Dec 8
    # (300 ticks each, one session, paper_ispass/ecav_dec8_runs). The series on four rendering GPUs that this one
    # replaces: 305, 836, 2640, 5159, 11845 ms (c3_sensor of Dec 1 and Dec 2, paper_ispass/ecav_dec1_runs)
    ON["8 rendering GPUs"] = ([8, 32, 128, 256, 512], [290, 757, 2283, 4151, 8908])
    # the same session with the radio delays played back from recorded ns-3 runs (edge option radio=traces) and the
    # measured execution time of the edge service: c6_int_n8, n32, n128, n256 and n512 (300 ticks each,
    # paper_ispass/ecav_dec8_runs, reduced in paper_ispass/scale_series_dec8.json). On four rendering GPUs: 326, 834,
    # 2460, 5202, 12205 ms (c4_int of Dec 7, paper_ispass/scale_series_dec7.json)
    ON["with system timing"] = ([8, 32, 128, 256, 512], [301, 757, 2119, 4084, 8656])
STYLE = {"OpenCDA": dict(color="#6e6e6e", marker="x", ls="-"), "one host": dict(color="#2a78d6", marker="o", ls="-"),
         "distributed hosts": dict(color="#eb6834", marker="s", ls="--"),
         "8 rendering GPUs": dict(color="#1baf7f", marker="D", ls=":"),
         "with system timing": dict(color="#8f5bd6", marker="^", ls="-.", markerfacecolor="white",
                                            markeredgewidth=0.7, linewidth=0.8)}
plt.rcParams.update({"font.size": 7, "axes.labelsize": 7, "xtick.labelsize": 7, "ytick.labelsize": 7, "legend.fontsize": 7,
                     "axes.titlesize": 7, "axes.spines.top": False, "axes.spines.right": False, "axes.linewidth": 0.5,
                     "grid.color": "#e3e3e3", "grid.linewidth": 0.4, "lines.linewidth": 1.0, "lines.markersize": 3,
                     "xtick.major.width": 0.5, "ytick.major.width": 0.5, "pdf.fonttype": 42})
# Linear axes on both sides (Tyler, Nov 29: a logarithmic time per tick reads oddly). Linear growth is a straight line.
# Both panels share the y range, 0 to 30 s (review comment of Dec 7 in the caption: use the same y axis scale; before,
# the panel without perception ended at 16 s). Each panel has its own x range: 1,024 vehicles without perception,
# 128 vehicles (512 with the eight-GPU series) with perception.
# Labels as in the text of Section VI (Dec 13: ground-truth observations, sensor-derived perception, distributed hosts,
# 8 rendering GPUs, with system timing for the perception configuration with system timing). The y label takes two lines.
# five legend entries take three rows. The panel titles stand inside the axes, at the upper right where no series
# runs, so the figure is 1.33 in tall (page limit of Dec 8; before, titles above the axes and 1.56 in)
fig, axs = plt.subplots(1, 2, figsize=(3.45, 1.33 if FOUR_GPU else 1.5), sharey=True)
for ax, data, ttl, top, step, xmax, xt in zip(axs, (OFF, ON), ("ground-truth observations", "sensor-derived perception"), (30, 30), (10, 10),
                                              (1080, 540 if FOUR_GPU else 136),
                                              ([0, 256, 512, 1024], [0, 128, 256, 512] if FOUR_GPU else [0, 32, 64, 128])):
    for k, (x, y) in data.items():
        ax.plot(x, [v / 1000 for v in y], label=("OpenCDA" if k == "OpenCDA" else "eCAV, " + k), **STYLE[k])
    ax.set_xlim(0, xmax); ax.set_xticks(xt); ax.set_ylim(0, top); ax.yaxis.set_major_locator(MultipleLocator(step))
    ax.tick_params(axis="x", pad=1.5); ax.grid(True); ax.set_axisbelow(True)
    if FOUR_GPU:
        ax.text(0.98, 0.93, ttl, transform=ax.transAxes, ha="right", va="top")
    else:
        ax.set_title(ttl, pad=2)
    ax.set_xlabel("vehicles", labelpad=1)
axs[0].set_ylabel("wall-clock time\nper tick (s)", labelpad=1, linespacing=0.95)
if FOUR_GPU:
    # the two headline measurements are named at their points (reading pass of Dec 14, the time axis stays linear)
    note = dict(fontsize=6.5, color="#333333", ha="right", va="bottom")
    axs[0].annotate("1,024 AVs: 4.5 s", (1024, OFF["distributed hosts"][1][-1] / 1000), xytext=(0, 3), textcoords="offset points", **note)
    axs[1].annotate("512 AVs: 8.7 s", (512, ON["with system timing"][1][-1] / 1000), xytext=(0, 3), textcoords="offset points", **note)
hl = {}
for a in axs:                      # the eight-GPU series exists in the right panel only
    for hh, ll in zip(*a.get_legend_handles_labels()):
        hl.setdefault(ll, hh)
fig.legend(list(hl.values()), list(hl.keys()), loc="upper center", ncol=2 if FOUR_GPU else 3, frameon=False,
           bbox_to_anchor=(0.54, 1.02 if FOUR_GPU else 1.01), columnspacing=1.0, handlelength=1.8, handletextpad=0.4,
           labelspacing=0.2)
fig.subplots_adjust(left=0.135, right=0.985, bottom=0.248 if FOUR_GPU else 0.22, top=0.672 if FOUR_GPU else 0.76, wspace=0.13)
out = os.path.join(ROOT, "paper_ispass", "fig_scale_cmp.pdf" if FOUR_GPU else "fig_scale_cmp_1gpu.pdf")
fig.savefig(out); print("wrote", out)
