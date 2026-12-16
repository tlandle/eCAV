#!/usr/bin/env python3
"""dense_split_cov.py <experiment_results> : per lead (two lane leads per run), the share of window ticks in which the
planner's input holds a forecast for crossing car 0, for the sharing arms of the dense column. Window as in
dense_age.py (launch of car 0 to its contact or clearing, at most 80 ticks). Prints the 20 values per arm and a
rank test between the timed arm and the computation arm. Also the window length per arm and how many of the rows are
new forecasts (a generation tick not seen before by that lead)."""
import csv, glob, os, statistics as st, sys
ROOT = sys.argv[1]
ARMS = [("scp_dense", "ispass_dnja_onboard", "no delay"), ("scp_denseta", "ispass_dnjta_onboard", "all terms"),
        ("scp_denseca", "ispass_dnjca_onboard", "execution+occupancy"), ("scp_denser", "ispass_dnjr_onboard", "radio")]
try:
    from scipy.stats import mannwhitneyu
except Exception:
    mannwhitneyu = None
for n in (8, 16):
    res = {}
    for root, stamp, name in ARMS:
        cov, win, newshare, ends = [], [], [], {}
        for f in sorted(glob.glob(f"{ROOT}/{root}/{stamp}_n{n}/**/run_*/evaluation_output/per_tick_age.csv", recursive=True)):
            ev = os.path.dirname(f)
            cs = list(csv.DictReader(open(ev + "/cross_stream.csv")))
            la = [int(r["step"]) for r in cs if r["car"] == "0" and r["event"] == "launched"]
            if not la: continue
            t0 = la[0]
            stops = [(int(r["step"]), r["event"]) for r in cs if r["car"] == "0" and (r["event"].startswith("contact") or r["event"] == "cleared") and int(r["step"]) > t0]
            end = min([s for s, _ in stops] + [t0 + 80])
            kind = "cap80" if end == t0 + 80 else [e for s, e in stops if s == end][0].split("_")[0]
            ends[kind] = ends.get(kind, 0) + 1
            ids = {}
            for r in csv.DictReader(open(ev + "/column_trace.csv")):
                if r["step"] != "0": break
                ids[int(r["index"])] = r["actor_id"]
            leads = {ids[0], ids[n // 2]}
            T = {k: set() for k in leads}; G = {k: set() for k in leads}
            with open(f) as fh:
                next(fh)
                for line in fh:
                    p = line.split(",", 4)
                    if p[3] not in leads: continue
                    t = int(p[0])
                    if t < t0 or t > end: continue
                    c = line.rstrip("\n").split(",")
                    if c[21] == "1":
                        T[p[3]].add(t); G[p[3]].add(c[8])
            w = end - t0 + 1
            for k in leads:
                cov.append(100.0 * len(T[k]) / w); win.append(w)
                newshare.append(100.0 * len(G[k]) / w)
        res[name] = cov
        print(f"{n:2d} veh {name:20s} leads {len(cov):2d} | share of ticks with a forecast for the car: median {st.median(cov):5.1f} min {min(cov):5.1f} max {max(cov):5.1f} | "
              f"window ticks median {st.median(win):.0f} [{min(win)}, {max(win)}] ends {ends} | ticks with a new generation step: median {st.median(newshare):5.1f}%")
        print("      values:", " ".join(f"{x:.0f}" for x in sorted(cov)))
    if mannwhitneyu:
        u = mannwhitneyu(res["all terms"], res["execution+occupancy"], alternative="two-sided")
        print(f"{n:2d} veh rank test, all terms against execution+occupancy: U={u.statistic:.0f} p={u.pvalue:.3f}")
